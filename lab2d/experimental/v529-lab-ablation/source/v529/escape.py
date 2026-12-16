"""Short, supervised fixed-heading recovery, in metres in the base frame."""
import numpy as np
from planner import LIMIT, RADIUS, ZERO, norm


def swept_clear(pts,end,*,separating=False):
    """Permit a margin-only encroachment solely when distance never decreases."""
    end = np.asarray(end,dtype=float)
    if not len(pts) or not np.isfinite(pts).all() or not np.isfinite(end).all() or end@end<=0:
        return False
    initial = norm(pts,axis=1)
    t = np.clip((pts@end)/(end@end),0.,1.)
    clearance = norm(pts-t[:,None]*end,axis=1)
    close = initial < LIMIT+.01
    if separating:
        # For points already within the extra margin, even the initial
        # direction must increase (or preserve) separation. All other points
        # must clear the full swept tube. The caller checks real hard limits.
        return bool(np.all((~close & (clearance>=LIMIT+.01)) |
                           (close & (pts@end<=0.) & (clearance>=initial-1e-9))))
    return bool(np.all(clearance>=LIMIT+.01))


def rear_clear(hits,pts):
    # Check a 14 cm rear tube including travel beyond the 8 cm request.
    if (not len(hits) or not np.isfinite(hits).all() or norm(hits,axis=1).min()<LIMIT
            or not swept_clear(pts,np.array([-.14,0.]),separating=True)):
        return False
    return observed(hits,np.pi,.40,end=np.array([-.14,0.]))


# Measured overall chassis dimensions (m); angular visibility uses a
# swept rectangular bound rather than a circular flank at all bearings.
# Known-obstacle collision checks retain LIMIT and their original reserves.
BODY_HALF = np.array([.212,.171])/2
LIDAR_ORIGIN = np.array([-.012,0.])
MIN_FEATURE = .05  # existing commissioning assumption, not calibrated
# Inflate the physical rectangle by the same non-shape braking/clearance
# reserve, a bound on rotation during the stopping horizon, and the
# radius of the assumed minimum circular feature (its centre may lie
# outside the actual swept chassis while its edge intersects it).
YAW_PAD = norm(BODY_HALF)*(.075*(.55+.20/.8))
VIS_PAD = (LIMIT+.016-RADIUS)+YAW_PAD+MIN_FEATURE/2


def coverage_gaps(hits,bearing,radius,*,end=None):
    rays = np.asarray(hits,float)-LIDAR_ORIGIN
    a = np.sort(np.arctan2(rays[:,1],rays[:,0]))
    if len(a)<120 or not np.isfinite(rays).all() or not np.isfinite(radius) or radius<=0:
        return None
    # Only the current real returns delimit an angular gap. Never fill
    # missing beams or count a prior scan as observed free space.
    right = np.r_[a[1:],a[0]+2*np.pi]
    widths = right-a
    mid = (a+right)/2
    relative_mid = mid-bearing
    angle = np.abs(np.arctan2(np.sin(relative_mid),np.cos(relative_mid)))
    nearest = np.maximum(0.,angle-widths/2)
    leading = nearest<=1.66  # retain existing leading sector
    if end is None:
        # Legacy recovery/public API callers supply an enclosing radius.
        # Convert to the same stopping translation convention.
        end = np.array([np.cos(bearing),np.sin(bearing)])*max(0.,radius-LIMIT-.016-.012)
    end = np.asarray(end,float)
    if end.shape!=(2,) or not np.isfinite(end).all():
        return None
    half = BODY_HALF+VIS_PAD
    lo = -half+np.minimum(0.,end)-LIDAR_ORIGIN
    hi = half+np.maximum(0.,end)-LIDAR_ORIGIN
    # Conservative AABB of the translated and inflated footprint. For each
    # gap, the largest ray exit distance occurs at an endpoint or corner.
    # Compute it without approximating all flank rays by forward reach.
    def ray_exit(theta):
        c,s = np.cos(theta),np.sin(theta)
        with np.errstate(divide='ignore',invalid='ignore'):
            tx = np.where(c>0,hi[0]/c,lo[0]/c)
            ty = np.where(s>0,hi[1]/s,lo[1]/s)
        return np.minimum(tx,ty)
    # A circular feature can hide only if its centre is at least its
    # radius from BOTH bordering rays. The maximum of the smaller signed
    # perpendicular distance occurs at a box corner or at the bisector
    # intersecting a box edge. This avoids using maximum radial reach at
    # the very edge of a gap (where a feature cannot hide).
    hidden_radius = ray_exit(mid)*np.sin(widths/2)
    for x in (lo[0],hi[0]):
        for y in (lo[1],hi[1]):
            theta = np.arctan2(y,x)
            inside = (theta-a)%(2*np.pi)<=widths+1e-12
            d1 = np.cos(a)*y-np.sin(a)*x
            d2 = np.sin(right)*x-np.cos(right)*y
            hidden_radius = np.where(inside,np.maximum(hidden_radius,np.minimum(d1,d2)),hidden_radius)
    unsafe = (hidden_radius>=MIN_FEATURE/2) | (widths>=np.pi)
    # Diagnostic width equivalent, not an independent acceptance threshold.
    radial = ray_exit(mid)
    allowed = 2*np.arcsin(np.minimum(1.,MIN_FEATURE/(2*radial)))
    return [(float(np.rad2deg(relative_mid[i]%(2*np.pi))),float(np.rad2deg(widths[i])),
             float(np.rad2deg(allowed[i]))) for i in np.flatnonzero(leading & unsafe)]


def observed(hits,bearing,radius,*,end=None):
    gaps = coverage_gaps(hits,bearing,radius,end=end)
    return gaps is not None and not gaps


class Escape:
    def __init__(self):
        self.mode = 'navigate'
        self.attempts = 0
        self.max_attempts = 3
        self.side = 0
        self.axis_only = False

    def update(self,hits,pts,pos,now,active,measured=None,heading=0.):
        front = hits[(hits[:,0]>0)&(np.abs(hits[:,1])<=.21)]
        d = norm(front,axis=1).min() if len(front) else np.inf
        # Axis commissioning: begin a side bypass before the reactive reverse
        # zone, only if the full lateral tube and current angular coverage pass.
        # At startup do not enter a recovery state until motion is armed.
        if self.axis_only and self.mode=='navigate' and active and .31<=d<.45:
            if self.attempts>=self.max_attempts:
                return ZERO,'recovery_exhausted'
            if any(swept_clear(pts,np.array([0.,sign*.28])) and observed(hits,sign*np.pi/2,.44,end=np.array([0.,sign*.28])) for sign in (1,-1)):
                self.attempts += 1
                self.mode = 'side_brake'
                self.since = now
                return ZERO,'tracking'
        if self.mode=='side_brake':
            if now-self.since<.20 or (measured is not None and norm(measured)>.025):
                if now-self.since>1.:
                    return ZERO,'recovery_brake_timeout'
                return ZERO,'tracking'
            self.mode = 'choose_side'
            self.since = now
            return ZERO,'tracking'
        if self.mode=='navigate' and d<.31:
            if not rear_clear(hits,pts):
                if not active:
                    return ZERO,'rear_unverified'
                if self.attempts>=self.max_attempts:
                    return ZERO,'recovery_exhausted'
                if any(swept_clear(pts,np.array([0.,sign*.28])) and observed(hits,sign*np.pi/2,.44,end=np.array([0.,sign*.28])) for sign in (1,-1)):
                    self.attempts += 1
                    self.mode = 'choose_side'
                    self.since = now
                    return ZERO,'tracking'
                return ZERO,'rear_unverified'
            if not active:
                return ZERO,'tracking'
            if self.attempts>=self.max_attempts:
                return ZERO,'recovery_exhausted'
            self.attempts += 1
            self.mode = 'brake'
            self.start = pos.copy()
            self.since = now
            return ZERO,'tracking'
        if self.mode in ('brake','reverse'):
            if self.mode=='brake' and now-self.since<.20:
                return ZERO,'tracking'
            if self.mode=='brake':
                if measured is not None and norm(measured)>.025:
                    if now-self.since>1.:
                        return ZERO,'recovery_brake_timeout'
                    return ZERO,'tracking'
                self.mode = 'reverse'
                self.since = now
            if d>=.36 or self.start[0]-pos[0]>=.08 or now-self.since>=1.4:
                if d<.31:
                    return ZERO,'reverse_no_clearance'
                self.mode = 'choose_side'
                self.since = now
                return ZERO,'tracking'
            if not rear_clear(hits,pts):
                return ZERO,'rear_unverified'
            return np.array([-.06,0.,0.]),'tracking'
        if self.mode=='choose_side':
            if now-self.since<.20:
                return ZERO,'tracking'
            options = []
            for sign in (1,-1):
                end = np.array([0.,sign*.28])
                if swept_clear(pts,end) and observed(hits,sign*np.pi/2,.44,end=np.array([0.,sign*.28])):
                    options.append((norm(pts-end,axis=1).min(),sign))
            if not options:
                return ZERO,'no_side_clear'
            self.side = max(options)[1]
            self.mode = 'sidestep'
            self.start = pos.copy()
            self.side_axis = np.array([-np.sin(heading),np.cos(heading)])*self.side
            self.since = now
        if self.mode=='sidestep':
            progress = float((pos-self.start)@self.side_axis)
            if self.axis_only:
                ahead = pts[(pts[:,0]>0)&(pts[:,0]<.65)&(np.abs(pts[:,1])<.30)]
                if progress>=.12 and not len(ahead):
                    self.mode = 'navigate'
                elif progress>=.60 or now-self.since>18.:
                    return ZERO,'sidestep_stalled'
            elif progress>=.12:
                self.mode = 'navigate'
            elif now-self.since>4.:
                return ZERO,'sidestep_stalled'
            if self.mode=='sidestep' and (not swept_clear(pts,np.array([0.,self.side*.18]))
                  or not observed(hits,self.side*np.pi/2,.44,end=np.array([0.,self.side*.18]))):
                return ZERO,'side_blocked'
        return None
