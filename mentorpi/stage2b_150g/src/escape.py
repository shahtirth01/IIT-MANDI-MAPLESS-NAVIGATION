"""Secondary leading-strip scan check inherited from Route50."""
import numpy as np
from planner import LIMIT, RADIUS, norm

# Measured overall chassis dimensions (m); angular visibility uses a
# swept rectangular bound rather than a circular flank at all bearings.
# Known-obstacle collision checks retain LIMIT and their original reserves.
BODY_HALF = np.array([.212,.171])/2
LIDAR_ORIGIN = np.array([-.012,0.])
MIN_FEATURE = .08  # controlled 8 cm lab profile only
# Inflate the physical rectangle by the same non-shape braking/clearance
# reserve, a bound on rotation during the stopping horizon, and the
# radius of the assumed minimum circular feature (its centre may lie
# outside the actual swept chassis while its edge intersects it).
YAW_PAD = norm(BODY_HALF)*(.075*(.55+.20/.8))
# Preserve the parent blind-wedge inflation independently of observed clearance.
VIS_PAD = .092+YAW_PAD+MIN_FEATURE/2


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
    # Straight forward only. Require visibility across the entire entering front
    # strip, including inflation. Keep wide dropouts and other axes conservative.
    if end[0]>0 and abs(end[1])<1e-9:
        front = np.arctan2(half[1]+.025,half[0]-LIDAR_ORIGIN[0])
        leading &= (nearest<=front) | (widths>=np.deg2rad(20))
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


