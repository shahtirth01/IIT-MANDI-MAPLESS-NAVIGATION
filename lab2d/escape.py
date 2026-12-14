"""Short, supervised fixed-heading recovery, in metres in the base frame."""
import numpy as np
from planner import LIMIT, ZERO, norm


def swept_clear(pts,end):
    t = np.clip((pts@end)/(end@end),0.,1.)
    return norm(pts-t[:,None]*end,axis=1).min()>=LIMIT+.01


def rear_clear(hits,pts):
    # Check a 14 cm rear tube including travel beyond the 8 cm request.
    if not swept_clear(pts,np.array([-.14,0.])):
        return False
    return observed(hits,np.pi,.40)


def observed(hits,bearing,radius):
    rays = hits-np.array([-.012,0.])
    a = np.sort(np.arctan2(rays[:,1],rays[:,0])-bearing)
    # Include flanks and lidar offset. Reject missing rear sectors whose
    # chord could hide a 5 cm object at the outer extent of the tube.
    widths = np.diff(np.r_[a,a[0]+2*np.pi])
    mid = a+widths/2
    leading = np.abs(np.arctan2(np.sin(mid),np.cos(mid)))<=1.66+widths/2
    return bool(np.all(widths[leading]<=2*np.arcsin(.05/(2*radius))))


class Escape:
    def __init__(self):
        self.mode = 'navigate'
        self.attempts = 0
        self.side = 0

    def update(self,hits,pts,pos,now,active):
        front = hits[(hits[:,0]>0)&(np.abs(hits[:,1])<=.21)]
        d = norm(front,axis=1).min() if len(front) else np.inf
        if self.mode=='navigate' and d<.31:
            if not rear_clear(hits,pts):
                return ZERO,'rear_unverified'
            if not active:
                return ZERO,'tracking'
            if self.attempts>=2:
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
                if swept_clear(pts,end) and observed(hits,sign*np.pi/2,.44):
                    options.append((norm(pts-end,axis=1).min(),sign))
            if not options:
                return ZERO,'no_side_clear'
            self.side = max(options)[1]
            self.mode = 'sidestep'
            self.start = pos.copy()
            self.since = now
        if self.mode=='sidestep':
            if (pos[1]-self.start[1])*self.side>=.12:
                self.mode = 'navigate'
            elif now-self.since>4.:
                return ZERO,'sidestep_stalled'
            elif (not swept_clear(pts,np.array([0.,self.side*.18]))
                  or not observed(hits,self.side*np.pi/2,.44)):
                return ZERO,'side_blocked'
        return None
