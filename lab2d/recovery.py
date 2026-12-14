"""Experimental, simulation-only recovery controller. No ROS motor integration."""
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from planner import Planner, rotation, norm, subgoal, shoot, LIMIT, ZERO
from corridor import covered, gaps, OFFSET


def segment_gap(points, end):
    t = np.clip(points@end / max(end@end,1e-10),0,1)
    return norm(points-t[:,None]*end,axis=1).min()


class Recovery(Planner):
    def __init__(self, allow_reverse=False, robust=True):
        super().__init__()
        self.robust = robust
        self.allow_reverse = allow_reverse
        self.mode = 'TRACK_GOAL'
        self.history = deque(maxlen=4)
        self.crumbs = deque(maxlen=100)
        self.failed = deque(maxlen=6)
        self.tick = self.since = self.retries = 0
        self.side = 0
        self.hit = np.inf
        self.reason = ''
        self.clear_frames = 0

    def change(self, mode):
        if mode!=self.mode:
            self.mode = mode
            self.since = self.tick
            self.queue = []
            self.target = None
            self.clear_frames = 0

    def halt(self, reason):
        self.change('SAFE_STOP')
        self.reason = reason
        return self.stop(reason)

    def step(self, pose, goal, hits, yaw_ref=0., measured=None):
        if self.mode=='SAFE_STOP':
            return self.stop(self.reason)
        self.tick += 1
        if (len(hits)<120 or not np.isfinite(hits).all()
                or not np.isfinite(np.r_[pose,goal,yaw_ref]).all()):
            return self.halt('invalid')
        mid,width = gaps(hits,OFFSET)
        if not covered(mid,width,self.last):
            return self.halt('previous_coverage')
        if measured is not None and (not np.isfinite(measured).all() or
                                     not covered(mid,width,measured)):
            return self.halt('motion_coverage')
        R = rotation(pose[2])
        pos = pose[:2]
        g = (goal-pos)@R
        distance = norm(g)
        if distance<=.035:
            return self.halt('goal')
        ranges = norm(hits,axis=1)
        if ranges.min()<LIMIT:
            return self.halt('proximity')
        # Occupied endpoints only. Never use a past beam to fill a new gap.
        # Four samples span .3 s at 10 Hz. Reset on invalid/discontinuous input.
        self.history.append(hits@R.T+pos)
        nearby = np.vstack([(h-pos)@R for h in self.history])
        nearby = nearby[norm(nearby,axis=1)<1.5]
        if len(nearby):
            keys = np.floor(nearby/.012).astype(int)
            _,idx = np.unique(keys[:,0]*512+keys[:,1],return_index=True)
            nearby = nearby[idx]
            # Conservative lateral envelope via vertical extrusion in body frame.
            side = nearby.copy()
            side[:,1] -= np.clip(side[:,1],-.025,.025)
            cloud = np.vstack((hits,nearby,side))
        else:
            cloud = hits
        if norm(cloud,axis=1).min()<LIMIT:
            return self.halt('buffer_proximity')
        tree = cKDTree(cloud)
        self.gp.observe(hits/ranges[:,None],ranges)
        if self.mode!='BACKTRACK' and (not self.crumbs or norm(self.crumbs[-1]-pos)>.04):
            self.crumbs.append(pos.copy())
        if distance<self.best-.03:
            self.best,self.idle = distance,0
        self.idle += 1
        age = self.tick-self.since
        clear = segment_gap(cloud,g)>=.265 and covered(mid,width,np.r_[g,0.])
        self.clear_frames = self.clear_frames+1 if clear else 0
        if self.mode=='WALL_FOLLOW' and self.clear_frames>=3 and distance<self.hit-.04 and age>=20:
            self.change('TRACK_GOAL')
            self.side = 0
            self.idle = 0
        if self.mode=='AVOID_SUBGOAL' and self.clear_frames>=3 and age>=22:
            self.change('TRACK_GOAL')
            self.side = 0
        if self.mode in ('TRACK_GOAL','AVOID_SUBGOAL') and self.idle>36:
            self.hit = distance
            self.side = self.side or 1
            self.change('WALL_FOLLOW')
        if self.mode=='WALL_FOLLOW' and self.tick-self.since>380:
            return self.halt('wall_timeout')
        if self.mode=='BACKTRACK':
            if len(width):
                return self.halt('retreat_unobserved')
            if self.tick-self.since>400:
                return self.halt('retreat_timeout')
            while self.crumbs and norm(self.crumbs[-1]-pos)<.055:
                self.crumbs.pop()
            if norm(pos-self.retreat_start)>=self.retreat_length or not self.crumbs:
                self.change('WALL_FOLLOW')
                self.last = ZERO
                self.idle = 0
                return ZERO.copy(),'tracking'
            target = (self.crumbs[-1]-pos)@R
            if segment_gap(cloud,target)<LIMIT+.008:
                return self.halt('retreat_obstructed')
        elif self.mode=='WALL_FOLLOW':
            # Positive side follows the left tangent around a frontal obstacle.
            nearest = cloud[norm(cloud,axis=1).argmin()]
            d = norm(nearest)
            normal = nearest/d
            tangent = self.side*np.array([-normal[1],normal[0]])
            target = .35*tangent + np.clip(1.5*(d-.36),-.22,.18)*normal
            target[0] = max(0.,target[0])
            if segment_gap(cloud,target)<LIMIT+.004:
                target = np.array([0.,self.side*.22])
            if segment_gap(cloud,target)<LIMIT+.004:
                return self.retreat(pos,R,mid)
        else:
            prev = None if self.target is None else (self.target-pos)@R
            def penalties(ends):
                cost = np.zeros(ends.shape[:2])
                if self.side and self.tick-self.since<30:
                    cost += .65*np.maximum(0.,-self.side*ends[:,:,1])
                for point,until in self.failed:
                    if until>self.tick:
                        cost += .9*np.exp(-norm(ends-(point-pos)@R,axis=2)**2/.12)
                return cost
            target = subgoal(tree,self.gp,g,prev,penalties,reserve=.297 if self.robust else .262)
            if target is None or target[0]<-.04:
                # Prefer lateral wall following if either side admits a full stride.
                candidates = [np.array([0.,s*.38]) for s in (1,-1)]
                margins = [segment_gap(cloud,v) for v in candidates]
                if max(margins)<LIMIT+.01:
                    return self.retreat(pos,R,mid)
                sign = int(np.sign(self.last[1])) if abs(self.last[1])>.02 else (self.side or 1)
                if margins[0 if sign==1 else 1]<LIMIT+.01:
                    sign = -sign
                self.side = sign
                self.hit = distance
                self.change('WALL_FOLLOW')
                target = np.array([0.,sign*.32])
            cross = (g[0]*target[1]-g[1]*target[0])/distance
            if self.mode=='TRACK_GOAL' and abs(cross)>.055:
                self.change('AVOID_SUBGOAL')
                self.side = int(np.sign(cross))
        self.target = pos+R@target
        err = 0. if len(width) else yaw_ref-pose[2]
        plan = shoot(tree,target,self.last,np.arctan2(np.sin(err),np.cos(err)),cautious=True,
                     retreat=self.mode=='BACKTRACK', robust=self.robust)
        self.solves += 1
        if plan is None:
            return self.halt('infeasible')
        u = plan[0]
        if u[0]<-1e-8 and self.mode!='BACKTRACK':
            return self.retreat(pos,R,mid)
        if not covered(mid,width,u):
            return self.halt('leading_gap')
        if segment_gap(cloud,.5*u[:2])<LIMIT:
            return self.halt('brake')
        self.last = u
        return u.copy(),'tracking'

    def retreat(self,pos,R,mid):
        if not self.allow_reverse or len(mid):
            return self.halt('retreat_unobserved')
        if self.retries>=2 or len(self.crumbs)<4:
            return self.halt('recovery_exhausted')
        self.hit = min(self.hit,self.best)
        self.retries += 1
        self.failed.append((pos.copy() if self.target is None else self.target.copy(),self.tick+650))
        self.retreat_start = pos.copy()
        self.retreat_length = .85 if self.retries==1 else 1.25
        self.side = -self.side if self.side else 1
        self.change('BACKTRACK')
        self.last = ZERO
        return ZERO.copy(),'tracking'
