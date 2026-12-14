"""Supervised one-metre fixed-heading Mecanum trial. Command-based progress."""
import time
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from planner import Planner, ZERO, LIMIT, norm, shoot, subgoal
from robot import matrix, stamp, main as adapter


class Inputs:
    """Match to the newest scan without extrapolating or fusing sources."""
    def __init__(self):
        self.history = {k:deque(maxlen=32) for k in ('/odom_raw','/imu')}

    def record(self,key,pair):
        if key in self.history:
            self.history[key].append(pair)

    def match(self,scan,now,mono):
        target = stamp(scan[0])
        result = [scan]
        for key,rows in self.history.items():
            fresh = [p for p in rows if 0<=now-stamp(p[0])<=.25 and 0<=mono-p[1]<=.25]
            if not fresh:
                raise ValueError('stale '+key)
            result.append(min(fresh,key=lambda p:abs(stamp(p[0])-target)))
        return result


class Detour(Planner):
    def __init__(self):
        super().__init__()
        self.history = deque(maxlen=4)
        self.side = 0

    def step(self,pos,hits):
        ranges = norm(hits,axis=1)
        if len(hits)<120 or not np.isfinite(ranges).all() or ranges.min()<LIMIT+.02:
            return self.stop('proximity')
        self.history.append(hits+pos)
        pts = np.vstack(self.history)-pos
        near = pts[norm(pts,axis=1)<1.5]
        if len(near):
            side = near.copy()
            side[:,1] -= np.clip(side[:,1],-.025,.025)
            pts = np.vstack((hits,near,side))
        if norm(pts,axis=1).min()<LIMIT+.01:
            return self.stop('buffer_proximity')
        g = np.array([1.,0.])-pos
        if norm(g)<=.05:
            return self.stop('estimated_goal')
        if g[0]<-.01:
            return self.stop('overshoot')
        tree = cKDTree(pts)
        self.gp.observe(hits/ranges[:,None],ranges)
        prev = None if self.target is None else self.target-pos
        def bias(ends):
            return np.where(ends[:,:,0]<-.001,np.inf,
                            .65*np.maximum(0.,-self.side*ends[:,:,1]))
        target = subgoal(tree,self.gp,g,prev,bias,reserve=.30)
        if target is None or target[0]<-.001:
            return self.stop('blocked')
        self.target = target+pos
        cross = (g[0]*target[1]-g[1]*target[0])/norm(g)
        if not self.side and abs(cross)>.055:
            self.side = int(np.sign(cross))
        if norm(target-g)<1e-6:
            self.side = 0
        plan = shoot(tree,target,self.last,0.,cautious=True,robust=True)
        self.solves += 1
        if plan is None:
            return self.stop('infeasible')
        u = plan[0]
        if u[0]<0 or abs(u[1])>.055001 or abs(u[2])>1e-8 or norm(u[:2])<1e-6:
            return self.stop('no_translation')
        if tree.query(np.linspace(0,.5,11)[:,None]*u[:2])[0].min()<LIMIT+.01:
            return self.stop('brake')
        self.last = u.copy()
        return u,'tracking'


class AvoidTrial:
    clear_lane = True
    timeout_s = 25.
    def __init__(self):
        self.gate = self.started = None
        self.created = time.monotonic()
        self.inputs = Inputs()
        self.reset()

    def reset(self):
        self.good = 0
        self.last = self.origin = self.odom_time = None
        self.box = None
        self.pos = np.zeros(2)
        self.path = 0.
        self.planner = Detour()
        if self.gate:
            self.gate.clear()

    def step(self,pose,hits,odom,imu,transform,scan_time):
        now = time.monotonic()
        if self.started is not None and now-self.started>=self.timeout_s:
            raise ValueError('time_limit')
        if self.last is not None and not 0<scan_time-self.last<=.18:
            raise ValueError('scan_interval')
        self.last = scan_time
        if (odom.header.frame_id!='odom' or imu.header.frame_id!='imu_link'
                or not np.allclose(matrix(transform.rotation),np.eye(3),atol=.001)
                or not np.allclose([transform.translation.x,transform.translation.y],[-.012,0],atol=.001)):
            raise ValueError('mount_or_frames')
        twist = odom.twist.twist
        v = np.array([twist.linear.x,twist.linear.y])
        if (not np.isfinite(np.r_[pose,v,twist.angular.z,imu.angular_velocity.z]).all()
                or abs(imu.angular_velocity.z)>.15 or abs(twist.angular.z)>.001
                or v[0]<-.001 or norm(v)>.101 or (self.started is None and norm(v)>.001)):
            raise ValueError('unexpected_motion')
        if self.origin is None:
            self.origin = pose.copy()
        if self.started is not None:
            dt = stamp(odom)-self.odom_time
            if not 0<dt<=.20:
                raise ValueError('odom_interval')
            # The vendor raw pose omits vy. Both twist components are commanded.
            self.pos += dt*v
            self.path += dt*norm(v)
            if self.path>1.8 or abs(self.pos[1])>.60:
                raise ValueError('travel_limit')
        self.odom_time = stamp(odom)
        u,state = self.planner.step(self.pos,self.hits_checked(hits))
        if state!='tracking':
            return ZERO,state
        if self.started is None:
            self.good += 1
            if self.good<3 or (self.gate and not self.gate.confirm(time.monotonic())):
                self.planner.stop('waiting')
                return ZERO,'confirming' if self.good<3 else 'ready'
            self.started = now
        return u,state

    def hits_checked(self,hits):
        # Require positive evidence of the intended stationary obstacle at launch.
        if self.started is None:
            front = hits[(hits[:,0]>.35)&(hits[:,0]<.70)&(np.abs(hits[:,1])<.16)]
            if len(front)<5:
                raise ValueError('box_not_seen')
            self.box = np.median(front,axis=0)
        elif np.count_nonzero(norm(hits+self.pos-self.box,axis=1)<.20)<3:
            # Reject losing the reference instead of assuming the box disappeared.
            raise ValueError('box_reference_lost')
        return hits


def main():
    print('1 m supervised detour | estimated travel only | no reverse | 25 s maximum',flush=True)
    adapter(trial=AvoidTrial())
