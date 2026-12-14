"""Stage 2 shared controller. SI, body x forward, y left. No world geometry."""
import numpy as np
from scipy.linalg import cho_solve, solve_triangular
from scipy.spatial import cKDTree
from threadpoolctl import threadpool_limits

DT, RADIUS, BUFFER, SPEED, RATE = .1, .16, .05, .10, .04
# Additional space for range noise, swept sampling and tracking lag.
LIMIT = RADIUS + BUFFER + .026
ZERO = np.zeros(3)
norm = np.linalg.norm


def unit(a):
    return np.stack((np.cos(a), np.sin(a)), axis=-1)


def rotation(yaw):
    c, s = unit(yaw)
    return np.array([[c, -s], [s, c]])


def kernel(x, z):
    return np.exp(-np.maximum(0., 1 - x @ z.T) / .15**2)


class AVSGP:
    """Whitened inducing variables, Gaussian likelihood, discounted data terms."""
    def __init__(self):
        self.z = unit(np.arange(48)*np.pi/24)
        self.eye = np.eye(len(self.z))
        self.L = np.linalg.cholesky(kernel(self.z, self.z)+1e-6*self.eye)
        self.A = np.zeros_like(self.eye)
        self.b = np.zeros(len(self.z))
        self.updates = self.age = 0
        self.noise = .045**2

    def features(self, x):
        return solve_triangular(self.L, kernel(x, self.z).T, lower=True).T

    def predict(self, H):
        var = 1 + np.sum((H @ self.cov-H)*H, axis=1)
        return H @ self.mean, np.maximum(var, 0.)

    def observe(self, beams, ranges):
        H = self.features(beams)
        y = 2. - np.minimum(ranges, 2.)
        self.age += 1
        self.kl = None
        if self.updates:
            mu, var = self.predict(H)
            v = var+self.noise
            self.kl = float(.5*np.mean(np.log(v/self.noise)
                                       + (self.noise+(y-mu)**2)/v-1))
            if self.kl <= 1.5:
                return False
        decay = .35**self.age
        self.A = decay*self.A + H.T @ H/self.noise
        self.b = decay*self.b + H.T @ y/self.noise
        L = np.linalg.cholesky(self.eye+self.A)
        self.cov = cho_solve((L, True), self.eye)
        self.mean = self.cov @ self.b
        self.age = 0
        self.updates += 1
        return True


def subgoal(tree, gp, goal, previous, penalty=None, reserve=.262):
    distance = norm(goal)
    forward = goal/distance
    # Angular segments after footprint erosion. Every surviving sample represents
    # a centreline with full disk width, including the ends of a passage.
    angle = np.deg2rad(np.arange(-105, 106, 3))
    rays = unit(angle + np.arctan2(*forward[::-1]))
    lengths = np.minimum([.20, .38, .75, 1.1], distance)
    if distance <= 1.1:
        lengths = np.unique(lengths)[::-1]
    ends = rays[None,:,:]*lengths[:,None,None]
    # Exact closest point on each segment, for every scan return.
    cloud = tree.data[norm(tree.data,axis=1)<1.4]
    if not len(cloud):
        return forward*min(distance,1.1)
    radial = np.sum(cloud**2,axis=1)
    proj = rays @ cloud.T
    # Radius expands along the ray, so a close start can escape without
    # relaxing the full footprint requirement farther along the segment.
    base = max(.239, min(reserve, np.sqrt(radial.min())-.001))
    slope = .17
    ramp = (reserve-base)/slope
    z = np.minimum(lengths[:,None,None],ramp)
    t = np.clip((proj+base*slope)/(1-slope*slope),0,z)
    ramp_ok = (radial+t*(t-2*proj)-(base+t*slope)**2).min(axis=2)>=-1e-10
    t = np.clip(proj,z,lengths[:,None,None])
    clearance = np.sqrt(np.maximum(0.,(radial+t*(t-2*proj)).min(axis=2)))
    ok = ramp_ok & ((lengths[:,None]<=ramp) | (clearance>=reserve))
    if distance <= 1.1 and ok[0,len(angle)//2]:
        return goal
    # Reserve short alignment steps for constricted entrances.
    if ok[lengths>=.35].any():
        ok[lengths<.35] = False
    if not ok.any():
        # A noisy wall can make an expanding reserve impossible on both sides.
        # Try a short, constant-radius step with at least 4 cm extra reserve.
        t = np.clip(proj,0,lengths[:,None,None])
        clearance = np.sqrt(np.maximum(0.,(radial+t*(t-2*proj)).min(axis=2)))
        ok = (lengths[:,None]<=.21) & (clearance>=.25)
        if not ok.any():
            return None
    mu, var = gp.predict(gp.features(rays))
    lower = 2.-mu-2*np.sqrt(var)
    risk = np.maximum(0., lengths[:,None]+LIMIT-lower)
    cost = (norm(goal-ends,axis=2) + .06*np.abs(angle)
            + .085*(.08/np.maximum(.04,clearance-RADIUS))**2
            + .32*risk + .13*np.sqrt(var))
    if previous is not None:
        cost += .18*norm(ends-previous,axis=2)
    if penalty is not None:
        cost += penalty(ends)
    return ends[ok][np.argmin(cost[ok])]


def shoot(tree, target, last, yaw_error, cautious=False, retreat=False, robust=False):
    """Finite shooting NMPC with rate-limited controls and yaw stabilization."""
    directions = unit(np.arctan2(*target[::-1])+np.deg2rad(
        [0, -8, 8, -22, 22, -45, 45, -80, 80]))
    speeds = min(SPEED, norm(target)*1.35)*np.array([1., .55])
    xy = (speeds[:,None,None]*directions).reshape(-1,2)
    xy = np.vstack((xy, [0.,0.]))
    if cautious:
        # Scale both components together to retain the planned translation bearing.
        xy /= np.maximum(1.,np.abs(xy[:,1:2])/.055)
        xy[:,0] = np.maximum(-.045 if retreat else 0.,xy[:,0])
    refs = np.column_stack((np.tile(xy,(2,1)),
                            np.repeat([np.clip(yaw_error,-.15,.15),0.],len(xy))))
    delta = refs-last
    steps = np.arange(1,16)[None,:,None]
    du = np.maximum(norm(delta[:,:2],axis=1)/RATE, abs(delta[:,2])/.06)
    if cautious:
        du = np.maximum(du,abs(delta[:,1])/.014)
    u = last + delta[:,None,:]*np.minimum(1.,steps/np.maximum(1.,du[:,None,None]))
    yaw = DT*np.cumsum(u[:,:,2],axis=1)
    a = yaw-DT*u[:,:,2]
    vel = unit(a)*u[:,:,:1]+unit(a+np.pi/2)*u[:,:,1:2]
    pos = DT*np.cumsum(vel,axis=1)
    d = tree.query(pos)[0]
    if robust:
        # Robust shooting: require clearance in a second rollout with 30% lateral loss.
        weak = pos - .30*DT*np.cumsum(unit(a+np.pi/2)*u[:,:,1:2],axis=1)
        d = np.minimum(d,tree.query(weak)[0])
    error = np.sum((pos-target)**2,axis=2)
    change = np.diff(u,axis=1,prepend=np.broadcast_to(last,u[:,:1].shape))
    cost = (3*error + 2*(yaw-yaw_error)**2 + .12*np.sum(u*u,axis=2)
            + 1.2*np.sum(change**2,axis=2)
            + .002*(.08/np.maximum(.04,d-RADIUS))**2).sum(axis=1)+9*error[:,-1]
    cost[d.min(axis=1)<(LIMIT+.010 if robust else LIMIT)] = np.inf
    return u[cost.argmin()] if np.isfinite(cost).any() else None


class Planner:
    def __init__(self):
        self.threads = threadpool_limits(limits=1, user_api='blas')
        self.gp = AVSGP()
        self.last = ZERO
        self.target = None
        self.queue = []
        self.solves = self.reused = 0
        self.best = np.inf
        self.idle = 0

    def stop(self, reason):
        self.last = ZERO
        self.queue = []
        return ZERO.copy(), reason

    def step(self, pose, goal, hits, yaw_ref=0.):
        """hits are fresh finite returns transformed to base frame, never a map."""
        if (len(hits)<120 or not np.isfinite(hits).all()
                or not np.isfinite(np.r_[pose,goal,yaw_ref]).all()):
            return self.stop('invalid')
        a = np.sort(np.arctan2(hits[:,1],hits[:,0]))
        if np.diff(np.r_[a,a[0]+2*np.pi]).max()>np.deg2rad(4):
            return self.stop('coverage')
        return self._propose(pose,goal,hits,yaw_ref)

    def _propose(self,pose,goal,hits,yaw_ref):
        """Internal proposal only. Actuator callers must use step for coverage checks."""
        ranges = norm(hits,axis=1)
        if ranges.min()<LIMIT:
            return self.stop('proximity')
        R = rotation(pose[2])
        g = (goal-pose[:2]) @ R
        dist = norm(g)
        if dist <= .035:
            return self.stop('goal')
        if dist < self.best-.025:
            self.best, self.idle = dist, 0
        self.idle += 1
        if self.idle>110:
            return self.stop('stalled')
        tree = cKDTree(hits)
        changed = self.gp.observe(hits/ranges[:,None],ranges)
        prev = None if self.target is None else (self.target-pose[:2]) @ R
        if changed or not self.queue or norm(prev)<.18:
            target = subgoal(tree,self.gp,g,prev)
            if target is None:
                return self.stop('blocked')
            self.target = pose[:2]+R @ target
            err = yaw_ref-pose[2]
            plan = shoot(tree,target,self.last,np.arctan2(np.sin(err),np.cos(err)))
            self.solves += 1
            if plan is None:
                return self.stop('infeasible')
            self.queue = list(plan[:3])
        else:
            self.reused += 1
        cmd = self.queue.pop(0)
        # Recheck even a stored control against this scan and a braking preview.
        if tree.query(np.linspace(0,.5,11)[:,None]*cmd[:2])[0].min()<LIMIT-.004:
            return self.stop('brake')
        self.last = cmd
        return cmd.copy(), 'tracking'
