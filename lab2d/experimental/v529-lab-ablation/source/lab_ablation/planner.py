"""Stage 2 shared controller. SI, body x forward, y left. No world geometry."""
import numpy as np
from scipy.linalg import cho_solve, solve_triangular
from scipy.spatial import cKDTree
from threadpoolctl import threadpool_limits

DT, RADIUS, BUFFER, SPEED, RATE = .1, .16, .05, .10, .04
# Additional space for range noise, swept sampling and tracking lag.
D_SAFE = RADIUS + BUFFER + .026
LIMIT = D_SAFE  # compatibility for adapter and recovery
R_OC, N_P, N_C = 2., 15, 3
ROBUST_EXTRA = .010  # retained pending stopping/slip measurements
# Base-frame range may include the mounting offset; raw scan bounds are checked in robot.cloud.
MAX_BASE_RANGE = 12.16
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
        self.kl = None  # No KL measurement before the first GP update.
        self.noise = .045**2
        self.last_update_time = None
        self.last_observation_time = None

    def features(self, x):
        return solve_triangular(self.L, kernel(x, self.z).T, lower=True).T

    def predict(self, H):
        var = 1 + np.sum((H @ self.cov-H)*H, axis=1)
        return H @ self.mean, np.maximum(var, 0.)

    def observe(self, beams, ranges, scan_time=None):
        beams, ranges = np.asarray(beams, float), np.asarray(ranges, float)
        valid = (np.isfinite(beams).all(axis=1) & np.isfinite(ranges)
                 & (ranges > 0) & (ranges <= MAX_BASE_RANGE)
                 & (norm(beams, axis=1) > 1e-12))
        self.invalid_count = int((~valid).sum())
        self.kl = None
        if not valid.any():
            return False
        beams, ranges = beams[valid], ranges[valid]
        H = self.features(beams / norm(beams, axis=1)[:,None])
        y = R_OC - np.minimum(ranges, R_OC)
        if scan_time is not None:
            scan_time = float(scan_time)
            if not np.isfinite(scan_time) or (self.last_observation_time is not None and scan_time <= self.last_observation_time):
                raise ValueError("GP scan time regression")
            self.last_observation_time = scan_time
        self.age += 1
        self.kl = None
        if self.updates:
            mu, var = self.predict(H)
            v = var+self.noise
            self.kl = float(.5*np.mean(np.log(v/self.noise)
                                       + (self.noise+(y-mu)**2)/v-1))
            if self.kl <= 1.5:
                return False
        elapsed_ticks = self.age if scan_time is None or self.last_update_time is None else (scan_time-self.last_update_time)/DT
        decay = .35**elapsed_ticks
        self.A = decay*self.A + H.T @ H/self.noise
        self.b = decay*self.b + H.T @ y/self.noise
        L = np.linalg.cholesky(self.eye+self.A)
        self.cov = cho_solve((L, True), self.eye)
        self.mean = self.cov @ self.b
        self.age = 0
        self.last_update_time = scan_time
        self.updates += 1
        return True


def segment_clearance(tree, starts, ends, cap=1.4):
    """Exact point-to-segment clearance, batched; includes segment start."""
    starts, ends = np.broadcast_arrays(np.asarray(starts,float),np.asarray(ends,float))
    shape = starts.shape[:-1]
    starts, ends = starts.reshape(-1,2), ends.reshape(-1,2)
    # Keep all points that might beat a 1.4 m lower bound. Values above 1.4 m
    # are irrelevant to hard safety and are conservatively capped for scoring.
    reach = max(norm(starts,axis=1).max(), norm(ends,axis=1).max())
    cloud = tree.data[norm(tree.data,axis=1)<=reach+cap]
    if len(cloud)>1000:
        cloud = np.unique(cloud,axis=0)
    result = np.full(len(starts),cap)
    if len(cloud):
        for lo in range(0,len(starts),128):
            st, en = starts[lo:lo+128], ends[lo:lo+128]
            delta = en-st
            # Squared distance using dot products, without a large 3-D tensor.
            delta2 = np.sum(delta*delta,axis=1)[:,None]
            radial2 = np.sum(cloud*cloud,axis=1)[None,:]+np.sum(st*st,axis=1)[:,None]-2*(st@cloud.T)
            proj = delta@cloud.T-np.sum(st*delta,axis=1)[:,None]
            t = np.clip(proj/np.maximum(delta2,1e-24),0.,1.)
            dist2 = (radial2+t*(t*delta2-2*proj)).min(axis=1)
            result[lo:lo+len(st)] = np.minimum(cap,np.sqrt(np.maximum(0.,dist2)))
    return result.reshape(shape)


def path_clearance(tree, pos):
    starts = np.concatenate((np.zeros_like(pos[:,:1]),pos[:,:-1]),axis=1)
    # For short rollout segments the midpoint distance minus half the length
    # is a guaranteed lower bound (distance to a set is 1-Lipschitz).
    # Refine exactly near the hard boundary; far-away values remain lower bounds.
    lower = np.maximum(0.,tree.query((starts+pos)*.5)[0]-.5*norm(pos-starts,axis=2))
    near = lower < .35
    if near.any():
        lower[near] = segment_clearance(tree,starts[near],pos[near],cap=.35)
    return lower


def subgoal(tree, gp, goal, previous, penalty=None, reserve=.262, diagnostics=None):
    distance = norm(goal)
    if distance <= 1e-9:
        return np.asarray(goal,float).copy()
    # Direct goal first, but only if it satisfies the same hard clearance and policy.
    if distance <= 1.1:
        direct = float(segment_clearance(tree,np.zeros(2),goal,cap=.35))
        permitted = penalty is None or np.isfinite(penalty(goal.reshape(1,1,2))).all()
        if direct >= D_SAFE and permitted:
            if diagnostics is not None:
                diagnostics.update(selector_direct=True,selector_margin_m=direct-D_SAFE)
            return goal.copy()
    forward = goal/distance
    angle = np.deg2rad(np.arange(-105,106,3))
    rays = unit(angle + np.arctan2(*forward[::-1]))
    lengths = np.minimum([.20,.38,.75,1.1],distance)
    if distance <= 1.1:
        lengths = np.unique(lengths)[::-1]
    ends = rays[None,:,:]*lengths[:,None,None]
    clearance = segment_clearance(tree,np.zeros(2),ends,cap=.35)
    ok = clearance >= D_SAFE
    policy = np.zeros_like(clearance) if penalty is None else penalty(ends)
    ok &= np.isfinite(policy)
    if diagnostics is not None:
        diagnostics.update(selector_direct=False,selector_rejected=int((clearance<D_SAFE).sum()),
                           selector_best_shortfall_m=float(max(0.,D_SAFE-clearance.max())))
    # Existing preference for meaningful steps, only after policy filtering.
    if ok[lengths>=.35].any():
        ok[lengths<.35] = False
    if not ok.any():
        return None
    mu, var = gp.predict(gp.features(rays))
    lower = R_OC-mu-2*np.sqrt(var)
    risk = np.maximum(0.,lengths[:,None]+D_SAFE-lower)
    # Old reserve is a soft preference, not another feasibility boundary.
    # Physical radius is the floor of the preferred expanding envelope.
    ramp_base = max(RADIUS,min(reserve,float(norm(tree.data,axis=1).min())-.001)) if len(tree.data) else reserve
    preferred = np.minimum(reserve,ramp_base+.17*lengths[:,None])
    cost = (norm(goal-ends,axis=2)+.06*np.abs(angle)
            +.085*(.08/np.maximum(.04,clearance-RADIUS))**2
            +.085*np.maximum(0.,preferred-clearance)/reserve
            +.32*risk+.13*np.sqrt(var)+policy)
    if previous is not None:
        # Caller supplies previous target in this same body frame.
        cost += .18*norm(ends-previous,axis=2)
    ix = np.argmin(cost[ok])
    if diagnostics is not None:
        diagnostics['selector_margin_m'] = float(clearance[ok][ix]-D_SAFE)
    return ends[ok][ix]


def shoot(tree, target, last, yaw_error, cautious=False, retreat=False, robust=False, speed_limit=SPEED, admissible=None, diagnostics=None, axis_only=False, axis_ref=None, yaw_rate=None, direction_admissible=None):
    """Finite shooting NMPC with rate-limited controls and yaw stabilization."""
    directions = unit(np.arctan2(*target[::-1])+np.deg2rad(
        [0, -8, 8, -22, 22, -45, 45, -80, 80]))
    if axis_only:
        directions = np.array([[1.,0.],[0.,1.],[0.,-1.]])
    if axis_ref is not None:
        # A reference is a preference, not a feasibility constraint. Each
        # axis gets its own full-horizon rollout, including a safe alternate
        # when the preferred axis is unobserved. Never bypass admissibility.
        pref = np.asarray(axis_ref,float)
        directions = np.vstack((pref, directions[np.linalg.norm(directions-pref,axis=1)>1e-8]))
        distances = np.maximum(0., directions@target)
        distances = np.where(distances>0.,distances,min(.18,norm(target)))
        speeds = np.minimum(speed_limit,1.35*distances)
        xy = (np.array([1.,.55])[:,None,None]*speeds[None,:,None]*directions[None,:,:]).reshape(-1,2)
    else:
        distance = norm(target)
        speeds = min(speed_limit, distance*1.35)*np.array([1., .55])
        xy = (speeds[:,None,None]*directions).reshape(-1,2)
    if axis_ref is None:
        xy = np.vstack((xy, [0.,0.]))
    if cautious:
        # Scale both components together to retain the planned translation bearing.
        xy /= np.maximum(1.,np.abs(xy[:,1:2])/.055)
        xy[:,0] = np.maximum(-.045 if retreat else 0.,xy[:,0])
    if yaw_rate is None:
        refs = np.column_stack((np.tile(xy,(2,1)),
                                np.repeat([np.clip(yaw_error,-.15,.15),0.],len(xy))))
    else:
        refs = np.column_stack((xy,np.full(len(xy),float(yaw_rate))))
    delta = refs-last
    steps = np.arange(1,N_P+1)[None,:,None]
    du = np.maximum(norm(delta[:,:2],axis=1)/RATE, abs(delta[:,2])/.06)
    if cautious:
        du = np.maximum(du,abs(delta[:,1])/.014)
    u = last + delta[:,None,:]*np.minimum(1.,steps/np.maximum(1.,du[:,None,None]))
    if axis_only:
        # Switch axes by braking the old axis to zero before starting the new one.
        # Roll out the transition explicitly, with the existing component rates.
        for i,ref in enumerate(refs):
            if ((abs(last[0])>1e-8 and abs(ref[1])>1e-8) or
                    (abs(last[1])>1e-8 and abs(ref[0])>1e-8)):
                brake_ticks = int(np.ceil(max(abs(last[0])/.04,abs(last[1])/.014)))
                for j in range(N_P):
                    k = j+1
                    if k<=brake_ticks:
                        u[i,j,:2] = last[:2]*max(0.,1-k/brake_ticks)
                    else:
                        ramp = max(1.,abs(ref[0])/.04,abs(ref[1])/.014)
                        u[i,j,:2] = ref[:2]*min(1.,(k-brake_ticks)/ramp)
    if yaw_rate is not None:
        u[:,:,2] = np.where(norm(u[:,:,:2],axis=2)>1e-8,u[:,:,2],0.)
    yaw = DT*np.cumsum(u[:,:,2],axis=1)
    a = yaw-DT*u[:,:,2]
    vel = unit(a)*u[:,:,:1]+unit(a+np.pi/2)*u[:,:,1:2]
    pos = DT*np.cumsum(vel,axis=1)
    nominal = path_clearance(tree,pos)
    hard = nominal.copy()
    d = tree.query(pos)[0]  # unchanged soft-cost sampling
    if robust:
        # Robust shooting: require clearance in a second rollout with 30% lateral loss.
        weak = pos - .30*DT*np.cumsum(unit(a+np.pi/2)*u[:,:,1:2],axis=1)
        hard = np.minimum(hard,path_clearance(tree,weak))
        d = np.minimum(d,tree.query(weak)[0])
    error = np.sum((pos-target)**2,axis=2)
    change = np.diff(u,axis=1,prepend=np.broadcast_to(last,u[:,:1].shape))
    cost = (3*error + 2*(yaw-yaw_error)**2 + .12*np.sum(u*u,axis=2)
            + 1.2*np.sum(change**2,axis=2)
            + .002*(.08/np.maximum(.04,d-RADIUS))**2).sum(axis=1)+9*error[:,-1]
    threshold = D_SAFE + (ROBUST_EXTRA if robust else 0.)
    nominal_min, robust_min = nominal.min(axis=1), hard.min(axis=1)
    valid = robust_min >= threshold
    if axis_only:
        # Check the whole rate-limited rollout, not only its first command.
        valid &= ~np.any((np.abs(u[:,:,0])>1e-8)&(np.abs(u[:,:,1])>1e-8),axis=1)
    cost[~valid] = np.inf
    diag = {} if diagnostics is None else diagnostics
    diag.update(candidate_count=len(u),nominal_collision=int((nominal_min<RADIUS).sum()),
                nominal_rejected=int((nominal_min<D_SAFE).sum()),
                robust_only_rejected=int(((nominal_min>=threshold)&(robust_min<threshold)).sum()),
                hard_margin_rejected=int(((nominal_min>=D_SAFE)&(nominal_min<threshold)).sum()),
                best_shortfall_m=float(max(0.,threshold-robust_min.max())),
                coverage_rejected=0, admissibility_rejected=0, selected_margin_m=None)
    # Try preferred axis first, then actual alternatives ranked by NMPC cost.
    # This preserves continuous lateral ramps on a feasible reference.
    order = np.argsort(cost)
    if axis_ref is not None:
        preferred = (refs[:,:2]@np.asarray(axis_ref,float))>1e-8
        order = np.r_[order[preferred[order]],order[~preferred[order]]]
    for i in order:
        if not np.isfinite(cost[i]):
            break
        # A braking prefix cannot certify a switch to an unobserved axis.
        # Check the first nonzero control in the intended direction too.
        if direction_admissible is not None and axis_only:
            ref = refs[i,:2]
            rn = norm(ref)
            if rn > 1e-8:
                along = u[i,:,:2] @ (ref/rn)
                cross = u[i,:,0]*ref[1]-u[i,:,1]*ref[0]
                indices = np.flatnonzero((along>1e-8)&(abs(cross)<1e-8))
                if not len(indices) or not direction_admissible(u[i,indices[0],:2]):
                    diag['admissibility_rejected'] += 1
                    continue
        if admissible is not None and not admissible(u[i,0]):
            diag['admissibility_rejected'] += 1
            continue
        diag['selected_margin_m'] = float(robust_min[i]-D_SAFE)
        diag['selected_reference'] = refs[i].tolist()
        return u[i]
    return None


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
        self.diagnostics = {}

    def stop(self, reason):
        self.last = ZERO
        self.queue = []
        self.diagnostics['stop_reason'] = reason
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
        if changed or not self.queue or prev is None or norm(prev)<.18:
            target = subgoal(tree,self.gp,g,prev)
            if target is None:
                return self.stop('blocked')
            self.target = pose[:2]+R @ target
            err = yaw_ref-pose[2]
            plan = shoot(tree,target,self.last,np.arctan2(np.sin(err),np.cos(err)))
            self.solves += 1
            if plan is None:
                return self.stop('infeasible')
            self.queue = list(plan[:N_C])
        else:
            self.reused += 1
        cmd = self.queue.pop(0)
        # Recheck even a stored control against this scan and a braking preview.
        if segment_clearance(tree,np.zeros(2),.5*cmd[:2])<D_SAFE:
            return self.stop('brake')
        self.last = cmd
        return cmd.copy(), 'tracking'
