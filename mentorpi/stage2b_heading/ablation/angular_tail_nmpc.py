"""Constrained nonlinear direct shooting with continuous two-input samples."""
import numpy as np
from lab_limits import MAX_FORWARD, MAX_HEADING, MAX_TURN_RATE
from planner import DT, N_P, LIMIT, unit, norm

SAFE = LIMIT+.016
RESERVE = SAFE+.055  # Maintain feasibility of the next subgoal connection.
RECOVERY_RESERVE = SAFE+.035  # extra planning cushion only; hard SAFE+brake unchanged
RATE = np.array([.04,.05])
RUN_WEIGHT = 10.
TERMINAL_WEIGHT = 90.
LOW = np.array([0.,-MAX_TURN_RATE])
HIGH = np.array([MAX_FORWARD,MAX_TURN_RATE])


def wrap(angle):
    return np.arctan2(np.sin(angle),np.cos(angle))


def predict(u):
    """Batch of controls in body coordinates, local initial pose (0,0,0)."""
    delta = DT*u[:,:,1]
    yaw = delta.cumsum(axis=1)
    xy = np.cumsum(DT*u[:,:,:1]*unit(yaw-.5*delta),axis=1)
    return xy,yaw


def goal_funnel(xy, yaw0, lateral, remaining):
    """Forward-only terminal reachability envelope in the original start frame.

    A point past the requested goal cannot be recovered under the signed
    heading bound. Reserve lateral progress before running out of x distance.
    This is a geometric necessary condition, not a convergence certificate.
    """
    x=xy@unit(-yaw0)
    y=lateral+xy@unit(np.pi/2-yaw0)
    allowance=remaining+.020-x
    return (allowance>=0.)&(abs(y)<=.020+np.maximum(0.,allowance)*np.tan(MAX_HEADING))


def feasible(tree,vis, u, yaw0, lateral, goal, remaining=None, *, require_progress=True, reserve=RESERVE):
    xy,yaw = predict(u)
    start = np.zeros_like(xy)
    start[:,1:] = xy[:,:-1]
    # Midpoint lower bound along each chord, including a curved-step allowance.
    d = tree.query(.5*(start+xy))[0] - .5*DT*u[:,:,0] - .0002
    v = u[:,:,0]
    brake = v*(.55+v/.8)
    y = lateral + xy@unit(np.pi/2-yaw0)
    valid = ((d>=np.maximum(reserve,SAFE+brake))&(np.abs(y)<=.65)&(abs(yaw+yaw0)<=MAX_HEADING)).all(axis=1)
    valid &= ((u>=LOW)&(u<=HIGH)).all(axis=(1,2))
    # Half-step intersample allowance. Include the unreachable tail
    # during braking along the direction of motion at each prediction.
    stop_xy=xy+brake[:,:,None]*unit(yaw)
    if remaining is not None:
        valid &= (goal_funnel(xy,yaw0,lateral,remaining)&
                  goal_funnel(stop_xy,yaw0,lateral,remaining)).all(axis=1)
    omega=abs(u[:,:,1])
    sample_pad=np.maximum(.009,.5*DT*(v+.14*omega))
    # Bound additional rotation and deviation from the straight braking
    # segment separately, using the assumed reaction and braking times.
    angle_bound=omega*(.55+omega)
    # Include the signed rotational stopping tail, just as translation
    # already includes braking. Keep a small planning-only margin from
    # the measured heading stop; if already inside that margin permit
    # inward motion, never enlarge it by issuing a farther outward turn.
    heading_cap=max(MAX_HEADING-np.deg2rad(2.),abs(yaw0))
    world_yaw=yaw+yaw0
    stop_yaw=world_yaw+np.sign(u[:,:,1])*angle_bound
    valid &= ((abs(world_yaw)<=heading_cap+1.e-8)&
              (abs(stop_yaw)<=heading_cap+1.e-8)).all(axis=1)
    rotation_pad=.14*angle_bound
    drift=brake*omega*(.55+v/.4)
    allowance=sample_pad+drift
    valid &= vis.check(xy,yaw,allowance,rotation_pad,end=stop_xy).all(axis=1)
    # Terminal envelope: maintain stopping clearance and reduce pose error.
    err = goal-xy
    dist2 = np.sum(err**2,axis=2)
    angle = wrap(yaw-np.arctan2(err[:,:,1],err[:,:,0]))
    initial = np.arctan2(goal[1],goal[0])
    terminal = dist2[:,-1]+.04*angle[:,-1]**2
    if require_progress:
        valid &= terminal<=goal@goal+.04*initial**2+1e-7
    return valid,d,dist2,angle,terminal


def optimize(tree,vis, goal, last, yaw0, lateral, rng, remaining=None, *, recovery=False, reserve=RESERVE, require_progress=True):
    """Bounded cross-entropy search, 15 independent pairs including the first."""
    bearing = np.arctan2(goal[1],goal[0])
    nominal = np.zeros((N_P,2))
    nominal[:,0] = np.clip((norm(goal)-.028)/(DT*np.arange(N_P,0,-1)),0,MAX_FORWARD)
    nominal[:,1] = np.clip(bearing/(N_P*DT),-MAX_TURN_RATE,MAX_TURN_RATE)
    # The higher maximum speed can be infeasible near a return. Seed
    # the search with a local stopping-speed estimate, then score normally.
    room=max(0.,float(tree.query([0.,0.])[0])-SAFE)
    stopping_speed=.4*(np.sqrt(.55**2+5*room)-.55)
    nominal[:,0]=np.minimum(nominal[:,0],stopping_speed)
    mean = nominal.copy()
    sigma = np.array([.065,.30])
    best = None
    best_cost = np.inf
    for _ in range(3):
        noise = rng.standard_normal((40,5,2)).repeat(3,axis=1)
        U = mean+sigma*noise
        U[0] = nominal
        U[1] = mean
        U[2] = [0.,np.clip(bearing*2,-MAX_TURN_RATE,MAX_TURN_RATE)]
        U[3] = [MAX_FORWARD,0.]
        U[4] = [MAX_FORWARD,np.clip(bearing*2,-MAX_TURN_RATE,MAX_TURN_RATE)]
        U[5] = 0.
        U[7] = [.10,0.]
        U[8] = [.10,np.clip(bearing*2,-MAX_TURN_RATE,MAX_TURN_RATE)]
        U[9] = [.10,nominal[0,1]]
        U[10] = [.08,0.]
        if recovery:
            # Explicit turn-first/slow-advance seeds when ordinary shooting
            # has no useful command. They still respect full swept checks.
            sign=np.sign(bearing)
            for j,steps in enumerate((3,6,9,12)):
                U[11+j]=[.08,sign*.15]
                U[11+j,:steps]=[0.,sign*MAX_TURN_RATE]

        if best is not None:
            U[6] = best
        np.clip(U,LOW,HIGH,out=U)
        prev = last
        for i in range(N_P):
            U[:,i] = np.maximum(prev-RATE,np.minimum(prev+RATE,U[:,i]))
            prev = U[:,i]
        ok,d,r2,ang,terminal = feasible(tree,vis,U,yaw0,lateral,goal,remaining,
                                             reserve=reserve,require_progress=require_progress)
        if recovery and not require_progress:
            # Never label another static plan a successful recovery.
            ok &= (U[:,0,0]>=.020)|(abs(U[:,0,1])>=.030)
        if not ok.any():
            break
        du = U.copy()
        du[:,0] -= last
        du[:,1:] -= U[:,:-1]
        cost = (RUN_WEIGHT*r2 + 1.3*ang**2 + np.sum(U**2*[.12,.06]+du**2*[1.,.45],axis=2)
                + .3*(SAFE/np.maximum(d,.01))**2).sum(axis=1)+TERMINAL_WEIGHT*terminal
        cost[~ok] = np.inf
        elite = cost.argsort()[:min(7,int(ok.sum()))]
        k = elite[0]
        if cost[k]<best_cost:
            best_cost = cost[k]
            best = U[k].copy()
        mean = U[elite].mean(axis=0)
        sigma = np.maximum([.009,.04],U[elite].std(axis=0)*.9)
    return best
