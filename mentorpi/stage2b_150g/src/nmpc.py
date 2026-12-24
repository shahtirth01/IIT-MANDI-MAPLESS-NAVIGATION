"""Constrained nonlinear direct shooting with continuous two-input samples."""
import numpy as np
import lab_limits
from lab_limits import FUNNEL_ANGLE, MAX_FORWARD, MAX_HEADING, HARD_HEADING, MAX_TURN_RATE
from planner import DT, N_P, LIMIT, unit, norm

SAFE = LIMIT+.016
RESERVE = .307  # Maintain feasibility of the next subgoal connection.
RECOVERY_RESERVE = .287
COMPACT_RESERVE = SAFE+.012
NORMAL_SAFE = .252  # extra planning cushion only; hard SAFE+brake unchanged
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

    Retain the original conservative approach corridor even when a turn
    beyond 90 degrees temporarily decreases world x.
    """
    x=xy@unit(-yaw0)
    y=lateral+xy@unit(np.pi/2-yaw0)
    allowance=remaining+.020-x
    return (allowance>=0.)&(abs(y)<=.020+np.maximum(0.,allowance)*np.tan(FUNNEL_ANGLE))


def feasible(tree,vis, u, yaw0, lateral, goal, remaining=None, *, require_progress=True, reserve=RESERVE, audit=None):
    xy,yaw = predict(u)
    start = np.zeros_like(xy)
    start[:,1:] = xy[:,:-1]
    # Midpoint lower bound along each chord, including a curved-step allowance.
    d = tree.query(.5*(start+xy))[0] - .5*DT*u[:,:,0] - .0002
    v = u[:,:,0]
    brake = v*(.55+v/.8)
    y = lateral + xy@unit(np.pi/2-yaw0)
    # Do not expand the planning envelope. A measured overshoot can
    # generate a corrective trajectory starting from its actual heading.
    cap = HARD_HEADING if abs(yaw0)<=MAX_HEADING else abs(yaw0)
    valid = np.ones(len(u),dtype=bool)
    def gate(name,mask):
        valid[:] &= mask
        if audit is not None:
            audit[name]=audit.get(name,0)+int((~mask).sum())
    gate('reserve',(d>=reserve).all(axis=1))
    planning_safe=NORMAL_SAFE if reserve>=RECOVERY_RESERVE else SAFE
    gate('brake',(d>=planning_safe+brake).all(axis=1))
    gate('lateral',(np.abs(y)<=lab_limits.LATERAL_LIMIT).all(axis=1))
    gate('heading',(abs(yaw+yaw0)<=cap).all(axis=1))
    if abs(yaw0)>HARD_HEADING:
        valid &= False
    if abs(yaw0)>MAX_HEADING:
        world_yaw=yaw+yaw0
        # Outside the nominal envelope, no forward translation or further
        # outward turn is admitted. Resume translation only within it.
        outside=np.abs(world_yaw)>MAX_HEADING
        # Include the start of each step: can't translate during crossover.
        start_yaw=np.concatenate((np.full((len(u),1),yaw0),world_yaw[:,:-1]),axis=1)
        outside |= np.abs(start_yaw)>MAX_HEADING
        gate("inward",((~outside)|((u[:,:,0]<=1.e-8)&(u[:,:,1]*np.sign(yaw0)<=1.e-8))).all(axis=1))
        if require_progress:
            gate("return",np.abs(world_yaw[:,-1])<=MAX_HEADING)
    if audit is not None:
        audit['samples']=audit.get('samples',0)+len(u)
    gate('velocity',((u>=LOW)&(u<=HIGH)).all(axis=(1,2)))
    # Half-step intersample allowance. Include the unreachable tail
    # during braking along the direction of motion at each prediction.
    stop_xy=xy+brake[:,:,None]*unit(yaw)
    if remaining is not None:
        gate("funnel",(goal_funnel(xy,yaw0,lateral,remaining)&
                  goal_funnel(stop_xy,yaw0,lateral,remaining)).all(axis=1))
    omega=abs(u[:,:,1])
    sample_pad=np.maximum(.009,.5*DT*(v+.14*omega))
    # Bound additional rotation and deviation from the straight braking
    # segment separately, using the assumed reaction and braking times.
    angle_bound=omega*(.55+omega)
    rotation_pad=.14*angle_bound
    drift=brake*omega*(.55+v/.4)
    allowance=sample_pad+drift
    gate("visibility",vis.check(xy,yaw,allowance,rotation_pad,end=stop_xy).all(axis=1))
    # Terminal envelope: maintain stopping clearance and reduce pose error.
    err = goal-xy
    dist2 = np.sum(err**2,axis=2)
    angle = wrap(yaw-np.arctan2(err[:,:,1],err[:,:,0]))
    initial = np.arctan2(goal[1],goal[0])
    terminal = dist2[:,-1]+.04*angle[:,-1]**2
    if require_progress:
        gate("progress",terminal<=goal@goal+.04*initial**2+1e-7)
    return valid,d,dist2,angle,terminal


def optimize(tree,vis, goal, last, yaw0, lateral, rng, remaining=None, *, recovery=False, reserve=RESERVE, require_progress=True, audit=None, turn_cap=MAX_TURN_RATE):
    """Bounded cross-entropy search, 15 independent pairs including the first."""
    if not .18<=turn_cap<=MAX_TURN_RATE or abs(last[1])>turn_cap+1.e-9:
        raise ValueError('yaw_regulation_cap')
    low=np.array([0.,-turn_cap])
    high=np.array([MAX_FORWARD,turn_cap])
    bearing = np.arctan2(goal[1],goal[0])
    nominal = np.zeros((N_P,2))
    nominal[:,0] = np.clip((norm(goal)-.028)/(DT*np.arange(N_P,0,-1)),0,MAX_FORWARD)
    nominal[:,1] = np.clip(bearing/(N_P*DT),-MAX_TURN_RATE,MAX_TURN_RATE)
    # The higher maximum speed can be infeasible near a return. Seed
    # the search with a local stopping-speed estimate, then score normally.
    planning_safe=NORMAL_SAFE if reserve>=RECOVERY_RESERVE else SAFE
    room=max(0.,float(tree.query([0.,0.])[0])-planning_safe)
    stopping_speed=.4*(np.sqrt(.55**2+5*room)-.55)
    compact=reserve<RECOVERY_RESERVE
    nominal[:,0]=np.minimum(nominal[:,0],stopping_speed*(.8 if compact else 1.))
    mean = nominal.copy()
    sigma = np.array([.012,.06]) if compact else np.array([.065,.30])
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
        if abs(yaw0)>MAX_HEADING:
            # Pure inward rotation. Every sample still passes swept checks.
            U[11] = [0.,-np.sign(yaw0)*MAX_TURN_RATE]
        if recovery and abs(yaw0)<=MAX_HEADING:
            # Explicit turn-first/slow-advance seeds when ordinary shooting
            # has no useful command. They still respect full swept checks.
            sign=np.sign(bearing)
            for j,steps in enumerate((3,6,9,12)):
                U[11+j]=[.08,sign*.15]
                U[11+j,:steps]=[0.,sign*MAX_TURN_RATE]

        if compact:
            # Explicit low-speed straight and gentle steering candidates.
            # These remain subject to all swept, braking and visibility gates.
            crawl=min(.05,.8*stopping_speed)
            gentle=float(np.clip(bearing/(N_P*DT),-.04,.04))
            U[15]=[crawl,0.]
            U[16]=[crawl,gentle]
            U[17]=[.6*crawl,0.]
            U[18]=[.6*crawl,gentle]
        if best is not None:
            U[6] = best
        np.clip(U,low,high,out=U)
        prev = last
        for i in range(N_P):
            U[:,i] = np.maximum(prev-RATE,np.minimum(prev+RATE,U[:,i]))
            prev = U[:,i]
        ok,d,r2,ang,terminal = feasible(tree,vis,U,yaw0,lateral,goal,remaining,
                                             reserve=reserve,require_progress=require_progress,audit=audit)
        if recovery and not require_progress:
            # Never label another static plan a successful recovery.
            moving = (U[:,0,0]>=.020)|(abs(U[:,0,1])>=.030)
            if audit is not None: audit["static"]=audit.get("static",0)+int((~moving).sum())
            ok &= moving
        if audit is not None:
            audit['accepted']=audit.get('accepted',0)+int(ok.sum())
        if not ok.any():
            break
        du = U.copy()
        du[:,0] -= last
        du[:,1:] -= U[:,:-1]
        cost = (RUN_WEIGHT*r2 + 1.3*ang**2 + np.sum(U**2*[.12,.06]+du**2*[1.,.45],axis=2)
                + .3*(planning_safe/np.maximum(d,.01))**2).sum(axis=1)+TERMINAL_WEIGHT*terminal
        if compact:cost+=np.sum(2.*U[:,:,1]**2,axis=1)
        cost[~ok] = np.inf
        elite = cost.argsort()[:min(7,int(ok.sum()))]
        k = elite[0]
        if cost[k]<best_cost:
            best_cost = cost[k]
            best = U[k].copy()
        mean = U[elite].mean(axis=0)
        sigma = np.maximum([.003,.01] if compact else [.009,.04],U[elite].std(axis=0)*.9)
    return best
