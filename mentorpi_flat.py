"""Restricted flat-floor shadow planning. No motor output.

Floor continuity is an explicit operator assumption, not a depth measurement.
Only use on a surveyed, enclosed level floor without holes or drop-offs.
"""
import time
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import minimize
from dataclasses import replace
from iit_mandi_navigation import (ARENA_SCALE, Config, Navigator, LocalTerrain,
                                  solve_nmpc, rollout, norm, wrap)

class FlatClearance:
    """Conservative circular footprint against measured obstacle endpoints
    and a finite operator-surveyed rectangle. NOT a drop-off detector.
    Coordinates are in the shared planner's internal scaled units.
    """
    def __init__(self, obstacles, bounds, c):
        self.deadline = None
        self.c = c
        self.radius = .5*np.hypot(c.width,c.length)
        self.bounds = np.asarray(bounds,dtype=float)
        self.tree = cKDTree(obstacles) if len(obstacles) else None

    def margins(self, xy, heading=None):
        if self.deadline is not None and time.monotonic() >= self.deadline:
            raise TimeoutError('Flat NMPC time budget exceeded')
        xy = np.atleast_2d(xy)
        edge = np.min(np.column_stack((xy-self.bounds[:2], self.bounds[2:]-xy)),axis=1)
        d = self.tree.query(xy)[0] if self.tree is not None else np.full(len(xy),np.inf)
        return np.minimum(edge,d)-self.radius-self.c.clearance

    def terms(self, xy, heading):
        xy=np.atleast_2d(xy)
        out=np.zeros((len(xy),5))
        out[:,4]=self.c.clearance/np.clip(self.margins(xy)+self.c.clearance,.1,4*self.c.clearance)
        return out

    def path(self,start,end):
        d=float(norm(end-start))
        xy=np.linspace(start,end,max(2,int(np.ceil(d/.15))+1))
        if self.margins(xy).min()<.075:
            return None
        return self.terms(xy,0).max(axis=0)

def forward_guard(state, obstacles, terrain, distance_m=.20):
    """Extra shadow-only stop envelope; not a certified braking model."""
    delta = obstacles-state[:2]
    cs,sn=np.cos(state[2]),np.sin(state[2])
    forward=delta[:,0]*cs+delta[:,1]*sn
    lateral=-delta[:,0]*sn+delta[:,1]*cs
    corridor=(forward>=0)&(np.abs(lateral)<=terrain.radius+terrain.c.clearance)
    nearest=float(np.min(forward[corridor])/ARENA_SCALE) if np.any(corridor) else None
    travel=distance_m*ARENA_SCALE
    samples=state[:2]+np.linspace(0.,travel,41)[:,None]*np.array([cs,sn])
    surplus=float((terrain.margins(samples).min()-travel/80)/ARENA_SCALE)
    return surplus,nearest

def flat_proposal(state,goal,obstacles,bounds,c):
    """Restricted constant-speed receding-horizon steering optimization.
    The 1.0 m/s and 0.5 rad/s limits are experimental, not yet
    physically calibrated. Shadow validation only until braking is verified. The alternative to a feasible moving plan is always zero.
    No actuator publication; no GP/KL claim for this mode.
    """
    speed=1.0*ARENA_SCALE
    max_yaw=.50
    c=replace(c,v_min=0.,v_max=speed)
    terrain=FlatClearance(obstacles,bounds,c)
    margin=float(terrain.margins(state[:2])[0]/ARENA_SCALE)
    report=dict(flat_pose_margin_m=margin,flat_candidates=0,flat_solver_calls=0,
                flat_speed_model="constant_speed_steering_nmpc_v3")
    zero=np.zeros(2)
    guard_distance=max(.20, speed/ARENA_SCALE*(.25+.30)+.20)
    guard,nearest=forward_guard(state,obstacles,terrain,guard_distance)
    report.update(forward_guard_margin_m=guard,nearest_forward_obstacle_m=nearest,
                  nearest_obstacle_m=float(terrain.tree.query(state[:2])[0]/ARENA_SCALE) if terrain.tree is not None else None)
    if margin<.015:
        return zero,"flat_pose_blocked",report
    distance=float(norm(goal-state[:2]))
    if distance<=c.tolerance:
        return zero,"flat_goal",report
    if guard<.015:
        return zero,"flat_forward_blocked",report
    bearing=float(wrap(np.arctan2(*(goal-state[:2])[::-1])-state[2]))
    if abs(bearing)>np.deg2rad(15):
        return zero,"flat_heading_outside_demo",report
    # Short fixed-speed horizon, with a conservative 0.20 m forward guard.
    # Optimize angular velocity, then convert to the existing virtual steering
    # representation; the actual actuator receives forward speed and yaw rate.
    times=np.linspace(0.,.6,13)
    target=state[:2]+min(distance,speed*times[-1])*(goal-state[:2])/distance
    def trajectory(w, ts=times):
        mid=state[2]+w*ts/2
        ds=speed*ts*np.sinc(w*ts/(2*np.pi))
        return state[:2]+ds[:,None]*np.column_stack((np.cos(mid),np.sin(mid)))
    def constraints(x):
        w=float(x[0])
        # Validate both the prediction horizon and the full 20 cm swept arc.
        arc_times=np.linspace(0.,guard_distance*ARENA_SCALE/speed, max(81,int(np.ceil(guard_distance/.005))+1))
        return np.r_[terrain.margins(trajectory(w))-speed*.025,
                     terrain.margins(trajectory(w,arc_times))-(.015+.0025)*ARENA_SCALE]
    def cost(x):
        w=float(x[0])
        p=trajectory(w)
        return float(np.sum((p[-1]-target)**2)+.1*w*w)
    terrain.deadline=time.monotonic()+.20
    report["flat_candidates"]=1
    report["flat_solver_calls"]=1
    try:
        result=minimize(cost,[0.],method="SLSQP",bounds=[(-max_yaw,max_yaw)],
                        constraints=[dict(type="ineq",fun=constraints)],
                        options=dict(maxiter=25,ftol=1e-8))
        if not result.success or not np.isfinite(result.x).all() or constraints(result.x).min()<0:
            return zero,"flat_no_feasible_solution",report
        w=float(result.x[0])
        if abs(w)>max_yaw+1e-10 or norm(goal-trajectory(w)[-1])>=distance:
            return zero,"flat_no_feasible_solution",report
        steer=float(np.arctan(w*c.wheelbase/speed))
        return np.array([speed,steer]),"flat_proposal",report
    except TimeoutError:
        return zero,"flat_solver_timeout",report
