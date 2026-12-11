"""Restricted flat-floor shadow planning. No motor output.

Floor continuity is an explicit operator assumption, not a depth measurement.
Only use on a surveyed, enclosed level floor without holes or drop-offs.
"""
import time
import numpy as np
from scipy.spatial import cKDTree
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
    """Independent short-horizon SLSQP proposal, starting from rest.
    Deliberately no reverse, no cached commands, no actuator publication.
    """
    c=replace(c,v_min=0.,v_max=.05*ARENA_SCALE,
              stride_limit=.05*ARENA_SCALE,terminal_radius=.015*ARENA_SCALE,
              control_blocks=2)
    terrain=FlatClearance(obstacles,bounds,c)
    margin=float(terrain.margins(state[:2])[0]/ARENA_SCALE)
    report=dict(flat_pose_margin_m=margin,flat_candidates=0,flat_solver_calls=0)
    zero=np.zeros(2)
    guard,nearest=forward_guard(state,obstacles,terrain)
    report.update(forward_guard_margin_m=guard,nearest_forward_obstacle_m=nearest,
                  nearest_obstacle_m=float(terrain.tree.query(state[:2])[0]/ARENA_SCALE) if terrain.tree is not None else None)
    if margin<.015:
        return zero,"flat_pose_blocked",report
    distance=float(norm(goal-state[:2]))
    if distance<=c.tolerance:
        return zero,"flat_goal",report
    if guard<0.:
        return zero,"flat_forward_blocked",report
    bearing=float(wrap(np.arctan2(*(goal-state[:2])[::-1])-state[2]))
    if abs(bearing)>np.deg2rad(30):
        return zero,"flat_heading_outside_demo",report
    candidates=[]
    for angle in [0.,-.10,.10,-.20,.20]:
        h=state[2]+angle
        d=min(distance,c.stride_limit)
        target=state[:2]+d*np.array([np.cos(h),np.sin(h)])
        if terrain.path(state[:2],target) is not None and norm(goal-target)<distance:
            candidates.append((float(norm(goal-target)),target))
    report["flat_candidates"]=len(candidates)
    terrain.deadline = time.monotonic() + .20
    for _,target in sorted(candidates,key=lambda x:x[0])[:1]:
        report["flat_solver_calls"]+=1
        try:
            u=solve_nmpc(state,target,zero,terrain,c)
        except TimeoutError:
            return zero,'flat_solver_timeout',report
        if u is not None and np.isfinite(u).all():
            return u[0],"flat_proposal",report
    return zero,"flat_no_feasible_solution",report
