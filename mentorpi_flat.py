"""Restricted flat-floor shadow planning. No motor output.

Floor continuity is an explicit operator assumption, not a depth measurement.
Only use on a surveyed, enclosed level floor without holes or drop-offs.
"""
import time
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import minimize
from dataclasses import replace
from mentorpi_profile import FLAT_FORWARD_MPS, FLAT_YAW_RAD_S, FLAT_MODEL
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
        self.radius = c.body_radius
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
    """Shadow-only variable-speed local detour search with swept clearance.
    Endpoint clearance is not proof of observed free space. No live authorization.
    """
    terrain=FlatClearance(obstacles,bounds,c)
    margin=float(terrain.margins(state[:2])[0]/ARENA_SCALE)
    report=dict(flat_pose_margin_m=margin,flat_candidates=0,flat_solver_calls=0,
                flat_speed_model=FLAT_MODEL, planned_yaw_rad_s=0.)
    zero=np.zeros(2)
    guard,nearest=forward_guard(state,obstacles,terrain)
    report.update(forward_guard_margin_m=guard,nearest_forward_obstacle_m=nearest,
                  nearest_obstacle_m=float(terrain.tree.query(state[:2])[0]/ARENA_SCALE) if terrain.tree is not None else None)
    if margin<.015:
        return zero,"flat_pose_blocked",report
    distance=float(norm(goal-state[:2])/ARENA_SCALE)
    if distance<=c.tolerance/ARENA_SCALE:
        return zero,"flat_goal",report
    heading=float(np.arctan2(*(goal-state[:2])[::-1]))
    # Select a locally clear bearing. Rotation is evaluated using the circular
    # footprint; translation is only proposed after facing the selected bearing.
    options=[]
    for offset in np.deg2rad([0,20,-20,40,-40,60,-60,90,-90,120,-120,180]):
        a=heading+offset
        direction=np.array([np.cos(a),np.sin(a)])
        length=min(.40,max(.20,distance))
        pts=state[:2]+np.linspace(0,length*ARENA_SCALE,81)[:,None]*direction
        m=float(terrain.margins(pts).min()/ARENA_SCALE)-length/160
        if m>=.015:
            turn=float(wrap(a-state[2]))
            options.append((abs(offset)+.2*abs(turn),a,m))
    report["flat_candidates"]=len(options)
    if not options:
        return zero,"flat_no_local_detour",report
    _,a,_=min(options,key=lambda x:x[0])
    error=float(wrap(a-state[2]))
    if abs(error)>np.deg2rad(10):
        report.update(planned_yaw_rad_s=float(np.clip(error,-FLAT_YAW_RAD_S,FLAT_YAW_RAD_S)),
                      forward_guard_margin_m=margin,local_bearing_rad=float(a))
        return zero,"flat_proposal",report
    # Initial lab profile. Retain the full forward clearance preview.
    v = FLAT_FORWARD_MPS
    w = float(np.clip(error/.6, -FLAT_YAW_RAD_S, FLAT_YAW_RAD_S))
    length = v*.55 + .20
    ts = np.linspace(0, length/v, max(81, int(np.ceil(length/.005))+1))
    mid = state[2] + w*ts/2
    ds = v*ARENA_SCALE*ts*np.sinc(w*ts/(2*np.pi))
    pts = state[:2] + ds[:,None]*np.column_stack((np.cos(mid), np.sin(mid)))
    m = float(terrain.margins(pts).min()/ARENA_SCALE)-.0025
    if m >= .015 and v*.6 <= distance+.01:
        report.update(planned_yaw_rad_s=w, forward_guard_margin_m=m, local_bearing_rad=float(a))
        return np.array([v*ARENA_SCALE, 0.]), "flat_proposal", report
    return zero,"flat_forward_blocked",report

