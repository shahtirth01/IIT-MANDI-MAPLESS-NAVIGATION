"""Paired simulation study of observed launch support and stationary KL calibration."""
import argparse
import json
import math
import time
from pathlib import Path
from dataclasses import replace

import numpy as np
from threadpoolctl import threadpool_limits
from iit_mandi_navigation import (ARENA_SCALE, MOVING, MiniArena, Navigator, SparseTerrainGP,
                                  SyntheticLidar, norm, step, to_world)
from image_terrain import ImageTerrain
from mentorpi_terrain_replay import SensorPair, config, plot, write_csv


class StaticDepthMemory:
    """Voxel representatives of observed measured XYZ in the local static scene."""
    def __init__(self, c, anchor):
        self.c = c
        self.anchor = anchor
        self.samples = np.empty((0,7))

    def integrate(self, raw, predicted, trusted, state):
        # Preserve the raw disagreement veto before limiting the GP shift to
        # three simulated sensor-noise standard deviations for metric fusion.
        error = norm(predicted-raw)
        trusted = trusted & (error <= .9)
        if self.anchor:
            gain = np.minimum(1., 3*self.c.range_jitter/np.maximum(error,1e-12))
            predicted = raw + gain[:,None]*(predicted-raw)
        points = np.column_stack((raw,predicted,trusted))
        joined = np.vstack((points,self.samples))
        joined = joined[(abs(joined[:,:2]-state[:2])<=self.c.range_max).all(axis=1)]
        _,keep = np.unique(np.floor(joined[:,:3]/(self.c.grid_step/3)).astype(np.int64),
                           axis=0,return_index=True)
        self.samples = joined[keep]
        radius = self.c.grid_extent + 2*self.c.grid_step
        local = self.samples[(abs(self.samples[:,:2]-state[:2])<=radius).all(axis=1)]
        return local[:,:3], local[:,3:6], local[:,6].astype(bool)


def observe_launch_patch(terrain, seed, state, c, memory):
    # One registered, downward-facing depth view taken BEFORE placing the robot.
    # Only the observation simulator sees the height field. No cells are assumed free.
    survey_config = replace(c, sensor_height=.80*ARENA_SCALE)
    camera = SyntheticLidar(terrain,seed,survey_config)
    h,v = np.meshgrid(np.linspace(-np.tan(np.deg2rad(30)),np.tan(np.deg2rad(30)),96),
                      np.linspace(-np.tan(np.deg2rad(22.5)),np.tan(np.deg2rad(22.5)),72))
    camera.az = np.arctan2(h,v).ravel()
    camera.el = np.arctan2(-1.,np.hypot(h,v)).ravel()
    cloud, pose = camera.scan(state)
    world = to_world(cloud,pose)
    if len(world) >= 10:
        gp = SparseTerrainGP(survey_config)
        gp.fit(world,pose,1)
        _,pred,valid = gp.observe(world)
        memory.integrate(world,pred,valid,state)
    return len(world)


def calibrate(terrain, seed, state, c):
    # Use a separate noise stream. Freeze the fitted GP throughout calibration
    # and exclude every driving scan from the estimate.
    s = SensorPair(terrain, seed, c).depth
    gp = SparseTerrainGP(c)
    cloud,pose = s.scan(state)
    if len(cloud)<10:
        return c.kl_threshold,[]
    gp.fit(to_world(cloud,pose),pose,1)
    scores = []
    for _ in range(16):
        cloud,pose = s.scan(state)
        if len(cloud)>=10:
            scores.append(gp.observe(to_world(cloud,pose))[0])
    if len(scores)<12 or not np.isfinite(scores).all():
        return c.kl_threshold,scores
    median = np.median(scores)
    mad = np.median(np.abs(scores-median))
    return float(np.clip(median+3*1.4826*mad,1e-6,c.kl_threshold)),scores


class AdaptiveKL:
    """Use a fresh fit's residual as the background for the next comparison."""
    def __init__(self, initial, scores, cap):
        self.threshold = initial
        self.cap = cap
        self.spread = None
        if len(scores) >= 12 and np.isfinite(scores).all():
            median = np.median(scores)
            self.spread = max(1e-6, 3*1.4826*np.median(abs(np.asarray(scores)-median)))

    def after_fit(self, score):
        if self.spread is not None and np.isfinite(score):
            self.threshold = min(self.cap, max(0., score) + self.spread)


def run(suite, number, seed, variant, out, ticks=500):
    label = variant
    variant = label.removeprefix("reachable_")
    c = config()
    terrain = MiniArena(number,seed) if suite=="arena" else ImageTerrain(number,c)
    start,goal = terrain.endpoints(seed) if suite=="arena" else (terrain.start,terrain.goal)
    state = np.r_[start*ARENA_SCALE,math.atan2(*(goal-start)[::-1])]
    sensors = SensorPair(terrain,seed,c)
    threshold,scores = calibrate(terrain,seed+10000,state,c) if variant in ("calibrated","online") else (375.,[])
    policy = AdaptiveKL(threshold,scores,c.kl_threshold) if variant=="online" else None
    c = replace(c,kl_threshold=threshold,segment_at_target_radius=variant in ("fixed","calibrated","online"))
    memory = StaticDepthMemory(c, anchor=variant!="survey") if variant in ("survey","anchored","fixed","calibrated","online") else None
    survey_count = observe_launch_patch(terrain,seed+20000,state,c,memory) if memory is not None else 0
    c = replace(c,reachable_segments=label.startswith("reachable_"))
    nav = Navigator(goal*ARENA_SCALE,"adaptive",c)
    rows = []
    status = "tick_limit"
    for tick in range(ticks):
        depth,pose,laser = sensors.observe(state)
        before = state.copy()
        trigger = threshold if policy is None else policy.threshold
        t = time.perf_counter()
        # Ray casting has completed for all 503 rays in this synchronous fixture.
        # Zero intersections is a valid simulated packet, not a free-space observation.
        if len(depth)<10 or (variant=="baseline" and len(laser)==0):
            u,rec = np.zeros(2),dict(event="insufficient_sensor_data")
        else:
            u,rec = nav.act(depth,pose,state,obstacle_xy=laser,terrain_memory=memory, kl_policy=policy)
        ms = (time.perf_counter()-t)*1000
        if rec["event"] in MOVING:
            state = step(state,u,c)
        else:
            status = rec["event"]
        rows.append(dict(tick=tick+1,x_m=before[0]/ARENA_SCALE,y_m=before[1]/ARENA_SCALE,
                         end_x_m=state[0]/ARENA_SCALE,end_y_m=state[1]/ARENA_SCALE,yaw_rad=before[2],
                         end_yaw_rad=state[2],v_mps=u[0]/ARENA_SCALE,steer_rad=u[1],event=rec["event"],
                         sub_x_m=rec["sub_x"]/ARENA_SCALE if rec.get("sub_x") is not None else None,
                         sub_y_m=rec["sub_y"]/ARENA_SCALE if rec.get("sub_y") is not None else None,
                         kl=rec.get("kl"),threshold=trigger,update=rec.get("gp_update",0),
                         solves=rec.get("solve",0),depth_points=len(depth),laser_hits=len(laser),decision_ms=ms))
        if status!="tick_limit":
            break
    xy = np.vstack((start,[[r["end_x_m"],r["end_y_m"]] for r in rows]))
    gaps = norm(np.diff(xy,axis=0))
    clearance = float(terrain.clearance(xy).min()-c.body_radius/ARENA_SCALE-gaps.max()/2)
    error = float(norm(xy[-1]-goal))
    d=out/label/f"{suite}-{number:02d}-s{seed}"
    d.mkdir(parents=True,exist_ok=False)
    result=dict(suite=suite,map=number,seed=seed,variant=label,status=status,ticks=len(rows),
                path_m=float(gaps.sum()),goal_distance_m=error,min_clearance_m=clearance,
                passed=bool(error<=c.tolerance/ARENA_SCALE and clearance>=c.clearance/ARENA_SCALE),
                threshold=threshold,updates=nav.counts["gp_updates"],solves=nav.counts["solver_calls"],
                over_100ms=sum(r["decision_ms"]>100 for r in rows),survey_points=survey_count)
    write_csv(d/"trajectory.csv",rows)
    plot(d/"trajectory.png",terrain,start,goal,xy,result)
    (d/"summary.json").write_text(json.dumps(dict(result,start=start.tolist(),goal=goal.tolist(),
                                                  stationary_kl=scores),indent=2))
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("suite",choices=["arena","atlas"])
    p.add_argument("number",type=int)
    p.add_argument("seed",type=int)
    p.add_argument("variant",choices=["baseline","packet","survey","anchored","fixed","calibrated","online","reachable_fixed","reachable_online"])
    p.add_argument("output",type=Path)
    a=p.parse_args()
    with threadpool_limits(limits=1):
        print(run(a.suite,a.number,a.seed,a.variant,a.output),flush=True)
