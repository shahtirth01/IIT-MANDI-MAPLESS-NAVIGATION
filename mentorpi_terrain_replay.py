"""Archive every simulated MentorPi terrain run, including zero-motion outcomes."""
import argparse
import csv
import json
import math
import time
from dataclasses import asdict, replace
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from threadpoolctl import threadpool_limits

from image_terrain import ImageTerrain
from iit_mandi_navigation import (ARENA_KL, ARENA_SCALE, MOVING, Config, MiniArena,
                                  Navigator, SyntheticLidar, norm, step, to_world)
from mentorpi_profile import LENGTH_M, WIDTH_M, planning_radius


def write_csv(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def config():
    return replace(Config(), schedule="paper", recovery=False, heading_aware=True,
                   kl_threshold=ARENA_KL, sensor_height=.12*ARENA_SCALE, width=WIDTH_M*ARENA_SCALE, length=LENGTH_M*ARENA_SCALE,
                   minimum_body_radius=planning_radius()*ARENA_SCALE)


class SensorPair:
    """Ideal synchronous level-body fixture. The simulator alone can query map height."""
    def __init__(self, terrain, seed, c):
        self.depth = SyntheticLidar(terrain, seed, replace(c, sensor_height=.12*ARENA_SCALE))
        az, el = np.meshgrid(np.deg2rad(np.linspace(-30,30,96)), np.deg2rad(np.linspace(-42.5,2.5,72)))
        self.depth.az, self.depth.el = az.ravel(), el.ravel()
        self.laser = SyntheticLidar(terrain, seed+1, replace(c, sensor_height=.163*ARENA_SCALE,
                                                             range_max=12*ARENA_SCALE))
        self.laser.az = np.linspace(-np.pi,np.pi,503,endpoint=False)
        self.laser.el = np.zeros(503)

    def observe(self, state):
        depth, camera = self.depth.scan(state)
        sensor_state = state.copy()
        sensor_state[:2] -= .012*ARENA_SCALE*np.array([np.cos(state[2]),np.sin(state[2])])
        laser, sensor = self.laser.scan(sensor_state)
        laser = laser[norm(laser) >= .05*ARENA_SCALE]
        return depth, camera, to_world(laser, sensor)[:, :2]


def run(terrain, start, goal, seed, c, ticks):
    nav = Navigator(goal*ARENA_SCALE, "adaptive", c)
    sensors = SensorPair(terrain, seed, c)
    state = np.r_[start*ARENA_SCALE, math.atan2(*(goal-start)[::-1])]
    rows = []
    status = "tick_limit"
    start_probe = None
    for tick in range(ticks):
        depth, sensor, obstacles = sensors.observe(state)
        if tick == 0 and len(depth) >= 10:
            # Diagnostic only. Isolate depth support even when the adapter's
            # laser availability gate will refuse. Never apply this proposal.
            probe = Navigator(goal*ARENA_SCALE, "adaptive", c)
            probe.capture_terrain = True
            _, diagnostic = probe.act(depth, sensor, state, obstacle_xy=obstacles)
            start_probe = (diagnostic["event"], float(probe.last_terrain.margins(
                state[:2],state[2])[0]/ARENA_SCALE))
        before = state.copy()
        t = time.perf_counter()
        if len(depth) < 10 or not len(obstacles):
            control, rec = np.zeros(2), dict(event="insufficient_sensor_data")
        else:
            control, rec = nav.act(depth, sensor, state, obstacle_xy=obstacles)
        ms = 1000*(time.perf_counter()-t)
        if rec["event"] in MOVING:
            state = step(state, control, c)
        else:
            status = rec["event"]
        rows.append(dict(tick=tick+1, x_m=before[0]/ARENA_SCALE, y_m=before[1]/ARENA_SCALE,
                         yaw_rad=before[2], end_x_m=state[0]/ARENA_SCALE, end_y_m=state[1]/ARENA_SCALE,
                         end_yaw_rad=state[2], forward_mps=control[0]/ARENA_SCALE, steer_rad=control[1],
                         event=rec["event"], depth_points=len(depth), laser_hits=len(obstacles),
                         kl=rec.get("kl"), gp_update=rec.get("gp_update",0), solves=rec.get("solve",0),
                         decision_ms=ms))
        if status != "tick_limit":
            break
    xy = np.vstack((start, [[r["end_x_m"],r["end_y_m"]] for r in rows]))
    gaps = norm(np.diff(xy,axis=0))
    clearance = float(terrain.clearance(xy).min() - c.body_radius/ARENA_SCALE - gaps.max()/2)
    error = float(norm(xy[-1]-goal))
    summary = dict(status=status, ticks=len(rows), path_m=float(gaps.sum()), goal_distance_m=error,
                   initial_depth_probe=start_probe[0] if start_probe else None,
                   initial_pose_surplus_m=start_probe[1] if start_probe else None,
                   min_clearance_m=clearance, passed=error<=c.tolerance/ARENA_SCALE and clearance>=c.clearance/ARENA_SCALE,
                   fraction_over_100ms=sum(r["decision_ms"]>100 for r in rows)/len(rows))
    return rows, xy, summary


def plot(path, terrain, start, goal, xy, summary):
    grid = np.linspace(0,2,201)
    x,y = np.meshgrid(grid,grid)
    fig,ax = plt.subplots(figsize=(5,4.6),layout="constrained")
    im = ax.pcolormesh(x,y,terrain.height(x,y),shading="auto",cmap="terrain",rasterized=True)
    fig.colorbar(im,ax=ax,label="Elevation (m)")
    ax.plot(*xy.T,color="black",lw=2,label="Driven trajectory")
    ax.scatter(*start,marker="o",s=90,facecolors="none",edgecolors="black",label="Start")
    ax.scatter(*xy[-1],marker="x",s=45,color="black",label="Final pose")
    ax.scatter(*goal,marker="*",s=120,color="darkred",label="Goal")
    ax.set(xlabel="x (m)",ylabel="y (m)",aspect="equal",xlim=(0,2),ylim=(0,2),
           title=f"{path.parent.name} · {terrain.name}\n{summary['status']} · {summary['path_m']:.3f} m driven")
    ax.legend(loc="best",fontsize=7)
    fig.savefig(path,dpi=110)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--seeds",nargs="+",type=int,default=[7,47291])
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    c = config()
    (args.output/"settings.json").write_text(json.dumps(dict(config=asdict(c),scale=ARENA_SCALE,
        seeds=args.seeds,ticks=500,camera_fixture="level body, 12 cm high, centered, 60 deg azimuth by 45 deg elevation, pitched down 20 deg",
        laser_fixture="503 horizontal rays, x=-0.012 m, height=0.163 m, 0.05 to 12 m",
        timing="decision and availability check only; ray casting excluded"),indent=2))
    results = []
    with threadpool_limits(limits=1):
        for seed in args.seeds:
            for suite, numbers in (("arena",range(1,21)),("atlas",range(11,21))):
                for number in numbers:
                    arena = MiniArena(number,seed) if suite=="arena" else ImageTerrain(number,c)
                    start,goal = arena.endpoints(seed) if suite=="arena" else (arena.start,arena.goal)
                    d = args.output/f"{suite}-{number:02d}-s{seed}"
                    d.mkdir()
                    rows,xy,result = run(arena,start,goal,seed,c,500)
                    write_csv(d/"trajectory.csv",rows)
                    plot(d/"trajectory.png",arena,start,goal,xy,result)
                    results.append(dict(run=d.name,suite=suite,map=number,seed=seed,start_x_m=start[0],
                        start_y_m=start[1],goal_x_m=goal[0],goal_y_m=goal[1],
                        clearance_metric="analytic lower bound" if suite=="arena" else "slope-mask proxy",**result))
                    write_csv(args.output/"results.csv",results)


if __name__ == "__main__":
    main()
