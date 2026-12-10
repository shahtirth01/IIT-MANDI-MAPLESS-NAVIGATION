"""Experimental delayed-drive and object scenarios. Run with --help."""
import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from threadpoolctl import threadpool_limits
from iit_mandi_navigation import ARENA_KL, ARENA_SCALE, Config, MiniArena, SyntheticLidar, Navigator, MOVING, norm, step
from stress_model import SceneObjects, DelayedDrive, verified_speed


def run(a):
    c = replace(Config(), recovery=True, kl_threshold=ARENA_KL, range_jitter=a.jitter_mm*.001*ARENA_SCALE)
    arena = MiniArena(a.map, a.seed)
    start, goal = arena.endpoints(a.seed)
    state = np.r_[start*ARENA_SCALE, np.arctan2(*(goal-start)[::-1])]
    goal *= ARENA_SCALE
    sim = SyntheticLidar(arena,a.seed,c)
    sim.objects = None if a.object == "none" else SceneObjects(a.object,state[:2],goal,sim.height)
    nav = Navigator(goal, "adaptive", c)
    nav.capture_terrain = True
    nav.gp.capture_variance = a.uncertainty_speed
    drive = DelayedDrive(a.delay_ticks,a.traction,c)
    body = .5*np.hypot(c.width,c.length)
    rows = []
    stop = None
    min_clearance = np.inf
    contacted = False
    for tick in range(a.ticks + a.delay_ticks + int(np.ceil(c.v_max/(c.dt*c.acceleration)))+2):
        sim.seconds = tick*c.dt
        drive.observe(state[:2])
        if tick == a.ticks and stop is None:
            stop = "tick_limit"
        speed_cap = None
        if stop is None:
            scan, sensor = sim.scan(state)
            u, record = nav.act(scan,sensor,state)
            if record["event"] not in MOVING:
                stop = record["event"]
            if abs(u[0]) > 1e-8:
                cap = verified_speed(state,u,nav.last_terrain,c,a.delay_ticks,step)
                if a.uncertainty_speed:
                    direction = np.sign(u[0])*np.array([np.cos(state[2]),np.sin(state[2])])
                    rel = nav.last_world[:,:2]-state[:2]
                    ahead = rel @ direction
                    side = abs(rel[:,0]*direction[1]-rel[:,1]*direction[0])
                    region = (ahead >= 0.) & (ahead <= c.route_lookahead) & (side <= body)
                    sigma = np.sqrt(np.percentile(nav.gp.last_variance[region],90)) if np.any(region) else c.signal_std
                    cap *= 1./(1.+sigma/c.trusted_std)
                speed_cap = cap
                requested = u[0]/drive.ratio if a.estimate_slip else u[0]
                u[0] = np.sign(requested)*min(abs(requested),cap,c.v_max if requested>=0 else -c.v_min)
                if u[0] != nav.last[0]:
                    nav.buffer.clear()
        else:
            u = np.zeros(2)
        if a.slip_patch:
            progress = float((state[:2]-start*ARENA_SCALE) @ (goal-start*ARENA_SCALE))/float(norm(goal-start*ARENA_SCALE)**2)
            drive.slip = a.traction if .25 <= progress <= .75 else 1.
        ground = drive.advance(u)
        next_state = step(state,ground,c)
        # This experiment supplies measured ground speed as controller feedback.
        nav.last = ground.copy()
        for f in np.linspace(0.,1.,9):
            xy = state[:2] + f*(next_state[:2]-state[:2])
            clearance = float(arena.clearance(xy[None,:]/ARENA_SCALE)[0])*ARENA_SCALE-body
            if sim.objects and a.object != "grass":
                z = sim.height(*xy)
                for lo,hi in sim.objects.boxes(sim.seconds+f*c.dt):
                    if hi[2] >= z and lo[2] <= z+c.sensor_height:
                        clearance = min(clearance,float(norm(np.maximum(np.maximum(lo[:2]-xy,xy-hi[:2]),0.)))-body)
            min_clearance = min(min_clearance,clearance)
            contacted |= clearance < 0.
        rows.append(dict(tick=tick,x=state[0]/ARENA_SCALE,y=state[1]/ARENA_SCALE,
                         target_mps=u[0]/ARENA_SCALE,actual_mps=ground[0]/ARENA_SCALE,
                         speed_cap_internal=speed_cap,traction_estimate=drive.ratio))
        state = next_state
        if contacted:
            stop = "footprint_overlap"
            break
        if stop is not None and abs(drive.wheel[0])<1e-9 and all(abs(p[0])<1e-9 for p in drive.queue):
            break
    if stop == "goal" and norm(goal-state[:2])>c.tolerance:
        stop = "braked_outside_goal"
    result = dict(options=vars(a),status=stop,ticks=len(rows),final_goal_error_m=float(norm(goal-state[:2])/ARENA_SCALE),
                  sampled_min_clearance_m=float(min_clearance/ARENA_SCALE),final_traction_estimate=drive.ratio,kl=ARENA_KL)
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/"result.json").write_text(json.dumps(result,default=str,indent=2))
    with (a.output/"trace.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    print(stop)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--map",type=int,choices=range(11,21),default=11)
    p.add_argument("--seed",type=int,default=7)
    p.add_argument("--object",choices=("none","rock","grass","overhang","moving"),default="none")
    p.add_argument("--delay-ticks",type=int,default=1)
    p.add_argument("--traction",type=float,default=1.)
    p.add_argument("--slip-patch",action="store_true",help="Apply the chosen traction only in the middle half of the course")
    p.add_argument("--estimate-slip",action="store_true")
    p.add_argument("--uncertainty-speed",action="store_true")
    p.add_argument("--jitter-mm",type=float,default=.4)
    p.add_argument("--ticks",type=int,default=500)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    if not (a.seed>=0 and a.delay_ticks>=0 and 0<a.traction<=1 and np.isfinite(a.jitter_mm) and a.jitter_mm>=0 and a.ticks>=1):
        p.error("invalid seed, latency, traction, jitter or tick limit")
    with threadpool_limits(limits=1):
        run(a)
