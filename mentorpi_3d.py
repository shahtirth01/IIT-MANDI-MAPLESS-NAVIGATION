"""Stage 1. Fixed paper schedule, 360 degree simulated LiDAR, SI audit."""
import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from threadpoolctl import threadpool_limits
from iit_mandi_navigation import ARENA_SCALE as S, Config, MiniArena, simulate, wrap
from image_terrain import ImageTerrain
from mentorpi_profile import LENGTH_M, WIDTH_M, planning_radius


def profile(fixed=False, goal_candidate=False, retrace=False, mecanum=False):
    return replace(Config(), schedule="paper", recovery=False, heading_aware=True,
                   scan_sectors=4, kl_threshold=375., width=WIDTH_M*S, length=LENGTH_M*S,
                   minimum_body_radius=planning_radius()*S, sensor_height=.163*S,
                   local_gp=fixed, sphere_kernel=fixed, continue_on_arrival=fixed, ranked_subgoals=fixed, segment_range=fixed,
                   goal_candidate=goal_candidate, retrace=retrace, mecanum=mecanum)


def attitude(scene, xy, yaw):
    # Independent post-run tangent measurement in the instantaneous body frame.
    x,y = xy
    h = .1/S
    dx = (scene.height(x+h,y)-scene.height(x-h,y))/(2*h)
    dy = (scene.height(x,y+h)-scene.height(x,y-h))/(2*h)
    pitch = -np.arctan(dx*np.cos(yaw)+dy*np.sin(yaw))
    roll = np.arctan((dy*np.cos(yaw)-dx*np.sin(yaw))*np.cos(pitch))
    return float(roll),float(pitch)


def audit(scene, rows, final, c):
    invalid = 0
    peaks = np.zeros(3)
    for i,r in enumerate(rows):
        x,y,yaw = r['x'],r['y'],r['yaw']
        nxt = rows[i+1] if i+1<len(rows) else None
        end = [nxt['x'],nxt['y']] if nxt else final
        # Last row can also be a move at the tick limit.
        expected = r['omega'] if c.mecanum else r['speed']*S*np.tan(r['steer'])/c.wheelbase
        end_yaw = nxt['yaw'] if nxt else r['actual_yaw_end']
        rate = float(wrap(end_yaw-yaw)/c.dt)
        angles = np.array([attitude(scene,xy,a) for xy,a in zip(
            np.linspace([x,y],end,5),np.linspace(yaw,end_yaw,5))])
        roll,pitch = np.max(abs(angles),axis=0)
        peaks = np.maximum(peaks,[roll,pitch,abs(rate)])
        ok = (roll<=c.roll_max and pitch<=c.pitch_max and
              abs(rate-expected)<1e-6 and abs(r['steer'])<=c.steer_max+1e-5 and
              abs(rate*r['speed']*S)<=c.lateral_accel+1e-5 and
              c.v_min-1e-5<=r['speed']*S<=c.v_max+1e-5)
        if c.mecanum:
            ok = (ok and abs(r['vy']*S)<=c.vy_max+1e-5 and abs(rate)<=c.yaw_rate_max+1e-5)
        invalid += int(not ok)
        r.update(end_x_m=end[0],end_y_m=end[1],end_yaw_rad=end_yaw,
                 roll_rad=angles[0,0],pitch_rad=angles[0,1],yaw_rate_rad_s=rate,
                 peak_abs_roll_rad=roll,peak_abs_pitch_rad=pitch,valid=bool(ok))
    return dict(max_roll_deg=np.degrees(peaks[0]),max_pitch_deg=np.degrees(peaks[1]),
                max_yaw_rate_rad_s=peaks[2],invalid_ticks=invalid)


def write_csv(path, rows):
    with path.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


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


class FlatControl(MiniArena):
    def height(self, x, y):
        return np.where((x>=0)&(x<=2)&(y>=0)&(y<=2), 0., -np.inf)


def case(job):
    out,suite,number,seed,c = job
    if suite=="flat":
        scene = FlatControl(11,seed)
        scene.name = "Flat control"
        start = np.array([.35,1.])
        goal = start + [number/100.,0.]
    else:
        scene = MiniArena(number,seed) if suite=="arena" else ImageTerrain(number,c)
        start,goal = scene.endpoints(seed) if suite=="arena" else (scene.start,scene.goal)
    initial = np.r_[start*S,np.arctan2(*(goal-start)[::-1])]
    d = out/f"{suite}-{number:02d}-s{seed}"
    d.mkdir()
    with threadpool_limits(limits=1):
        result,rows = simulate(scene,"adaptive",seed,500,goal*S,c,initial)
    result.update(audit(scene,rows,result["final_xy"],c))
    late = sum(r["compute_ms"]>100 for r in rows)
    result.update(scene=d.name,suite=suite,map=number,seed=seed,start=start.tolist(),goal=goal.tolist(),
                  over_100ms=late,fraction_over_100ms=late/len(rows),
                  metric="analytic" if suite!="atlas" else "slope proxy",
                  passed=bool(result['goal_error_m']<=c.tolerance/S and
                              result['footprint_clearance_lower_bound_m']>=c.clearance/S and
                              result['invalid_ticks']==0))
    xy = np.array([[r['x'],r['y']] for r in rows]+[result['final_xy']])
    write_csv(d/"trajectory.csv",rows)
    plot(d/"trajectory.png",scene,start,goal,xy,result)
    (d/"summary.json").write_text(json.dumps(result,indent=2))
    print(d.name,result['status'],result['ticks'],round(result['path_m'],4),flush=True)
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("--seed",type=int,required=True)
    p.add_argument("--workers",type=int,default=4)
    p.add_argument("--fixed",action="store_true",help="local GP region, ray-distance kernel, subgoal intervals")
    p.add_argument("--kl",type=float,help="override the KL threshold")
    for name in ("goal-candidate","retrace","mecanum"):
        p.add_argument("--"+name,action="store_true")
    a=p.parse_args()
    c=profile(a.fixed,a.goal_candidate,a.retrace,a.mecanum)
    if a.kl is not None:
        c=replace(c,kl_threshold=a.kl)
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/"profile.json").write_text(json.dumps(asdict(c),indent=2))
    jobs=[(a.output,suite,i,a.seed,c) for suite,nums in
          [('arena',range(1,21)),('atlas',range(11,21))] for i in nums]
    jobs += [(a.output,"flat",cm,a.seed,c) for cm in (12,130)]
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        write_csv(a.output/"results.csv",list(pool.map(case,jobs)))
