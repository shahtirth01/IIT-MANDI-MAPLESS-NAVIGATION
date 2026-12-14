"""Separate sensor stress test of frozen controller, with inverted offset laser."""
import csv
from types import SimpleNamespace as N
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from robot import cloud
from sim import layout, rotation, norm, scan, DT, Planner


def stress(case):
    name, seed = case
    boxes,goal = layout(name,seed)
    rng = np.random.default_rng(seed+80000)
    p = Planner()
    pose = np.zeros(3)
    velocity = np.zeros(3)
    transform = N(rotation=N(x=1.,y=0.,z=0.,w=0.),translation=N(x=-.012,y=0.))
    msg = N(range_min=.05,range_max=12.,angle_min=0.,angle_increment=-2*np.pi/504)
    minimum = np.inf
    reason = 'timeout'
    for k in range(700):
        sensor = pose.copy()
        sensor[:2] += rotation(pose[2]) @ [-.012,0.]
        r = norm(scan(sensor,boxes,rng),axis=1)+rng.normal(0,.006,504)
        r[rng.random(504)<.025] = np.inf
        msg.ranges = r
        hits = cloud(msg,transform)
        estimate = pose + rng.normal(0,[.003,.003,.005])
        cmd,state = p.step(estimate,goal,hits)
        velocity += .5*(cmd-velocity)
        delta = DT*rotation(pose[2]) @ velocity[:2]
        mid = pose[:2]+delta/2
        d = norm(np.clip(mid,boxes[:,:2],boxes[:,2:])-mid,axis=1).min()
        minimum = min(minimum,d-.16-norm(delta)/2)
        pose[:2] += delta
        pose[2] += DT*velocity[2]
        if minimum<.05:
            reason='clearance_failure'
            break
        if state!='tracking':
            # Account for the remaining exponential coast with zero input.
            coast = DT*norm(velocity[:2])
            minimum = min(minimum,d-.16-norm(delta)/2-coast)
            pose[:2] += delta
            reason = state if minimum>=.05 else 'clearance_failure'
            break
    return [name,seed,reason,minimum,norm(goal-pose[:2]),k+1]


def suite(filename,seeds):
    with ProcessPoolExecutor(3) as pool, open('results/'+filename,'w') as f:
        w = csv.writer(f)
        w.writerow('layout seed reason gap_lower_m final_error_approx_m ticks'.split())
        for row in pool.map(stress,[(n,s) for n in ['box','passage','slalom','door']
                                    for s in seeds]):
            w.writerow(row)
            print(*row,flush=True)


if __name__=='__main__':
    suite('stress.csv',[807,908,1009])
    suite('stress_fresh.csv',[1701,1811,1921])
