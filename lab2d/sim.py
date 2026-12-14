"""Ray-cast lab. Geometry is private to the scanner and independent auditor."""
import csv
import time
import sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from planner import Planner, rotation, unit, DT, RADIUS, norm

DEV = ['straight','box','stagger','passage','detour','sealed']
TEST = ['diagonal','slalom','door','offset','partition']
BEAMS = unit(np.arange(504)*2*np.pi/504)


def layout(name, seed):
    rand = np.random.default_rng(seed).uniform
    y = rand(-.07,.07)
    x = rand(.86,1.1)
    goal = np.array([2.6,0.])
    walls = [[-.7,-1.4,3.5,-1.3],[-.7,1.3,3.5,1.4],
             [-.7,-1.3,-.6,1.3],[3.4,-1.3,3.5,1.3]]
    boxes = dict(straight=[],box=[[x,y-.22,x+.35,y+.22]],
        stagger=[[x-.35,-.75,x-.1,.09+y],[x+.75,y-.1,x+1.,.77]],
        passage=[[.6,-1.3,2.,y-.29],[.6,y+.29,2.,1.3]],
        detour=[[x,-1.3,x+.25,.42+y]],
        sealed=[[x,-1.3,x+.2,1.3]],
        diagonal=[[.68,y-.18,1.,y+.33],[1.65,.19,2.,.62]],
        slalom=[[.5,-1.3,.67,.08+y],[1.42,-.08+y,1.6,1.3],[2.34,-1.3,2.51,.1+y]],
        door=[[x,-1.3,x+.15,.1+y],[x,.72+y,x+.15,1.3]],
        offset=[[x,-.46+y,x+.65,.22+y],[1.8,-1.3,2.,-.48]],
        partition=[[x,-1.3,x+.1,y],[x,.37+y,x+.1,1.3]])
    if name=='diagonal':
        goal[1]=-.55
    if name=='slalom':
        goal[0]=3.
    return np.array(walls+boxes[name]), goal


def scan(pose, boxes, rng):
    dirs = BEAMS @ rotation(pose[2]).T
    inv = 1/np.where(abs(dirs)<1e-12,1e-12,dirs)
    a = (boxes[:,None,:2]-pose[:2])*inv
    b = (boxes[:,None,2:]-pose[:2])*inv
    near = np.minimum(a,b).max(axis=2)
    far = np.maximum(a,b).min(axis=2)
    d = np.where((far>=near)&(near>0),near,np.inf).min(axis=0)
    return BEAMS*(d+rng.normal(0,.003,len(d)))[:,None]


def run(case):
    name, seed = case
    boxes, goal = layout(name,seed)
    rng = np.random.default_rng(seed+50000)
    p = Planner()
    pose = np.zeros(3)
    actual = np.zeros(3)
    rows = []
    minimum = np.inf
    path = 0.
    pauses = 0
    status = 'timeout'
    for k in range(700):
        hits = scan(pose,boxes,rng)
        start = time.perf_counter()
        cmd, state = p.step(pose,goal,hits)
        ms = 1000*(time.perf_counter()-start)
        # First-order drive response and small seeded slip, perfect odometry.
        actual += .72*(cmd-actual)
        delta = DT*(rotation(pose[2])@actual[:2]+rng.normal(0,.0006,2))
        if state!='tracking':
            delta = DT*actual[:2] @ rotation(pose[2]).T
        mid = pose[:2]+delta/2
        gap = np.maximum(np.maximum(boxes[:,:2]-mid,mid-boxes[:,2:]),0)
        # Distance is 1-Lipschitz, hence bound over the full continuous segment.
        clearance = norm(gap,axis=1).min()-RADIUS-norm(delta)/2
        minimum = min(minimum,clearance)
        rows.append([k,*pose,*cmd,*(p.target if p.target is not None else [0,0]),
                     clearance,p.gp.kl,p.gp.updates,p.solves,state,ms])
        pauses += int(state=='tracking' and norm(cmd[:2])<1e-6)
        pose[:2] += delta
        pose[2] += DT*actual[2]
        path += norm(delta)
        if minimum < .05:
            status = 'clearance_failure'
            break
        if state!='tracking' and norm(actual)<.001:
            status = state
            break
    with open(f'results/{name}-{seed}.csv','w') as f:
        w = csv.writer(f)
        w.writerow('tick x y yaw vx vy omega gx gy clearance_lower kl updates solves state ms'.split())
        w.writerows(rows)
    return [name,seed,status,round(minimum,5),round(norm(pose[:2]-goal),5),
            round(path,4),len(rows),pauses,p.gp.updates,p.solves,p.reused,
            round(np.percentile([r[-1] for r in rows],95),3)]


if __name__=='__main__':
    Path('results').mkdir(exist_ok=True)
    cases = [(n,s) for n in reversed(DEV) for s in [7,17,37,53,79]]
    if 'test' in sys.argv:
        cases += [(n,s) for n in TEST for s in [103,211,313,419,521]]
    with ProcessPoolExecutor(3) as pool, open('results/summary.csv','w') as f:
        w = csv.writer(f)
        w.writerow('layout seed status min_m error_m path_m ticks pauses updates solves reused p95_ms'.split())
        for row in pool.map(run,cases):
            print(*row,flush=True)
            w.writerow(row)
