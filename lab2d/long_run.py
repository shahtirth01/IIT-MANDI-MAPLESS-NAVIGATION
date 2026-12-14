"""Seeded, mapless rollouts. Only the scanner and evaluator use box geometry."""
import csv
import time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from corridor import CorridorPlanner, OFFSET
from planner import DT, RADIUS, norm, rotation
from sim import scan, BEAMS

OUT = Path('long_results')


def scene(kind, length, seed):
    rand = np.random.default_rng(seed).uniform
    w = rand(1.15,1.6)
    boxes = [[-1,-w-.1,length+1,-w],[-1,w,length+1,w+.1],
             [-1,-w,-.9,w],[length+.8,-w,length+.9,w]]
    if kind=='pocket':
        x = rand(.95,1.02)
        boxes.extend([[x,.36,x+.94,.46],[x,-.46,x+.94,-.36],
                      [x+.84,-.46,x+.94,.46]])
        return np.asarray(boxes),np.array([float(length),0.])
    if kind=='wall':
        boxes.append([1.7,-w,2.,.63])
        return np.asarray(boxes),np.array([float(length),0.])
    ys = {'clear':[], 'pair':[.08,-.08], 'triple':[0.,-.14,.16],
          'weave':[-.30,.32,-.25], 'sealed':[]}[kind]
    for i,y in enumerate(ys):
        x = (i+1)*length/(len(ys)+1)+rand(-.16,.16)
        y += rand(-.075,.075)
        half = rand(.16,.23)
        a,b = y-half,y+half
        if kind=='weave':
            if i%2:
                b = w
                a = -.08+y*.2
            else:
                a = -w
                b = .08+y*.2
        boxes.append([x-.17,a,x+.17,b])
    if kind=='sealed':
        boxes.append([2.,-w,2.2,w])
    return np.asarray(boxes),np.array([float(length),0.])


def run(case, recovery=False):
    kind,length,seed,profile = case
    boxes,goal = scene(kind,length,seed)
    rng = np.random.default_rng(9000+seed)
    if recovery:
        from recovery import Recovery
        planner = Recovery(allow_reverse=True,robust=recovery=='robust')
    else:
        planner = CorridorPlanner()
    pose,actual = np.zeros(3),np.zeros(3)
    minimum,path = np.inf,0.
    rows = []
    state = 'timeout'
    bias = 0.
    for k in range(1700):
        sensor = pose.copy()
        sensor[:2] += rotation(pose[2])@OFFSET
        raw = scan(sensor,boxes,rng)
        valid = norm(raw,axis=1)<=12.
        if profile=='rear' or (profile=='blind' and k>120):
            valid &= BEAMS[:,0]>-np.cos(np.deg2rad(8))
        if profile=='forward' and k>=50:
            valid &= BEAMS[:,0]<np.cos(np.deg2rad(5))
        if profile=='sparse':
            valid &= rng.random(len(raw))>.025
        if profile=='loss' and k==50:
            valid[:60] = False
        hits = raw[valid]+OFFSET
        estimate = pose.copy()
        if profile=='drift':
            estimate[:2] += np.array([.01,.004])*pose[0]
        estimate[1] += bias
        start = time.perf_counter()
        if valid.mean()<.9:
            u,state = planner.stop('scan_quality')
        else:
            u,state = planner.step(estimate,goal,hits,measured=actual)
        ms = 1000*(time.perf_counter()-start)
        actual += .60*(u-actual)
        slip = .78 if profile=='slip' else 1.
        delta = DT*rotation(pose[2])@(actual[:2]*[1.,slip])
        if state=='tracking':
            delta += rng.normal(0,.00009,2)
        else:
            # Sum residual velocity under zero command. Yaw stays zero here.
            delta /= .60
        bias += (1-slip)*actual[1]*DT
        mid = pose[:2]+delta/2
        gap = norm(np.clip(mid,boxes[:,:2],boxes[:,2:])-mid,axis=1).min()-RADIUS-norm(delta)/2
        minimum = min(minimum,gap)
        rows.append([k,*pose,*u,gap,state,ms,getattr(planner,'mode','baseline')])
        pose[:2] += delta
        path += norm(delta)
        pose[2] += DT*actual[2]
        if minimum<.05:
            state = 'clearance_failure'
            break
        if state!='tracking':
            break
    else:
        state='timeout'
    error = norm(pose[:2]-goal)
    if state=='goal' and error>.035:
        state='goal_miss'
    with open(OUT/(('robust-' if recovery=='robust' else 'fsm-' if recovery else '')+'-'.join(map(str,case))+'.csv'),'w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow('tick x y yaw vx vy omega gap state ms mode'.split())
        writer.writerows(rows)
    return [*case,state,round(minimum,5),round(error,5),round(path,4),len(rows),
            sum(r[8]=='tracking' and norm(r[4:6])<1e-8 for r in rows),
            planner.gp.updates,planner.solves,planner.reused,round(np.percentile([r[9] for r in rows],95),2)]


def batch(cases,name,recovery=False):
    from functools import partial
    OUT.mkdir(exist_ok=True)
    with ProcessPoolExecutor(3) as pool, open(OUT/(name+'.csv'),'w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow('layout goal_m seed profile result min_gap_m error_m path_m ticks pauses updates solves reused p95_ms'.split())
        for row in pool.map(partial(run,recovery=recovery),cases):
            print(*row,flush=True)
            writer.writerow(row)
            f.flush()


if __name__=='__main__':
    batch([(k,d,s,'rear') for s in (7,37,79) for k,d in
           [('pair',7),('triple',8.5),('triple',10),('clear',10)]],'development')
    batch([('weave',d,s,'rear') for d in (7,10) for s in (211,419,521)]
          + [('triple',10,s,'sparse') for s in (211,419,521)]
          + [('pair',7,s,'drift') for s in (211,419,521)]
          + [('pair',7,41,p) for p in ('loss','forward')]
          + [('sealed',7,41,'rear')],'challenge')
