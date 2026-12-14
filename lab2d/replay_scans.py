"""Stationary scan replay and live diagnostics. Never publishes a velocity command."""
import argparse
import csv
import json
import time
import zipfile
from collections import Counter
from types import SimpleNamespace as NS
import numpy as np
from planner import Planner, norm, unit, LIMIT
from robot import cloud

OFFSET = np.array([-.012,0.])
TF = NS(rotation=NS(x=0.,y=0.,z=0.,w=1.),translation=NS(x=OFFSET[0],y=OFFSET[1]))
POSE = np.zeros(3)
GOAL = np.array([1.,0.])


def gaps(hits, origin):
    pts = hits-origin
    a = np.sort(np.arctan2(pts[:,1],pts[:,0]))
    widths = np.diff(np.r_[a,a[0]+2*np.pi])
    mask = widths>np.deg2rad(4)
    return a[mask]+widths[mask]/2, widths[mask]


def directional(hits, command):
    """Veto unknown sectors on the leading half of a translating disk.
    Include sensor parallax. An unknown rear sector cannot gain new disk
    area under straight translation away from it. No rotational claims.
    """
    if abs(command[2])>1e-8 or norm(command[:2])<1e-8:
        return 'hold'
    mid,width = gaps(hits,OFFSET)
    if not len(mid):
        return 'observed'
    bearing = np.arctan2(command[1],command[0])
    angle = np.abs(np.arctan2(np.sin(mid-bearing),np.cos(mid-bearing)))
    pad = np.arcsin(norm(OFFSET)/LIMIT)
    if (angle<=np.pi/2+width/2+pad).any():
        return 'hold_unknown'
    return 'rear_only'


def evaluate(scan, baseline, preview):
    hits = cloud(scan,TF)
    if len(hits)<120 or not np.isfinite(hits).all():
        raise ValueError('invalid returns')
    ranges = norm(hits,axis=1)
    bcmd,old = baseline.step(POSE,GOAL,hits)
    mid,width = gaps(hits,OFFSET)
    cmd,reason = preview._propose(POSE,GOAL,hits,0.)
    gate = directional(hits,cmd) if reason=='tracking' else 'hold'
    target = preview.target if preview.target is not None else [None,None]
    return dict(original=old, nearest_m=float(min(ranges)), under_1m=int((ranges<1).sum()),
                max_gap_deg=float(np.degrees(width.max(initial=0.))),
                front_gap=bool(np.any(abs(np.arctan2(np.sin(mid),np.cos(mid)))<=width/2)),
                proposal=reason,vx=float(cmd[0]),vy=float(cmd[1]),
                gx=target[0],gy=target[1],directional=gate)


def replay(path,output):
    with zipfile.ZipFile(path) as z, open(output,'w',newline='') as f:
        writer = None
        for name in ('clear_path','front_obstacle','side_obstacle'):
            rows = json.loads(z.read(name+'.json'))
            for mode in ['cold','stream']:
                baseline, preview = Planner(), Planner()
                results = []
                for i,raw in enumerate(rows):
                    if mode=='cold':
                        baseline, preview = Planner(), Planner()
                    scan = NS(**raw)
                    scan.ranges = np.asarray(scan.ranges,dtype=float)
                    r = evaluate(scan,baseline,preview)
                    row = dict(scene=name,mode=mode,index=i,**r)
                    if writer is None:
                        writer = csv.DictWriter(f,fieldnames=list(row))
                        writer.writeheader()
                    writer.writerow(row)
                    results.append(r)
                print(name,mode,Counter((r['original'],r['proposal'],r['directional']) for r in results),
                      'straight',sum(abs(r['vy'])<1e-6 and r['vx']>0 for r in results),
                      'left/right',sum(r['vy']>1e-6 for r in results),sum(r['vy']< -1e-6 for r in results),
                      'front gap',sum(r['front_gap'] for r in results))


def live():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('lab_scan_preview',enable_rosout=False)
    count = Counter()
    def receive(msg):
        if msg.header.frame_id!='lidar_frame':
            raise ValueError('Unexpected frame')
        try:
            r = evaluate(msg,Planner(),Planner())
        except ValueError as exc:
            count[str(exc)] += 1
            return
        count[r['directional']] += 1
        if sum(count.values())%5==1:
            print('PREVIEW ONLY',json.dumps(r))
    node.create_subscription(LaserScan,'/scan_raw',receive,qos_profile_sensor_data)
    end = time.monotonic()+15
    try:
        while sum(count.values())<30 and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.25)
        print('Stationary preview',dict(count),'frames',sum(count.values()))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('archive',nargs='?')
    parser.add_argument('--output',default='replay.csv')
    args = parser.parse_args()
    if args.archive:
        replay(args.archive,args.output)
    else:
        live()
