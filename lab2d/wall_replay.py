"""Fixed-pose tests of the lab planner. No ROS transport or motor commands."""
import csv
import json
import argparse
from types import SimpleNamespace as NS
import numpy as np
from replay_scans import Planner, TF, POSE, OFFSET, cloud, directional, gaps
from planner import RADIUS, LIMIT, norm

def main():
    goal = np.array([.30,0.])
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording')
    parser.add_argument('--output', default='wall_results.csv')
    args = parser.parse_args()
    with open(args.recording) as src:
        scans = json.load(src)
    with open(args.output,'w',newline='') as f:
        rows = []
        for mode in ['cold','stream']:
            old, preview = Planner(), Planner()
            for i,raw in enumerate(scans):
                if mode == 'cold':
                    old,preview = Planner(),Planner()
                scan = NS(**raw)
                scan.ranges = np.asarray(scan.ranges,float)
                # The field adapter rejects poor scans before proposing a command.
                # Resume only the offline analysis, resetting both planner states.
                try:
                    h = cloud(scan,TF)
                except ValueError as e:
                    if str(e) != 'scan quality':
                        raise
                    rows.append(dict(mode=mode,scan=i+1,original='scan quality',original_speed=0,
                                     preview='rejected',screen='hold',total=len(scan.ranges),
                                     valid=int(np.sum((scan.ranges>=scan.range_min)&(scan.ranges<=scan.range_max)))))
                    old,preview = Planner(),Planner()
                    continue
                cmd,state = old.step(POSE,goal,h)
                u,reason = preview._propose(POSE,goal,h,0.)
                mid,w = gaps(h,OFFSET)
                x,y = h.T
                corridor = x[(x>0)&(abs(y)<LIMIT)]
                distance = np.hypot(x-np.clip(x,0,goal[0]),y)
                row = dict(mode=mode,scan=i+1,original=state,original_speed=norm(cmd[:2]),
                           preview=reason,screen=directional(h,u),vx=u[0],vy=u[1],omega=u[2],
                           goal_x=preview.target[0] if preview.target is not None else None,
                           closest_return_m=norm(h,axis=1).min(),front_x_m=min(corridor,default=None),
                           max_gap_deg=np.degrees(w.max(initial=0.)),
                           gap_from_disk_m=distance.min()-RADIUS,valid=len(h),total=len(scan.ranges))
                rows.append(row)
        writer = csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
