"""Stationary replay. Synthetic zero velocity, ideal timing, no physical travel."""
import sys
import json
import zipfile
from types import SimpleNamespace as NS
import numpy as np
from straight import Trial
from replay_scans import TF
from robot import cloud


def replay(rows,clear_lane=False):
    trial = Trial(clear_lane=clear_lane)
    imu = NS(header=NS(frame_id='imu_link'),angular_velocity=NS(z=0.))
    odom = NS(header=NS(frame_id='odom'),twist=NS(twist=NS(
              linear=NS(x=0.,y=0.),angular=NS(z=0.))))
    commands = []
    for i,row in enumerate(rows):
        scan = NS(**row)
        scan.ranges = np.asarray(scan.ranges,float)
        try:
            u,state = trial.step(np.zeros(3),cloud(scan,TF),odom,imu,TF,.1*i)
        except ValueError as exc:
            state = str(exc)
        if state=='confirming':
            continue
        if state!='tracking':
            return dict(stop=i+1,reason=state,proposals=len(commands))
        commands.append(round(float(u[0]),4))
    return dict(stop=None,proposals=len(commands),first_three=commands[:3])


if __name__=='__main__':
    lane = '--clear-lane' in sys.argv[3:]
    with zipfile.ZipFile(sys.argv[1]) as z:
        for name in ('clear_path.json','front_obstacle.json','side_obstacle.json'):
            print(name,replay(json.loads(z.read(name)),lane))
    with open(sys.argv[2]) as f:
        print('wall',replay(json.load(f),lane))
