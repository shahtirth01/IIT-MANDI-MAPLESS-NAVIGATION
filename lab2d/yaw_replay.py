"""Sensitivity check. Inject the reported yaw sample, not a synchronized recording."""
import json
import sys
import zipfile
from collections import Counter
from types import SimpleNamespace as NS
import numpy as np
from route_check import preview, cloud, TF, CorridorPlanner, POSE


def run(archive,wall):
    with zipfile.ZipFile(archive) as z:
        scenes = {key:json.loads(z.read(key)) for key in
                  ['front_obstacle.json','clear_path.json','side_obstacle.json']}
    with open(wall) as f:
        scenes['wall_test.json'] = json.load(f)
    for name,rows in scenes.items():
        v = np.array([0.,0.,9.206785118552939e-06])
        counts = Counter()
        for row in rows:
            scan = NS(**row)
            scan.ranges = np.asarray(scan.ranges,float)
            try:
                hits = cloud(scan,TF)
                _,before = CorridorPlanner().step(POSE,np.array([.30,0.]),hits,measured=v)
            except ValueError as e:
                before = str(e)
            _,after = preview(scan,.30,velocity=v)
            counts[before,after] += 1
        print(name,counts)


if __name__=='__main__':
    run(*sys.argv[1:])
