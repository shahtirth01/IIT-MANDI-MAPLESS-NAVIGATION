"""Offline stationary analysis only. Never use merged returns to command motion."""
from collections import Counter
import json
import sys
from types import SimpleNamespace as NS
import zipfile
import numpy as np
from corridor import covered
from replay_scans import TF, OFFSET, gaps
from robot import cloud


def tube(hits):
    x,y = hits.T
    return np.hypot(x-x.clip(0,.38),y).min()>=.27


def audit(rows):
    history = []
    counts = Counter()
    for row in rows:
        scan = NS(**row)
        scan.ranges = np.asarray(scan.ranges,float)
        try:
            hits = cloud(scan,TF)
        except ValueError:
            history.clear()
            counts['invalid'] += 1
            continue
        history.append(hits)
        if not tube(hits):
            counts['obstacle'] += 1
        elif covered(*gaps(hits,OFFSET),[.1,0.,0.]):
            counts['observed'] += 1
        else:
            counts['unknown'] += 1
        for n in (2,3,5,30):
            if len(history)>=n:
                merged = np.vstack(history[-n:])
                counts[f'windows_{n}'] += 1
                if tube(merged) and covered(*gaps(merged,OFFSET),[.1,0.,0.]):
                    counts[f'pass_{n}'] += 1
    return counts


if __name__=='__main__':
    with zipfile.ZipFile(sys.argv[1]) as z:
        data = {k:json.loads(z.read(k)) for k in
                ('clear_path.json','front_obstacle.json','side_obstacle.json')}
    with open(sys.argv[2]) as f:
        data['wall_test.json'] = json.load(f)
    for name,rows in data.items():
        print(name,dict(audit(rows)))
