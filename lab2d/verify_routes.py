"""Independent checks of simulation logs, including reconstructed final coast."""
import csv
import sys
from pathlib import Path
import numpy as np
from long_run import scene, OUT


def audit(path):
    records = list(csv.DictReader(open(path)))
    prefix = 'robust-' if path.stem.startswith('robust') else 'fsm-' if path.stem=='recovery' else ''
    for r in records:
        kind,metres,s,p = [r[k] for k in ['layout','goal_m','seed','profile']]
        boxes,goal = scene(kind,float(metres),int(s))
        trace = OUT/(prefix+'-'.join([kind,metres,s,p])+'.csv')
        rows = list(csv.DictReader(open(trace)))
        assert len(rows)==int(r['ticks'])
        pos = np.array([[float(t['x']),float(t['y'])] for t in rows])
        cmd = np.array([[float(t[x]) for x in ('vx','vy','omega')] for t in rows])
        assert np.isfinite(cmd).all() and np.isfinite(pos).all()
        assert np.max(np.linalg.norm(cmd[:,:2],axis=1))<=.100001
        assert not cmd[:,2].any() and not cmd[-1].any()
        if prefix:
            assert abs(cmd[:,1]).max()<=.055001
            for t,c in zip(rows,cmd):
                if c[0]<-1e-8:
                    assert p!='blind' and t['mode']=='BACKTRACK'
                if t['mode']=='BACKTRACK':
                    assert p not in ('blind','rear')
        # All runs have fixed yaw. Integrate the decaying tail after the stop.
        v = np.zeros(2)
        for u in cmd:
            v += .60*(u[:2]-v)
        v[1] *= .78 if p=='slip' else 1.
        last = pos[-1]+.1*v/.60
        assert abs(np.linalg.norm(last-goal)-float(r['error_m']))<.000006
        if r['result']=='goal':
            assert np.linalg.norm(last-goal)<=.035
        pts = np.linspace(pos,np.vstack((pos[1:],last)),6).reshape(-1,2)
        d = min(np.linalg.norm(pts-np.clip(pts,b[:2],b[2:]),axis=1).min() for b in boxes)-.16
        assert d>=.05 and d+.00001>=float(r['min_gap_m'])>=.05
    print(path,len(records),'checked')


if __name__=='__main__':
    for name in sys.argv[1:]:
        audit(Path(name))
