"""Audit committed traces separately from the ray caster, using dense segments."""
import csv
import numpy as np
from pathlib import Path
from sim import layout, DEV, TEST

root = Path('results')
summary = list(csv.DictReader(open(root/'summary.csv')))
expected = {(n,s) for group,seeds in [(DEV,[7,17,37,53,79]),(TEST,[103,211,313,419,521])]
            for n in group for s in seeds}
assert len(summary)==len(expected)
worst = 1.
for r in summary:
    n,s = r['layout'],int(r['seed'])
    expected.remove((n,s))
    boxes, goal = layout(n,s)
    rows = list(csv.DictReader(open(root/f'{n}-{s}.csv')))
    assert len(rows)==int(r['ticks'])
    data = np.array([[float(row[k]) for k in ('x','y','vx','vy','omega','clearance_lower')]
                     for row in rows])
    assert np.isfinite(data).all()
    assert np.max(np.linalg.norm(data[:,2:4],axis=1))<=.100001
    assert np.max(abs(data[:,4]))<=.150001
    assert np.all(data[-1,2:5]==0)
    assert all((row['state']=='tracking')==(np.linalg.norm(u)>0)
               for row,u in zip(rows,data[:,2:4]))
    assert all(row['state']==r['status'] for row in rows if row['state']!='tracking')
    if n in ['sealed','partition']:
        assert r['status']=='stalled'
    else:
        assert r['status']=='goal' and np.linalg.norm(data[-1,:2]-goal)<=.035
    a,b = data[:-1,:2],data[1:,:2]
    pts = np.linspace(a,b,11).reshape(-1,2)
    d = min(np.linalg.norm(pts-np.clip(pts,box[:2],box[2:]),axis=1).min()
            for box in boxes)-.16
    assert d>=.05 and data[:,5].min()>=.05
    assert abs(float(r['min_m'])-data[:,5].min())<.000006
    worst = min(worst,d)
print('Traces checked',len(summary),'minimum resampled clearance (m)',worst)
