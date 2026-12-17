import sys
sys.path.insert(0,'MentorPiAlign.pyz')
from avoid import integrate_yaw
from types import SimpleNamespace as S
def point(ms,g):
    return S(header=S(stamp=S(sec=0,nanosec=ms*1000000),frame_id='imu_link'),angular_velocity=S(z=g)),0
def run(rows):
    return integrate_yaw(rows,.01,0.,0.,.1,0.)
assert run([])==(0.,0)
v,n=run([point(75,.11),point(25,.11),point(50,.21),point(50,.21),point(120,.7)])
assert n==3 and abs(v-.01)<1e-10
for g in [.9,float('nan')]:
    try:run([point(20,g)])
    except ValueError:pass
    else:raise AssertionError
print('integration checks passed')
import bench as b
from progress import Progress
import numpy as np
b.boxes=[]
rng=np.random.default_rng(7)
def hits(x):
    return b.room(x,0.,0.,.001,rng)
p=Progress(hits(0),0.)
for x in np.arange(1,51)*.02:
    pos=p.estimate(hits(x),0.)
assert abs(pos[0]-1)<.01
print('synthetic 1 m fit',pos)
pos=p.estimate(hits(1),.05)
assert abs(p.fit_offset)>.035 and abs(pos[0]-1)<.01
print('large fit offset retained',p.fit_offset)
try:p.estimate(hits(1.06),0.)
except ValueError as e:
    assert str(e) in ('scan_inconsistent','scan_overlap')
    print('translation check retained',e)
else:raise AssertionError
