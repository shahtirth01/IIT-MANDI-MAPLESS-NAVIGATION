import sys,numpy as np,runpy
from unittest.mock import patch,MagicMock
sys.path.insert(0,'MentorPiAlign.pyz')
from avoid import issued_travel, Inputs
from planner import AVSGP,unit
def travel(delay):
    ev=[(.1*i+delay,np.array([.04*(i+1),0]),.1*i+delay+.2) for i in range(5)]
    return issued_travel(ev,0,.5)[0]
assert np.isclose(travel(0),.060)
assert np.isclose(travel(.04),.052)
assert np.isclose(travel(.12),.0368)
v=np.array([.2,0.])
for end,dist in [(.2,.04),(.09,.018),(.6,.04)]:
    assert np.isclose(issued_travel([(0,v,end)],0,.5)[0],dist)
ev=[(.1,v,.30),(.15,np.zeros(2),None),(.3,v,.5)]
assert np.isclose(issued_travel(ev,.12,.2)[0],.006)
assert Inputs().history['/imu'].maxlen==128
for args in [['--guard'],['--guard','--ros-args'],['--ros-args','--guard']]:
    guard=MagicMock()
    with patch.dict(sys.modules,route_guard=guard),patch.object(sys,'argv',['app']+args):
        runpy.run_path('MentorPiAlign.pyz',run_name='__main__')
        guard.main.assert_called_once()
        assert '--guard' not in sys.argv
x=unit(np.arange(48)*np.pi/24+np.pi/48)
gps=[]
for scale in [1.,3.]:
    g=AVSGP()
    g.threshold=0.
    g.observe(x*scale,np.ones(48)*2)
    g.observe(x*scale,np.r_[.5,np.ones(47)*1.7])
    assert g.replacements==1 and np.allclose(np.linalg.norm(g.z,axis=1),1)
    gps.append(g)
assert np.allclose(gps[0].mean,gps[1].mean)
print('lease, 120 ms, guard CLI, IMU history, GP relocation passed')
