"""Overshoot correction: no translation or outward yaw outside nominal bound."""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
P=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(P/'MentorPiStage2BHeading.pyz'))
from nmpc import feasible,optimize,SAFE
from planner import unit,rotation
from lab_limits import MAX_HEADING,HARD_HEADING
from route import Route
class Clear:
    def check(self,xy,*a,**kw): return np.ones(xy.shape[:-1],bool)
tree=cKDTree(3*unit(np.linspace(0,2*np.pi,500,endpoint=False)))
for sign in [-1,1]:
    yaw0=sign*np.deg2rad(81)
    goal=rotation(-yaw0)@np.array([1.,0.])
    inward=np.array([[[0.,-sign*.20]]])
    outward=inward.copy();outward[:,:,1]*=-1
    travel=inward.copy();travel[:,:,0]=.02
    assert feasible(tree,Clear(),inward,yaw0,0.,goal,require_progress=False)[0][0]
    assert not feasible(tree,Clear(),outward,yaw0,0.,goal,require_progress=False)[0][0]
    assert not feasible(tree,Clear(),travel,yaw0,0.,goal,require_progress=False)[0][0]
    plan=optimize(tree,Clear(),goal,np.zeros(2),yaw0,0.,np.random.default_rng(2),1.)
    assert plan is not None and plan[0,0]==0. and plan[0,1]*sign<0.
    r=Route('route');u,state=r.step(np.zeros(2),tree.data,scan_time=1.,heading=sign*(HARD_HEADING+.003))
    assert state=='heading_drift' and not u.any()
    r=Route('route');r.goal=np.array([1.4,0.]);r.last=np.array([.04,0.,sign*.02])
    u,state=r.step(np.zeros(2),tree.data,scan_time=1.,heading=yaw0,measured=np.array([.04,0.]),gyro_rate=sign*.10)
    assert state=='heading_settle' and not u.any(),(state,u)
    r=Route('route');r.goal=np.array([1.4,0.]);u,state=r.step(np.zeros(2),tree.data,scan_time=1.,heading=yaw0,measured=np.zeros(2),gyro_rate=0.)
    assert state=='tracking' and u[0]==0. and u[2]*sign<0.,(state,u)
    r=Route('route');r.goal=np.array([1.4,0.]);u,state=r.step(np.zeros(2),np.vstack([tree.data,[SAFE-.001,0.]]),scan_time=1.,heading=yaw0)
    assert state=='proximity_hard' and not u.any()
print('both signs: settle first, inward turn only, hard heading and proximity stop unchanged except measured envelope 85deg')
# Approximate the logged pose and box front using synthetic geometry, not
# raw scan replay. The actual box width is unknown: vary it across 3 widths.
for halfwidth in (.10,.16,.22):
    pos=np.array([.339,-.058]); yaw=np.deg2rad(-80.7)
    r=Route('route');r.goal=np.array([1.4,0.])
    rays=unit(np.arange(500)*2*np.pi/500+yaw)
    box=[.665,-halfwidth,.895,halfwidth]
    with np.errstate(divide='ignore',invalid='ignore'):
        d=np.min((np.where(rays>=0,[5.,2.4],[-2.,-2.4])-pos)/rays,axis=1)
        a=(np.array(box[:2])-pos)/rays;b=(np.array(box[2:])-pos)/rays
        e=np.minimum(a,b).max(axis=1);l=np.maximum(a,b).min(axis=1)
        d=np.where((e<=l)&(e>0),np.minimum(e,d),d)
    hits=(d[:,None]*rays)@rotation(yaw)
    r.last=np.array([.08,0,0.])
    u,state=r.step(pos,hits,scan_time=1.,heading=yaw,measured=np.array([.08,0.]),gyro_rate=-.08)
    assert state=='heading_settle' and not u.any()
    r.recovery_solve=True
    u,state=r.step(pos,hits,scan_time=1.5,heading=yaw,measured=np.zeros(2),gyro_rate=0.)
    assert state=='tracking' and u[0]==0 and u[2]>0,(state,u)
    print('approximate box width',2*halfwidth,'settled inward command',u)
