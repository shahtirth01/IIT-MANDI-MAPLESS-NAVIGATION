"""Synthetic and fault-injected tests. No actual hardware or ROS motor commands."""
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import sys, numpy as np
from scipy.spatial import cKDTree
BASE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(BASE/'stage2b_commitment'/'MentorPiStage2BCommitment.pyz'))
sys.path.insert(1,str(BASE/'stage2b'/'tests'))
from avoid import AvoidTrial,classify_motion
from planner import rotation,unit,norm
from scenarios import scan,TF
import route,nmpc

assert classify_motion(np.array([.05,0]),np.array([.009,0]),.4,True)[0]=='verify'
assert classify_motion(np.array([.05,0]),np.array([0.,0]),.4,True)[0]=='stall'
assert classify_motion(np.array([.05,0]),np.array([-.01,0]),.4,True)[0]=='stall'
assert classify_motion(np.array([.05,0]),np.array([.009,0]),.4,False)[0]=='stall'
assert classify_motion(np.array([.05,0]),np.array([.02,0]),.4,True)[0]=='ok'

def plant(kind):
    trial=AvoidTrial(automatic=True)
    trial.configure(lambda k,v:'route' if k=='mode' else .30 if k=='goal_m' else v)
    pos=np.zeros(2);yaw=0.;cmd=np.zeros(3);states=[];rng=np.random.default_rng(2)
    with patch('time.monotonic',lambda:t):
        for tick in range(400):
            t=100.+tick*.1
            gain={'zero':0.,'opposite':-.20,'recover':.20 if not trial.mismatch_used else 1.,
                  'repeat':.20,'intrusion':.20,'uncertain':.20,'unsettled':.20,'rolling':.20}[kind]
            if trial.started is not None:
                pos+=.1*gain*(rotation(yaw)@cmd[:2]);yaw+=.1*cmd[2]
            if kind=='rolling' and trial.mismatch_pause is not None:pos[0]+=.012
            hits=scan(pos,yaw,[],rng,noise=0.)
            if kind=='intrusion' and trial.mismatch_pause is not None:
                hits=np.vstack([hits,[.20,0.]])
            def h(frame):return S(frame_id=frame,stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
            odom=S(header=h('odom'),twist=S(twist=S(linear=S(x=.03 if kind=='unsettled' and trial.mismatch_pause is not None else cmd[0],y=cmd[1]),angular=S(z=cmd[2]))))
            imu=S(header=h('imu_link'),angular_velocity=S(z=cmd[2]))
            if kind=='uncertain' and trial.mismatch_pause is not None:
                # A second fit cannot be used to resume an unverified move.
                with patch.object(trial.progress,'estimate',side_effect=ValueError('scan_inconsistent')):
                    try: cmd,state=trial.step(np.zeros(3),hits,odom,imu,TF,t)
                    except ValueError as e:cmd,state=np.zeros(3),str(e)
            else:
                try: cmd,state=trial.step(np.zeros(3),hits,odom,imu,TF,t)
                except ValueError as e:cmd,state=np.zeros(3),str(e)
            if trial.started is not None:trial.issued_events.append((t,cmd[:2].copy(),t+.20 if cmd.any() else None))
            if state.startswith('hold_'):assert not cmd.any()
            states.append(state)
            if state not in ('calibrating','confirming','tracking','ready') and not state.startswith('hold_'):break
        else:raise AssertionError('harness timeout')
    print(kind,state,'hold_count',states.count('hold_motion_mismatch'),flush=True)
    return states,trial
a,tr=plant('recover');assert a[-1]=='scan_goal_estimate' and a.count('hold_motion_mismatch')==3 and tr.mismatch_used,a[-1]
a,tr=plant('zero');assert a[-1]=='motion_mismatch' and not tr.mismatch_used
a,tr=plant('opposite');assert a[-1]=='motion_mismatch' and not tr.mismatch_used
a,tr=plant('repeat');assert a[-1].startswith('motion_mismatch') and a.count('hold_motion_mismatch')==3
a,tr=plant('intrusion');assert a[-1]=='proximity_hard' and a.count('hold_motion_mismatch')==1
a,tr=plant('uncertain');assert a[-1]=='scan_inconsistent' and a.count('hold_motion_mismatch')==1
a,tr=plant('unsettled');assert a[-1]=='motion_mismatch verification_failed' and a.count('hold_motion_mismatch')>=9
a,tr=plant('rolling');assert a[-1]=='motion_mismatch verification_failed' and a.count('hold_motion_mismatch')>=9

# A geometrically visible short path exists, but no standard-length path.
class GP:
    def features(self,rays):return rays
    def predict(self,rays):return np.zeros(len(rays)),np.zeros(len(rays))
class ShortVis:
    def segment(self,pts):return norm(pts,axis=1)<=.26+1e-9
tree=cKDTree(3*unit(np.arange(500)*2*np.pi/500))
info={}
target=route.select(tree,ShortVis(),GP(),np.array([1.4,0]),None,0.,np.zeros(2),info)
assert target is not None and norm(target)<=.26+1e-8 and info['short_subgoal']
print('short eligible target',target,info['sector_search'])
class Blind:
    def segment(self,pts):return np.zeros(len(pts),bool)
assert route.select(tree,Blind(),GP(),np.array([1.4,0]),None,0.,np.zeros(2),{}) is None
# One rejected controller target -> alternate target, full original NMPC solve.
r=route.Route('route');r.goal=np.array([1.4,0.])
hits=scan(np.zeros(2),0.,[],np.random.default_rng(0),noise=0.)
real=route.optimize
counter=[0]
def opt(*a,**kw):
    counter[0]+=1
    return None if counter[0]==1 else real(*a,**kw)
with patch.object(route,'select',side_effect=[np.array([.68,0.]),np.array([.46,.2])]),patch.object(route,'optimize',side_effect=opt):
    u,state=r.step(np.zeros(2),hits,scan_time=1.,heading=0.,measured=np.zeros(2))
assert state=='tracking' and counter[0]==2 and r.diagnostics['replan_reason']=='alternate_subgoal_control'
print('one verified alternate solve',u)
r=route.Route('route');r.goal=np.array([1.4,0.])
with patch.object(route,'select',side_effect=[np.array([.68,0.]),np.array([.46,.2])]),patch.object(route,'optimize',return_value=None) as solve:
    u,state=r.step(np.zeros(2),hits,scan_time=1.,heading=0.,measured=np.zeros(2))
assert not u.any() and state=='no_feasible_control' and solve.call_count==2
print('both infeasible -> zero stop')
