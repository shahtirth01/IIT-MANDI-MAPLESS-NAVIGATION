"""Focused fail-closed checks for the LabAudit changes; no ROS hardware."""
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch,MagicMock
import sys,numpy as np,json,contextlib,io
from scipy.spatial import cKDTree
BASE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(BASE/'stage2b_audit'/'MentorPiStage2BLabAudit.pyz'))
sys.path.insert(1,str(BASE/'stage2b'/'tests'))
from avoid import AvoidTrial
from planner import rotation,unit,norm
from nmpc import SAFE,RESERVE,RECOVERY_RESERVE,feasible
from route import Route,select
from visibility import Visibility
from progress import Progress
from arc import Arc
from lab_limits import MAX_FORWARD,MAX_TURN_RATE
import route_guard as guard
from scenarios import scan,TF

class ClearVis:
    def segment(self,p):return np.ones(len(p),dtype=bool)
    def check(self,xy,yaw,*a,**kw):return np.ones(xy.shape[:-1],dtype=bool)
class GPBlocked:
    def features(self,x):return x
    def predict(self,x):return np.full(len(x),2.),np.zeros(len(x))
tree=cKDTree(3*unit(np.arange(500)*2*np.pi/500))
# Raw observed-sector fallback only after GP search fails.
info={}
g=select(tree,ClearVis(),GPBlocked(),np.array([2.8,0.]),None,0.,np.zeros(2),info)
assert g is not None and info['raw_sector_fallback']
class Blind(ClearVis):
    def segment(self,p):return np.zeros(len(p),dtype=bool)
assert select(tree,Blind(),GPBlocked(),np.array([2.8,0.]),None,0.,np.zeros(2),{}) is None
# Intermediate braking/turning may momentarily increase terminal error.
u=np.array([[[0.,-.05],[0.,-.05]]])
assert not feasible(tree,ClearVis(),u,0.,0.,np.array([1.,0.]))[0][0]
assert feasible(tree,ClearVis(),u,0.,0.,np.array([1.,0.]),require_progress=False)[0][0]
hazard=cKDTree(np.vstack((tree.data,[SAFE-.001,0.])))
assert not feasible(hazard,ClearVis(),u,0.,0.,np.array([1.,0.]),require_progress=False,reserve=RECOVERY_RESERVE)[0][0]
# Even when every normal segment is blocked by its start-point reserve,
# the extra cushion may adapt, not the actual hard stop.
p=Route('route');p.goal=np.array([1.4,0.])
hits=scan(np.zeros(2),0.,[(.304,-.08,.504,.08)],np.random.default_rng(0),noise=0.)
cmd,state=p.step(np.zeros(2),hits,active=False,measured=np.zeros(2),scan_time=1.)
assert p.diagnostics['planning_reserve_m']<RESERVE
assert p.diagnostics['planning_reserve_m']>=RECOVERY_RESERVE
p=Route('route');cmd,state=p.step(np.zeros(2),np.vstack([hits,[SAFE-.001,0.]]),scan_time=1.)
assert state=='proximity_hard' and not cmd.any()
assert all(0<=v<=MAX_FORWARD and abs(w)<=MAX_TURN_RATE+1e-9 for v,w in Arc().sequence)
print('raw fallback, safe intermediate prefixes, adaptive planning reserve, arc cap passed')

# A recent fixed-reference keyframe bridges temporary loss without rolling
# its reference forward. Unrelated geometry and expired anchors still fail.
rays=unit(np.arange(500)*2*np.pi/500)
p=Progress(2*rays,0.)
p.estimate(2*rays,0.);p.estimate(2*rays,0.)
assert p.keyframe is not None
anchor=p.keyframe_pos.copy()
with patch.object(p,'_original',side_effect=ValueError('scan_overlap')):
    assert norm(p.estimate(2*rays,0.))<.001 and p.reference_mode=='anchored_keyframe'
    assert np.array_equal(anchor,p.keyframe_pos)
    before=p.pos.copy()
    try:p.estimate(5*rays,0.)
    except ValueError as exc: assert str(exc)=='scan_overlap'
    else:raise AssertionError('unrelated geometry accepted')
    assert np.array_equal(before,p.pos)
    p.keyframe_age=80
    try:p.estimate(2*rays,0.)
    except ValueError as exc:assert str(exc)=='scan_overlap'
    else:raise AssertionError('expired anchor accepted')
print('keyframe bounded, unrelated geometry rejected, anchor not renewed')

def recovery(kind):
    trial=AvoidTrial(automatic=True)
    trial.configure(lambda k,v:'route' if k=='mode' else .30 if k=='goal_m' else v)
    original=trial.planner.step
    pos=np.zeros(2);yaw=0.;cmd=np.zeros(3);states=[];failed=False
    def intercept(*a,**kw):
        nonlocal failed
        if trial.started is not None and pos[0]>.075 and (not failed or kind=='persistent'):
            failed=True
            return trial.planner.stop('no_progress')
        return original(*a,**kw)
    with patch.object(trial.planner,'step',side_effect=intercept),patch('time.monotonic',lambda:t):
      for i in range(300):
        t=100.+.1*i
        if trial.started is not None:
            pos+=.1*(rotation(yaw)@cmd[:2]);yaw+=.1*cmd[2]
        hits=scan(pos,yaw,[],np.random.default_rng(i),noise=0.)
        if kind=='intrusion' and trial.replan_pause is not None:
            hits=np.vstack([hits,[SAFE-.001,0.]])
        def hdr(frame):return S(frame_id=frame,stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
        o=S(header=hdr('odom'),twist=S(twist=S(linear=S(x=cmd[0],y=cmd[1]),angular=S(z=cmd[2]))))
        m=S(header=hdr('imu_link'),angular_velocity=S(z=cmd[2]))
        try:cmd,state=trial.step(np.zeros(3),hits,o,m,TF,t)
        except ValueError as e:cmd,state=np.zeros(3),str(e)
        if trial.started is not None:trial.issued_events.append((t,cmd[:2].copy(),t+.2 if cmd.any() else None))
        if state.startswith('hold_'):assert not cmd.any()
        states.append(state)
        if state not in ('calibrating','confirming','ready','tracking') and not state.startswith('hold_'):break
      else: raise AssertionError('harness timeout')
    return states,trial
s,tr=recovery('recover');assert s[-1]=='scan_goal_estimate' and s.count('hold_replan:no_progress')>=3
s,tr=recovery('persistent');assert s[-1]=='replan_exhausted:no_progress' and s.count('hold_replan:no_progress')>=3
s,tr=recovery('intrusion');assert s[-1]=='proximity_hard',s[-1]
print('zero-plan recovery: settle/replan, terminal persistent stall and sudden intrusion passed')

# Direct motor conflict must prevent a lease renewal and latch zero.
class Twist:
    def __init__(self):self.linear=S();self.angular=S()
clock=[10.];out=[];subs={};motor_count=[1]
node=MagicMock()
node.get_clock.return_value.now.side_effect=lambda:S(nanoseconds=round(clock[0]*1e9))
node.count_publishers.side_effect=lambda t:motor_count[0] if t==guard.MOTOR_TOPIC else 1
node.count_subscribers.return_value=1
node.create_publisher.side_effect=lambda typ,name,n:S(publish=lambda m:out.append(m.angular.z) if name=='/cmd_vel' else None)
node.create_subscription.side_effect=lambda typ,name,fn,n:subs.update({name:fn})
node.create_timer.side_effect=lambda dt,fn:setattr(node,'tick',fn)
ros=MagicMock();ros.create_node.return_value=node;ros.ok.return_value=False
def exercise(n):
    def send(i,w):
        subs[guard.TOPIC](S(data=json.dumps(dict(cmd=[0,0,w],session='s',seq=i,issued=clock[0],source_stamp=clock[0],expires=clock[0]+.2))))
    send(0,0);send(1,.1)
    assert out==[0,.1]
    motor_count[0]=2;clock[0]+=.05;node.tick()
    send(2,.1);assert out[-2:]==[0,0]
ros.spin.side_effect=exercise
modules={'rclpy.qos':MagicMock(),'ros_robot_controller_msgs.msg':MagicMock(),'rclpy':ros,'rclpy.signals':MagicMock(),'geometry_msgs.msg':S(Twist=Twist),'std_msgs.msg':S(String=S,Bool=S),'std_srvs.srv':S(Trigger=S)}
with contextlib.redirect_stdout(io.StringIO()) as buf,patch.dict(sys.modules,modules),patch('signal.signal'),patch('time.monotonic',lambda:clock[0]):
    guard.main()
assert 'GUARD_STOP command topic topology changed' in buf.getvalue()
print('duplicate direct motor publisher latches zero')
