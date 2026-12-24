"""Fault-injected convergence-hold regression and rejected-fit acceptance tests."""
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import patch
import sys,numpy as np
base=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(base/'stage2b_fit'/'MentorPiStage2BFit.pyz'))
sys.path.insert(1,str(base/'stage2b'/'tests'))
from avoid import AvoidTrial
from progress import Progress
from planner import rotation,unit,norm
from scenarios import scan,TF
from nmpc import SAFE

# An update-only failure may use a previous accepted seed, never a failed one.
p=Progress(2*unit(np.arange(500)*2*np.pi/500),0.)
p.last_offset=.03
calls=[]
def retry(hits,heading,seed):
    calls.append(seed)
    p.inliers=250; p.required=175
    if seed==0.:
        p.failed_gates=('update',)
        p.fit_offset=.04
        raise ValueError('scan_inconsistent')
    assert seed==.03
    p.fit_offset=.025
    return p.pos.copy()
with patch.object(p,'_fit',side_effect=retry):
    p.estimate(2*unit(np.arange(500)*2*np.pi/500),0.)
assert calls==[0.,.03] and p.last_offset==.025
for gate in ('shift','residual'):
    def reject(*args):
        p.failed_gates=(gate,)
        raise ValueError('scan_inconsistent')
    before=p.pos.copy()
    with patch.object(p,'_fit',side_effect=reject) as fit:
        try: p.estimate(2*unit(np.arange(500)*2*np.pi/500),0.)
        except ValueError as e: assert str(e)=='scan_inconsistent'
        else: raise AssertionError('bad fit accepted')
    assert fit.call_count==1 and np.array_equal(before,p.pos) and p.last_offset is None
print('accepted seed only; large shift and residual not retried')

def run(kind):
    tr=AvoidTrial(automatic=True)
    tr.configure(lambda k,v:'route' if k=='mode' else .30 if k=='goal_m' else v)
    pos=np.zeros(2);yaw=0.;cmd=np.zeros(3);states=[];injected=0
    orig=Progress.estimate
    def estimate(self,hits,heading):
        nonlocal injected
        if pos[0]>.075 and (injected<2 or kind=='persistent'):
            injected+=1
            self.failed_gates=('residual',) if kind=='residual' and injected>=2 else ('update',)
            raise ValueError('scan_inconsistent')
        if kind=='second' and injected==2 and pos[0]>.15:
            injected+=1; self.failed_gates=('update',)
            raise ValueError('scan_inconsistent')
        return orig(self,hits,heading)
    with patch.object(Progress,'estimate',estimate),patch('time.monotonic',lambda:t):
      for i in range(350):
        t=100.+i*.1
        if tr.started is not None:
            pos+=.1*(rotation(yaw)@cmd[:2]);yaw+=.1*cmd[2]
        hits=scan(pos,yaw,[],np.random.default_rng(i),noise=0.)
        if kind=='intrusion' and tr.fit_pause is not None:
            hits=np.vstack([hits,[SAFE-.001,0.]])
        if kind=='brake' and pos[0]>.075 and injected==0:
            hits=np.vstack([hits,[SAFE+.03,0.]])
        def h(frame):return S(frame_id=frame,stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
        od=S(header=h('odom'),twist=S(twist=S(linear=S(x=cmd[0],y=cmd[1]),angular=S(z=cmd[2]))))
        imu=S(header=h('imu_link'),angular_velocity=S(z=cmd[2]))
        try:cmd,state=tr.step(np.zeros(3),hits,od,imu,TF,t)
        except ValueError as e:cmd,state=np.zeros(3),str(e)
        if tr.started is not None:tr.issued_events.append((t,cmd[:2].copy(),t+.20 if cmd.any() else None))
        if state.startswith('hold_'):assert not cmd.any()
        states.append(state)
        if state not in ('tracking','calibrating','confirming','ready') and not state.startswith('hold_'):break
      else:raise AssertionError('harness timeout')
    print(kind,state,states.count('hold_fit'))
    return state,states
s,st=run('recover'); assert s=='scan_goal_estimate' and st.count('hold_fit')>=4
s,st=run('persistent');assert s=='fit_pause_limit' and 8<=st.count('hold_fit')<=11
s,st=run('residual');assert s=='scan_inconsistent' and st.count('hold_fit')==1
s,st=run('intrusion');assert s=='proximity_hard'
s,st=run('second');assert s=='scan_inconsistent' and st.count('hold_fit')>=4

s,st=run('brake');assert s=='braking_intrusion' and st.count('hold_fit')==0
