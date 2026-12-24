"""Closed-loop synthetic scans + existing adapter/relay, no ROS or hardware."""
from pathlib import Path
import json, sys, time, math
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
APP=ROOT/'stage2b'/'MentorPiStage2B.pyz'
# Import actual packaged controller, optionally frozen baseline for comparison.
sys.path.insert(0,str(ROOT/'MentorPiAlign.pyz' if '--baseline' in sys.argv else APP))
from avoid import AvoidTrial
from robot import cloud, interlock
from route_guard import validate_packet
from planner import unit, rotation, norm
from nmpc import SAFE, RESERVE

TF=S(translation=S(x=-.012,y=0.),rotation=S(x=0.,y=0.,z=0.,w=1.))
SCENARIOS={
 'clear_140':(1.4,[],None),
 'single_140':(1.4,[(.515,-.10,.715,.10)],None),
 'clear_170':(1.7,[],None),
 'clear_200':(2.,[],None),
 'two_200':(2.,[(.52,-.10,.72,.10),(1.20,-.15,1.40,.05)],None),
 'two_staggered_200':(2.,[(.52,-.18,.72,.02),(1.20,.00,1.40,.20)],None),
 'two_same_side_200':(2.,[(.52,-.10,.72,.10),(1.15,-.25,1.35,-.05)],None),
 'three_200':(2.,[(.52,-.10,.72,.10),(1.20,-.15,1.40,.05),(.88,.50,1.08,.70)],None),
 'two_dynamic_200':(2.,[(.52,-.10,.72,.10)],('insert',.70,(1.40,-.10,1.60,.10))),
 'two_dynamic_cycle_200':(2.,[(.52,-.10,.72,.10)],('cycle',.70,(1.40,-.10,1.60,.10))),
 'insert_170':(1.7,[],('insert',.25,(.91,-.10,1.11,.10))),
 'insert_remove_170':(1.7,[],('cycle',.25,(.91,-.10,1.11,.10))),
 'remove_170':(1.7,[(.72,-.10,.92,.10)],('remove',.20,None)),
 'brake_stop_140':(1.4,[],('brake',.20,None)),
 'goal_block_persistent':(1.4,[],('insert',.20,(1.35,-.12,1.55,.12))),
 'hard_stop_140':(1.4,[],('hard',.20,None)),
 'goal_block_remove':(1.4,[],('goal_cycle',.20,(1.35,-.12,1.55,.12))),
 'wall':(1.4,[(.70,-1.49,.9,1.99)],None),
}

def scan(pos,yaw,boxes,rng,noise=.002,gap=0):
    angles=np.arange(500)*2*np.pi/500
    rays=unit(angles+yaw)
    origin=pos+rotation(yaw)@[-.012,0.]
    with np.errstate(divide='ignore',invalid='ignore'):
        d=np.min((np.where(rays>=0,[3.,2.],[-2.,-1.5])-origin)/rays,axis=1)
        for x1,y1,x2,y2 in boxes:
            a=([x1,y1]-origin)/rays; b=([x2,y2]-origin)/rays
            enter=np.minimum(a,b).max(axis=1); leave=np.maximum(a,b).min(axis=1)
            d=np.where((enter<=leave)&(enter>0),np.minimum(d,enter),d)
    d+=rng.normal(0.,noise,len(d))
    if gap:
        d[abs(np.angle(np.exp(1j*(angles-np.pi/2))))<np.deg2rad(gap/2)]=np.nan
    return cloud(S(ranges=d,angle_min=0.,angle_increment=2*np.pi/500,range_min=.05,range_max=12.),TF)

def run(name,seed=0,noise=.002,gap=0,kl_override=None):
    goal,initial,event=SCENARIOS[name]; boxes=list(initial)
    rng=np.random.default_rng(seed); trial=AvoidTrial(automatic=True)
    trial.configure(lambda k,v: 'route' if k=='mode' else goal if k=='goal_m' else kl_override if k=='kl_threshold' and kl_override is not None else v)
    pos=np.zeros(2); yaw=gyro=0.; u=np.zeros(3); path=0.; closest=10.; times=[]
    trigger=None; removed=None; reversal=0; prev_sign=0; max_heading=0.; states={}; events=[]; replan_reasons={}; target_history=[]; event_commands=[]
    with patch('time.monotonic',lambda:t):
      for tick in range(1000):
        t=100.+tick*.1
        if trial.started is not None:
            dp=.1*(rotation(yaw)@u[:2]); pos+=dp; path+=norm(dp); gyro=u[2]; yaw+=.1*gyro; max_heading=max(max_heading,abs(yaw))
        if event and trigger is None and pos[0]>=event[1]:
            trigger=tick
            if event[0] in ('insert','cycle','goal_cycle'): boxes.append(event[2])
            if event[0]=='remove': boxes=[]; removed=tick
            events.append((tick,event[0],pos.round(3).tolist()))
        if event and trigger is not None and removed is None and ((event[0]=='cycle' and tick-trigger>=40) or (event[0]=='goal_cycle' and tick-trigger>=8)):
            removed=tick; boxes.remove(event[2]); events.append((tick,'removed',pos.round(3).tolist()))
        hits=scan(pos,yaw,boxes,rng,noise,gap)
        if event and trigger is not None and event[0] in ('hard','brake'): hits=np.vstack([hits,[.22 if event[0]=='hard' else .34,0.]])
        for x1,y1,x2,y2 in boxes: closest=min(closest,norm(pos-np.clip(pos,[x1,y1],[x2,y2])))
        def header(frame):return S(frame_id=frame,stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
        odom=S(header=header('odom'),twist=S(twist=S(linear=S(x=u[0],y=u[1]),angular=S(z=u[2]))))
        imu=S(header=header('imu_link'),angular_velocity=S(z=gyro))
        try:
            start=time.perf_counter(); cmd,state=trial.step(np.zeros(3),hits,odom,imu,TF,t)
            if state=='tracking':times.append(1000*(time.perf_counter()-start))
        except ValueError as e:state=str(e);cmd=np.zeros(3)
        assert interlock(t,t,[t]*3,[t]*3,cmd,matched=True,speed_limit=.20)=='ok'
        u=np.array(validate_packet(dict(cmd=cmd,issued=t,source_stamp=t,expires=t+.20),t)[0])
        if trial.started is not None: trial.issued_events.append((t,u[:2].copy(),t+.20 if u.any() else None))
        states[state]=states.get(state,0)+1
        diag=trial.planner.diagnostics
        reason=diag.get('replan_reason')
        if reason:replan_reasons[reason]=replan_reasons.get(reason,0)+1
        target=diag.get('subgoal')
        if target is not None and (not target_history or norm(np.array(target)-target_history[-1][1])>.12):target_history.append((tick,target))
        if trigger is not None and (0<=tick-trigger<=6 or removed is not None and 0<=tick-removed<=3):event_commands.append((tick,state,u.round(3).tolist(),reason,target))
        if abs(u[2])>.06:
            sign=int(np.sign(u[2])); reversal+=int(prev_sign and sign!=prev_sign);prev_sign=sign
        assert u[1]==0 and 0<=u[0]<=.20 and abs(u[2])<=.35
        if state not in ('calibrating','confirming','tracking','ready') and not state.startswith('hold_'):
            assert not u.any(); break
      else: state='harness_timeout'
    return dict(name=name,seed=seed,stop=state,goal=goal,actual=pos.round(4).tolist(),estimate=trial.pos.round(4).tolist(),goal_error_m=round(float(norm(pos-[goal,0.])),4),min_center_m=round(float(closest),4),travel_m=round(float(path),3),max_heading_deg=round(math.degrees(max_heading),2),tracking_s=round(max(0,tick-52)*.1,1),solves=trial.planner.solves,reused=trial.planner.reused,gp_updates=trial.planner.gp.updates,switches=trial.planner.subgoal_switches,yaw_reversals=reversal,p95_ms=round(float(np.percentile(times,95)),2) if times else None,events=events,event_commands=event_commands,replan_reasons=replan_reasons,states=states,target_history=target_history)

if __name__=='__main__':
    names=[s for s in sys.argv[1:] if s in SCENARIOS] or list(SCENARIOS)
    for name in names:
        result=run(name)
        print('RESULT',json.dumps(result),flush=True)
