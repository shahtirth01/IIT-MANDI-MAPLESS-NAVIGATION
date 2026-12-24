"""Challenge the shipped controller with synthetic actuator lag, scan noise,
bias drift, gapped returns, and room/layout variations. Not a hardware replay."""
from pathlib import Path
import argparse,contextlib,json,math,sys
from types import SimpleNamespace as S
from unittest.mock import patch
import numpy as np
P=Path(__file__).resolve().parents[2]
parser=argparse.ArgumentParser()
parser.add_argument('--archive',type=Path,default=P/'stage2b_audit'/'MentorPiStage2BLabAudit.pyz')
parser.add_argument('--output',type=Path,required=True)
parser.add_argument('--seeds',nargs='+',type=int,default=[0,1,2])
parser.add_argument('--layouts',nargs='+')
args=parser.parse_args()
sys.path.insert(0,str(args.archive.resolve()))
from avoid import AvoidTrial
from route_guard import validate_packet
from robot import cloud,interlock
from planner import rotation,unit,norm
from nmpc import SAFE
from scipy.spatial import cKDTree
TF=S(translation=S(x=-.012,y=0.),rotation=S(x=0.,y=0.,z=0.,w=1.))
# Box coordinates in the launch frame. Wider first box and offset second
# approximate the video, not a measured layout.
LAYOUTS={
 'wide_single':(1.4,[(.62,-.16,.89,.16)],None),
 'wide_two_left':(2.,[(.62,-.16,.89,.16),(1.21,.31,1.42,.53)],None),
 'wide_two_right':(2.,[(.62,-.16,.89,.16),(1.21,-.53,1.42,-.31)],None),
 'wide_two_stagger':(2.,[(.60,-.16,.86,.12),(1.22,-.06,1.43,.15)],None),
 'sudden':(2.,[(.62,-.12,.86,.12)],('insert',.32,(1.23,-.12,1.45,.12))),
 'insert_remove':(1.7,[],('cycle',.25,(.92,-.11,1.13,.11))),
}
def scan(pos,yaw,boxes,rng,noise,gap):
    angles=np.arange(500)*2*np.pi/500; rays=unit(angles+yaw)
    origin=pos+rotation(yaw)@[-.012,0.]
    # Static distant environmental features supply registration structure.
    furniture=[(2.9,-1.65,3.15,-1.42),(2.8,1.2,3.1,1.46),(-1.4,-1.4,-1.1,-1.15)]
    with np.errstate(divide='ignore',invalid='ignore'):
        d=np.min((np.where(rays>=0,[6.,2.4],[-2.,-2.4])-origin)/rays,axis=1)
        for x1,y1,x2,y2 in boxes+furniture:
            a=([x1,y1]-origin)/rays;b=([x2,y2]-origin)/rays
            enter=np.minimum(a,b).max(axis=1);leave=np.maximum(a,b).min(axis=1)
            d=np.where((enter<=leave)&(enter>0),np.minimum(d,enter),d)
    d+=rng.normal(0.,noise,len(d))
    d[abs(np.angle(np.exp(1j*(angles-np.pi/2))))<np.deg2rad(gap/2)]=np.nan
    # Independent isolated missed pulses. Do not synthesize returns.
    d[rng.choice(len(d),size=7,replace=False)]=np.nan
    return cloud(S(ranges=d,angle_min=0.,angle_increment=2*np.pi/500,range_min=.05,range_max=12.),TF)
def run(name,seed):
    goal,initial,event=LAYOUTS[name];boxes=list(initial)
    rng=np.random.default_rng(seed)
    trial=AvoidTrial(automatic=True)
    trial.configure(lambda k,v:'route' if k=='mode' else goal if k=='goal_m' else v)
    pos=np.zeros(2);yaw=0.;actual=np.zeros(3);u=np.zeros(3)
    closest=10.;path=0.;prev_sign=0;reversals=0;states={};reasons={};trigger=None;removed=False
    alpha=(.70,.48,.33)[seed%3];yaw_gain=(1.,.90,1.05)[seed%3]
    bias=.012;drift=(0.,.002,-.003)[seed%3];noise=(.003,.004,.006)[seed%3]
    max_yaw=0.
    with patch('time.monotonic',lambda:t):
      for i in range(930):
        t=100.+i*.1
        if trial.started is not None:
            desired=u*np.array([.96,1.,yaw_gain])
            # modest drivetrain deadband and first-order response
            if abs(desired[0])<.016:desired[0]=0.
            if abs(desired[2])<.025:desired[2]=0.
            new=actual+alpha*(desired-actual)
            avg=.5*(actual+new)
            dp=.1*(rotation(yaw+.05*avg[2])@avg[:2]);pos+=dp;path+=norm(dp)
            yaw+=.1*avg[2];actual=new;max_yaw=max(max_yaw,abs(yaw))
        if event and trigger is None and pos[0]>=event[1]:trigger=i;boxes.append(event[2])
        if event and trigger is not None and event[0]=='cycle' and not removed and i-trigger>=40:
            boxes.remove(event[2]);removed=True
        hits=scan(pos,yaw,boxes,rng,noise,8+2*seed%6)
        for x1,y1,x2,y2 in boxes:closest=min(closest,norm(pos-np.clip(pos,[x1,y1],[x2,y2])))
        def hdr(frame):return S(frame_id=frame,stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
        odom=S(header=hdr('odom'),twist=S(twist=S(linear=S(x=u[0],y=u[1]),angular=S(z=u[2]))))
        imu=S(header=hdr('imu_link'),angular_velocity=S(z=actual[2]+bias+(drift if trial.started is not None else 0.)+rng.normal(0.,.002)))
        try:cmd,state=trial.step(np.zeros(3),hits,odom,imu,TF,t)
        except ValueError as e:state=str(e);cmd=np.zeros(3)
        assert interlock(t,t,[t]*3,[t]*3,cmd,matched=True,speed_limit=.20)=='ok'
        u=np.array(validate_packet(dict(cmd=cmd,issued=t,source_stamp=t,expires=t+.20),t)[0])
        if trial.started is not None:trial.issued_events.append((t,u[:2].copy(),t+.20 if u.any() else None))
        states[state]=states.get(state,0)+1
        reason=trial.planner.diagnostics.get('replan_reason')
        if reason:reasons[reason]=reasons.get(reason,0)+1
        if abs(u[2])>.06:
            sign=int(np.sign(u[2]));reversals+=int(prev_sign and sign!=prev_sign);prev_sign=sign
        if state not in ('calibrating','confirming','tracking','ready') and not state.startswith('hold_'):
            assert not u.any();break
      else:state='harness_timeout'
    return dict(name=name,seed=seed,stop=state,actual=pos.tolist(),estimate=trial.pos.tolist(),
                goal_error_m=round(norm(pos-[goal,0.]),4),min_center_m=round(closest,4),safe_return_clearance=bool(closest>=SAFE),travel_m=round(path,3),
                heading_deg=round(math.degrees(max_yaw),2),switches=trial.planner.subgoal_switches,reversals=reversals,
                states=states,replan_reasons=reasons,last_diagnostics=trial.planner.diagnostics,final_yaw_deg=round(math.degrees(yaw),3),keyframe_uses=getattr(getattr(trial,'progress',None),'keyframe_uses',0),seconds=round(max(0,i-52)*.1,1))
out=[]
for name in (args.layouts or LAYOUTS):
    for seed in args.seeds:
        with contextlib.redirect_stdout(sys.stderr):d=run(name,seed)
        out.append(d);print(name,seed,d['stop'],d['goal_error_m'],d['min_center_m'],d['switches'],d['reversals'],flush=True)
args.output.write_text(json.dumps(out,indent=2)+'\n')
