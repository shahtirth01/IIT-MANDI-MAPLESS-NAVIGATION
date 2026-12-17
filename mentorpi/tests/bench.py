"""Offline ROS-free sensor and plant simulation. Never starts a ROS node."""
import gzip,sys,json,math,time
from types import SimpleNamespace as S
from unittest.mock import patch
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[1]
baseline='--baseline' in sys.argv
sys.path.insert(0,str(root/"MentorPiAlign.pyz" if (root/"MentorPiAlign.pyz").exists() else root/"src"))
import route_guard as guard
from avoid import AvoidTrial
from planner import rotation,unit,norm
from robot import cloud,interlock
from escape import coverage_gaps
tf=S(translation=S(x=-.012,y=0.),rotation=S(x=0.,y=0.,z=0.,w=1.))
with gzip.open(root/"tests"/"scans.json.gz","rt") as f:
    frames=json.load(f)
recorded=[cloud(S(**s),tf) for s in frames]
angles=np.arange(500)*2*np.pi/500
def room(x,y,yaw,noise,rng,gap=0):
    origin=np.array([x,y])+rotation(yaw)@[-.012,0.]
    rays=unit(angles+yaw)
    with np.errstate(divide='ignore'):
        d=np.min((np.where(rays>=0,[3.,2.],[-2.,-1.5])-origin)/rays,axis=1)
    d+=rng.normal(0,noise,len(d))
    for xmin,ymin,xmax,ymax in boxes:
        with np.errstate(divide='ignore',invalid='ignore'):
            a=([xmin,ymin]-origin)/rays
            b=([xmax,ymax]-origin)/rays
        enter=np.minimum(a,b).max(axis=1)
        leave=np.maximum(a,b).min(axis=1)
        d=np.where((enter<=leave)&(enter>0),np.minimum(d,enter),d)
    if gap:
        mid=np.pi/2 if gap>0 else 0.
        d[abs(np.angle(np.exp(1j*(angles-mid))))<np.deg2rad(abs(gap)/2)]=np.nan
    return cloud(S(ranges=d,angle_min=0.,angle_increment=2*np.pi/500,range_min=.05,range_max=12.),tf)

def run(dead=0.,gain=1.,lost=False,noise=0.,bias=0.,seed=0,replay=False,gap=0,obstacle=False,limit=.20,floor=0.,mode='route',dry=False,goal=1.2,yaw_gain=1.,lag=False):
    rng=np.random.default_rng(seed)
    trial=AvoidTrial(automatic=True)
    trial.configure(lambda k,v: True if False else (mode if k=='mode' else goal if k=='goal_m' else v))
    if dry:
        trial.planner.motors_enabled=False
        trial.timeout_s=2.
    assert trial.speed_limit==.20
    # Counterfactual only, never change deployed limits.
    trial.planner.cruise=trial.speed_limit=limit
    trial.planner.sim_floor=floor
    pos=np.zeros(2)
    yaw=gyro=0.
    u=np.zeros(3)
    both=0; times=[]
    max_heading=0.;peak=0.;peak_w=0.; prev=None;closest=10.
    with patch('time.monotonic',lambda:t):
        for tick in range(880):
            t=100.+tick*.1
            if trial.started is not None:
                moving=not lost and not dry and not replay 
                last_gyro=gyro
                gyro=(u[2]*yaw_gain+bias) if moving and abs(u[2])>=dead else 0.
                pos+=.1*(rotation(yaw)@u[:2])*gain*moving
                if lag:gyro=.5*(last_gyro+gyro)
                yaw+=.1*gyro
                max_heading=max(max_heading,abs(yaw))
            def header(frame):
                return S(frame_id=frame,stamp=S(sec=int(t),nanosec=round((t-int(t))*1e9)))
            odom=S(header=header('odom'),twist=S(twist=S(linear=S(x=u[0],y=u[1]),angular=S(z=u[2]))))
            imu=S(header=header('imu_link'),angular_velocity=S(z=gyro))
            hits=recorded[tick%len(recorded)] if replay else room(*pos,yaw,noise,rng,gap)
            if obstacle and pos[0]>.08:
                hits=np.vstack([hits,[.22,0.]])
            try:
                start=time.perf_counter()
                cmd,state=trial.step(np.zeros(3),hits,odom,imu,tf,t)
                if state=="tracking":times.append(1000*(time.perf_counter()-start))
            except ValueError as e:
                state=str(e)
                cmd=np.zeros(3)
            assert interlock(t,t,[t]*3,[t]*3,cmd,matched=True,speed_limit=limit)=='ok'
            u=np.array(guard.validate_packet(dict(cmd=cmd,issued=t,source_stamp=t,expires=t+.20),t)[0])
            if trial.started is not None and not dry:
                trial.issued_events.append((t,u[:2].copy(),t+.20 if u.any() else None))
            both+=int(u[0]>1.e-4 and abs(u[2])>.01)
            for x1,y1,x2,y2 in boxes:
                closest=min(closest,norm(pos-np.clip(pos,[x1,y1],[x2,y2])))
            key=(trial.planner.escape.mode,state,tuple(np.sign(u[:2])))
            if key!=prev:print(tick,pos.round(3),key);prev=key
            peak_w=max(peak_w,abs(u[2])); peak=max(peak,norm(u[:2]))
            assert norm(u[:2])<=.20 and u[1]==0 and abs(u[2])<=.350001
            if state=="scan_goal_estimate": assert norm(pos-[goal,0])<=.05
            if state not in ('calibrating','confirming','tracking','ready') and not state.startswith('hold_'):
                assert not u.any()
                break
    assert tick<879
    return dict(max_heading_deg=round(math.degrees(max_heading),3),joint_steps=both,p95_ms=round(float(np.percentile(times,95)),2) if times else None,kl_limit=trial.planner.gp.threshold,gp_updates=trial.planner.gp.updates,relocated=trial.planner.gp.replacements,peak_w=float(peak_w),min_center=round(float(closest),3),stop=state,actual=pos.round(4).tolist(),estimate=trial.pos.round(4).tolist(),peak=round(float(peak),4),yaw_deg=round(math.degrees(yaw),3),solves=trial.planner.solves,reused=trial.planner.reused,ticks=tick)


boxes=[(.55,-.10,.75,.10)]
if __name__=="__main__": print(run())
