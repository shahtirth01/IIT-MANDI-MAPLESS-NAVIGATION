"""Bounded straight retreat, separate from forward-only NMPC."""
from collections import deque
import math
import numpy as np
from scipy.spatial import cKDTree
from planner import ZERO, norm, unit, segment_clearance
from escape import coverage_gaps, LIDAR_ORIGIN
from visibility import Visibility
from nmpc import SAFE
from lab_limits import MAX_REVERSE, RETREAT_DISTANCE

# Include the existing reaction/braking bound and an extra 30 mm reserve.
STOP_REAR=MAX_REVERSE*(.55+MAX_REVERSE/.8)+.03

def rear_clear(hits, distance):
    hits=np.asarray(hits,float)
    if hits.ndim!=2 or hits.shape[1]!=2 or len(hits)<120 or not np.isfinite(hits).all():
        return False
    if not math.isfinite(distance) or not 0<=distance<=RETREAT_DISTANCE+.001:
        return False
    end=np.array([-distance-STOP_REAR,0.])
    if segment_clearance(cKDTree(hits),ZERO[:2],end)<SAFE+.02:
        return False
    vis=Visibility(hits)
    if not vis.check(ZERO[:2],0.,end=end):
        return False
    # Require actual rear observations, not GP-filled missing beams.
    gap=coverage_gaps(hits,math.pi,SAFE+norm(end),end=end)
    if gap is None or gap:
        return False
    # A gap at the rear centre, or an entirely missing rear sector,
    # must not be treated as free space.
    angle=np.arctan2(hits[:,1]-LIDAR_ORIGIN[1],hits[:,0]-LIDAR_ORIGIN[0])
    rear=np.sort((angle-math.pi+math.pi)%(2*math.pi)-math.pi)
    rear=rear[abs(rear)<=1.35]
    return len(rear)>=12 and np.diff(np.r_[-1.35,rear,1.35]).max()<=math.radians(10)

class Retreat:
    def __init__(self):
        self.phase=None
        self.samples=deque()
        self.attempts=0
        self.last_anchor=None
        self.stable=0

    @property
    def active(self):
        return self.phase is not None

    def observe(self,t,pos,hits,last_cmd):
        # Persistent nearby blocking obstacle plus negligible translation;
        # turning or repeated replans may not reset this observation.
        near=(hits[:,0]>0)&(abs(hits[:,1])<.26)
        front=float(norm(hits[near],axis=1).min()) if near.any() else math.inf
        self.samples.append((t,pos.copy(),front,float(last_cmd[2])))
        while len(self.samples)>1 and t-self.samples[0][0]>1.6:
            self.samples.popleft()
        age=t-self.samples[0][0]
        closest=min(r[2] for r in self.samples)
        turning=any(abs(r[3])>=.12 for r in self.samples)
        required=.75 if closest<=.34 and turning else 1.25
        if len(self.samples)<5 or age<required:
            return False
        a=self.samples[0][1]
        if max(norm(r[1]-a) for r in self.samples)>.045:
            return False
        # Current obstacle may have moved out of the narrow front sector
        # during a turn, but there must still be a nearby raw return.
        if closest>.45 or norm(hits,axis=1).min()>.48:
            return False
        if self.last_anchor is not None and norm(pos-self.last_anchor)<.25:
            return False
        return self.attempts<3

    def start(self,now,pos,heading):
        self.phase='brake'; self.since=now; self.anchor=pos.copy()
        self.yaw=heading; self.prev=pos.copy(); self.stable=0
        self.attempts+=1; self.last_anchor=pos.copy()

    def step(self,now,pos,heading,hits,v,gyro,wz,*,fresh,lateral_limit):
        if not self.active:
            raise ValueError('retreat_state')
        if not np.isfinite(hits).all() or len(hits)<120 or norm(hits,axis=1).min()<SAFE:
            raise ValueError('proximity_hard')
        if not Visibility(hits).check(ZERO[:2],0.) or abs(v[1])>.015:
            raise ValueError('retreat_unobserved_or_strafe')
        stationary=(fresh and norm(v)<=.025 and abs(gyro)<=.08 and abs(wz)<=.08
                    and norm(pos-self.prev)<=.008)
        self.prev=pos.copy()
        if self.phase!='reverse':
            if now-self.since>=1.2:
                raise ValueError('retreat_settle_timeout')
            self.stable=self.stable+1 if stationary else 0
            if self.phase=='brake':
                if norm(pos-self.anchor)>.055 or abs(heading-self.yaw)>.15:
                    raise ValueError('retreat_brake_motion')
                if self.stable<3:
                    return ZERO.copy(),'hold_retreat_brake'
                end=pos-unit(heading)*(RETREAT_DISTANCE+STOP_REAR)
                if abs(end[1])>lateral_limit or not rear_clear(hits,RETREAT_DISTANCE):
                    raise ValueError('retreat_blocked')
                self.anchor=pos.copy(); self.yaw=heading; self.since=now
                self.phase='reverse'; self.stable=0
                return ZERO.copy(),'hold_retreat_ready'
            if norm(pos-self.anchor)>.19 or abs(heading-self.yaw)>.06 or not rear_clear(hits,0.):
                raise ValueError('retreat_settle_motion_or_clearance')
            if self.stable<3:
                return ZERO.copy(),'hold_retreat_settle'
            self.phase=None;self.samples.clear();self.last_anchor=pos.copy()
            return ZERO.copy(),'hold_retreat_complete'
        if not fresh:
            raise ValueError('retreat_stale_motion')
        d=pos-self.anchor
        along=float(-d@unit(self.yaw)); cross=float(d@unit(self.yaw+math.pi/2))
        if (along<-.015 or along>.18 or abs(cross)>.025 or abs(heading-self.yaw)>.055
                or abs(gyro)>.08 or abs(wz)>.08 or norm(v)>.085):
            raise ValueError('retreat_motion_mismatch')
        if now-self.since>=4. or (now-self.since>1.25 and along<.025):
            raise ValueError('retreat_motion_unverified')
        remaining=min(RETREAT_DISTANCE,max(0.,RETREAT_DISTANCE-along))
        if not rear_clear(hits,remaining) or abs((pos-unit(heading)*(remaining+STOP_REAR))[1])>lateral_limit:
            raise ValueError('retreat_blocked')
        if along>=RETREAT_DISTANCE-.015:
            self.phase='settle'; self.since=now; self.stable=0
            return ZERO.copy(),'hold_retreat_settle'
        speed=min(MAX_REVERSE,.03 if now-self.since<.25 else MAX_REVERSE)
        return np.array([-speed,0.,0.]),'tracking'
