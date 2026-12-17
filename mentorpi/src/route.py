"""Planar A-VSGP, feasible angular sectors and intermittent NMPC."""
from types import SimpleNamespace
import numpy as np
from scipy.spatial import cKDTree
from planner import (AVSGP, DT, LIMIT, N_C, R_OC, ZERO, norm, rotation,
                     segment_clearance, threadpool_limits, unit)
from lab_limits import MAX_HEADING
from nmpc import SAFE, RESERVE, feasible, optimize, wrap
from escape import coverage_gaps
from visibility import Visibility



def select(tree, vis, gp, goal, previous, heading, pos, info):
    """Paper III.B. Angles and candidate coordinates are body relative."""
    direct = segment_clearance(tree,ZERO[:2],goal)
    info['direct_m'] = float(direct)
    if abs(wrap(heading+np.arctan2(goal[1],goal[0])))<=MAX_HEADING and direct>=RESERVE and norm(goal)<=R_OC and vis.segment(goal[None])[0]:
        return goal.copy()
    # Sample contiguous spans of the uncertainty-adjusted angular profile.
    theta = np.deg2rad(np.arange(-150.,151.,2.))
    rays = unit(theta)
    mu,var = gp.predict(gp.features(rays))
    free = np.clip(R_OC-mu-1.5*np.sqrt(var),0.,R_OC)
    candidates = []
    spans=[]
    for length in (.68,.46,.32):
        good = free>=length+SAFE
        edges = np.flatnonzero(np.diff(np.r_[False,good,False]))
        for l,h in edges.reshape(-1,2):
            width = length*(theta[h-1]-theta[l])
            count = int(width/(.171+.08))
            if count<1:
                continue
            spans.append((length,l,h))
            mid=(l+h-1)//2
            candidates.append(length*rays[mid])
            # Include the goal bearing within any verified interval. This
            # avoids a discretization bias against short straight advances.
            bearing=np.arctan2(goal[1],goal[0])
            if theta[l]<=bearing<=theta[h-1]:
                candidates.append(length*unit(bearing))
            if count>=3:
                idx=np.rint(np.linspace(l,h-1,2*count+1)[1:-1]).astype(int)
                candidates.extend(length*rays[idx])
    def evaluate(points):
        clearance=segment_clearance(tree,ZERO[:2],points)
        world=points@rotation(heading).T+pos
        visible=vis.segment(points)
        clear=clearance>=RESERVE
        lateral=abs(world[:,1])<=.65
        facing=abs(np.arctan2(world[:,1]-pos[1],world[:,0]-pos[0]))<=MAX_HEADING
        valid=visible&clear&lateral&facing
        counts=[len(points)]+[int(m.sum()) for m in
                              (visible,clear,lateral,facing,valid)]
        return valid,clearance,counts

    if not candidates:
        info['sector_search']={'reason':'no_qualified_GP_span'}
        return None
    pts=np.array(candidates)
    valid,clearance,counts=evaluate(pts)
    if not valid.any():
        # Only revisit bearings in already-qualified sectors. The same
        # visibility, clearance, lateral and heading checks still apply.
        pts=np.concatenate([length*rays[l:h] for length,l,h in spans])
        valid,clearance,expanded=evaluate(pts)
        info['sector_search']={'sparse':counts,'dense':expanded}
        if not valid.any():
            return None
    # Eq. 8 clearance term only. Magnitude of bearing error avoids a sign bias.
    terrain=(SAFE/(clearance+1.e-6))**2
    distance=norm(pts-goal,axis=1)
    direction=abs(np.arctan2(pts[:,1],pts[:,0]))
    switch=norm(pts-previous,axis=1) if previous is not None else np.zeros(len(pts))
    costs=np.column_stack([terrain,distance,direction,switch])
    score=costs@np.array([.28,1.,.08,.28])
    score[~valid]=np.inf
    k=score.argmin()
    info.update(candidates=int(valid.sum()),terms=costs[k].tolist())
    return pts[k]


class Route:
    def __init__(self,mode):
        self.threads=threadpool_limits(limits=1,user_api='blas')
        self.gp=AVSGP()
        self.goal=np.array([1.2,0.])
        self.escape=SimpleNamespace(mode='ready',sides='-')
        self.diagnostics={}
        self.coverage_history=[]
        self.rng=np.random.default_rng(74)
        self.solves=self.reused=self.subgoal_switches=self.hold_resets=0
        self.motors_enabled=True
        self.target=self.plan=self.spin=None
        self.last=ZERO.copy()
        self.last_time=None

    def stop(self,reason):
        self.last=ZERO.copy()
        self.plan=self.spin=None
        self.hold_resets+=1
        return self.last.copy(),reason

    def step(self,pos,hits,active=True,measured=None,scan_time=None,heading=0.,gyro_rate=0.):
        info=self.diagnostics={}
        if not np.isfinite(heading) or abs(heading)>MAX_HEADING:
            return self.stop('heading_drift')
        if len(hits)<120 or not np.isfinite(hits).all():
            return self.stop('invalid_scan')
        r=norm(hits,axis=1)
        if r.min()<SAFE:
            return self.stop('proximity_hard')
        if measured is not None and abs(measured[1])>.015:
            return self.stop('unexpected_strafe')
        front=r[(hits[:,0]>0)&(abs(hits[:,1])<.21)]
        info['front_m']=float(front.min()) if len(front) else None
        if self.spin is not None and self.motors_enabled:
            t,h,sign=self.spin
            progress=sign*(heading-h)
            if progress<-.025:
                return self.stop('opposite_yaw')
            if scan_time-t>=1.5:
                if progress<.035:
                    return self.stop('yaw_unverified')
                self.spin=None
        R=rotation(heading)
        goal=(self.goal-pos)@R
        if norm(goal)<.040:
            return self.stop('scan_goal_estimate')
        tree=cKDTree(hits)
        vis=Visibility(hits)
        gap=vis.max_gap
        info["gap_bearing_deg"]=round(vis.gap_bearing,2)
        info['largest_gap_deg']=float(np.rad2deg(gap))
        if not vis.check(np.zeros(2),0.):
            return self.stop('unobserved_footprint')
        if hasattr(self,'arc'):
            return self.arc.command(self,pos,heading,tree,vis,scan_time,active)
        if tree.query(goal)[0]<RESERVE:
            return self.stop('goal_clearance')
        changed=self.gp.observe(hits/r[:,None],r,scan_time)
        info['updated']=changed
        target=None if self.target is None else (self.target-pos)@R
        # Every scan revalidates the trajectory even when average KL is low.
        reuse=(not changed and self.plan is not None and len(self.plan)>0
               and abs(scan_time-self.last_time-DT)<.045 and norm(target)>.08
               and vis.segment(target[None])[0] and segment_clearance(tree,ZERO[:2],target)>=RESERVE
               and feasible(tree,vis,self.plan[None],heading,pos[1],target)[0][0])
        if reuse:
            self.reused+=1
            info['control']='reuse'
        else:
            target=select(tree, vis,self.gp,goal,target,heading,pos,info)
            if target is None:
                return self.stop('no_feasible_subgoal')
            new=pos+R@target
            if self.target is not None and norm(new-self.target)>.12:
                self.subgoal_switches+=1
            self.target=new
            self.solves+=1
            solution=optimize(tree,vis,target,self.last[[0,2]],heading,pos[1],self.rng)
            if solution is None:
                return self.stop('no_feasible_control')
            # Bound open-loop execution to Nc samples (Section IV).
            self.plan=solution[:N_C]
            info['control']='solve'
        info['subgoal']=self.target.round(3).tolist()
        v,w=self.plan[0]
        self.plan=self.plan[1:]
        return self.dispatch(v,w,gap,hits,scan_time,heading,tree,info)

    def dispatch(self,v,w,gap,hits,scan_time,heading,tree,info):
        if abs(w)>1e-6 and gap>np.deg2rad(20):
            return self.stop('turn_gap')
        if v>0:
            end=np.array([v*(.55+v/.8),0.])
            gaps=coverage_gaps(hits,0.,SAFE+norm(end),end=end)
            if gaps is None or gaps:
                return self.stop('leading_gap_stop')
        if v<1.e-6 and abs(w)<1.e-6:
            return self.stop('no_progress')
        if abs(w)>=.05 and self.motors_enabled:
            if self.spin is None or self.spin[2]*w<0:
                self.spin=scan_time,heading,np.sign(w)
        else:
            self.spin=None
        self.last_time=scan_time
        self.last=np.array([v,0.,w])
        self.escape.mode='left' if w>.01 else 'right' if w<-.01 else 'forward'
        info['selected_margin_m']=float(tree.query([0.,0.])[0]-LIMIT)
        return self.last.copy(),'tracking'
