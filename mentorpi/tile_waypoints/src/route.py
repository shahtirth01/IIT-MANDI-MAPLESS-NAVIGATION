"""Planar A-VSGP, feasible angular sectors and intermittent NMPC."""
from types import SimpleNamespace
import numpy as np
import lab_limits
from scipy.spatial import cKDTree
from planner import (AVSGP, DT, LIMIT, N_C, R_OC, ZERO, norm, rotation,
                     segment_clearance, threadpool_limits, unit)
from lab_limits import MAX_HEADING, HARD_HEADING, MAX_TURN_RATE
from nmpc import SAFE, RESERVE, RECOVERY_RESERVE, COMPACT_RESERVE, NORMAL_SAFE, RATE, feasible, optimize, wrap, goal_funnel
from escape import coverage_gaps
from visibility import Visibility



GOAL_CLEARANCE_M=0.150  # Endpoint check only. Motion constraints are independent.
DIRECT_LOOKAHEAD_M=1.20

def heading_after(heading,q):
    # Heading the robot must hold to drive toward body-frame point(s) q.
    # RELAXED: unwrapped, so the rotation never passes through the forbidden
    # zone beyond the heading limit (a wrapped angle hides a +180 deg crossing).
    a=heading+np.arctan2(q[...,1],q[...,0])
    return a if lab_limits.RELAXED else wrap(a)

def direct_target(tree, vis, goal, heading, reserve=RESERVE):
    # A distant final goal need not be visible in one local scan.
    # Use a bounded point along the same bearing, without shifting the goal.
    # The complete local connection must clear the existing reserve and
    # visibility gates; every actual motion still passes NMPC swept checks.
    distance=float(norm(goal))
    q=goal.copy() if distance<=R_OC else goal*(DIRECT_LOOKAHEAD_M/distance)
    if (abs(heading_after(heading,q))<=(MAX_HEADING if lab_limits.RELAXED else HARD_HEADING)
            and segment_clearance(tree,ZERO[:2],q)>=reserve and vis.segment(q[None])[0]):
        return q
    return None

def direct_available(tree, vis, goal, heading, reserve=RESERVE):
    return direct_target(tree,vis,goal,heading,reserve) is not None


CORRIDOR_WEIGHT=1.0
CORRIDOR_MIN_WIDTH=.02  # m of usable centre-line band

def corridor_bands(world_hits,pos,remaining,reserve):
    """Lateral centre-line bands [lo,hi] (world y) that a straight forward
    pass could use: >= reserve from every observed return in the lane ahead
    and inside the lateral limit. Empty list if none exists, or if nothing
    constrains the lane (then there is nothing to rank)."""
    lim=lab_limits.LATERAL_LIMIT
    rel=world_hits-pos
    sel=((world_hits[:,0]>pos[0]+.12)&(world_hits[:,0]<pos[0]+remaining+.05)
         &(norm(rel,axis=1)<=R_OC)&(abs(world_hits[:,1])<lim+reserve))
    ys=np.sort(world_hits[sel,1])
    if len(ys)<4:
        return np.zeros((0,2))
    lo_edges=ys-reserve
    hi_edges=ys+reserve
    bands=[];cursor=-lim
    for a,b in zip(lo_edges,hi_edges):
        if a>cursor and min(a,lim)-cursor>=CORRIDOR_MIN_WIDTH:
            bands.append((cursor,min(a,lim)))
        cursor=max(cursor,b)
        if cursor>=lim:
            break
    if cursor<lim and lim-cursor>=CORRIDOR_MIN_WIDTH:
        bands.append((cursor,lim))
    return np.array(bands).reshape(-1,2)


def select(tree, vis, gp, goal, previous, heading, pos, info, *, exclude=None, preferred_side=0, reserve=RESERVE):
    """Paper III.B. Angles and candidate coordinates are body relative."""
    direct = segment_clearance(tree,ZERO[:2],goal)
    info['direct_m'] = float(direct)
    if exclude is None:
        q=direct_target(tree,vis,goal,heading,reserve)
        if q is not None:
            info['direct_local_m']=float(norm(q))
            return q
    # The true objective is the existing 4 cm goal disk, not exact center
    # coincidence. Near it, a forward-only robot can sometimes reach a point
    # inside the disk even when the center bearing is outside the yaw limit.
    # The main goal is never moved and the original goal check remains.
    remaining=float((rotation(heading)@goal)[0])
    if exclude is None and norm(goal)<.20:
        near=goal+.028*unit(np.arange(24)*np.pi/12)
        world=near@rotation(heading).T+pos
        clear=segment_clearance(tree,ZERO[:2],near)>=reserve
        valid=(clear&vis.segment(near)&(abs(np.arctan2(world[:,1]-pos[1],world[:,0]-pos[0]))<=HARD_HEADING)
               &(abs(world[:,1])<=lab_limits.LATERAL_LIMIT)&goal_funnel(near,heading,pos[1],remaining))
        if valid.any():
            score=norm(near,axis=1)+.03*abs(np.arctan2(near[:,1],near[:,0]))
            score[~valid]=np.inf
            info['goal_region_capture']=True
            return near[score.argmin()]
    # Sample contiguous spans of the uncertainty-adjusted angular profile.
    theta = np.deg2rad(np.arange(-150.,151.,2.))
    rays = unit(theta)
    mu,var = gp.predict(gp.features(rays))
    free = np.clip(R_OC-mu-1.5*np.sqrt(var),0.,R_OC)
    def sectors(lengths):
        candidates,spans=[],[]
        for length in lengths:
            good=free>=length+(NORMAL_SAFE if reserve>=RECOVERY_RESERVE else SAFE)
            edges=np.flatnonzero(np.diff(np.r_[False,good,False]))
            for l,h in edges.reshape(-1,2):
                width=length*(theta[h-1]-theta[l])
                count=int(width/(.171+.08))
                if count<1:
                    continue
                spans.append((length,l,h))
                candidates.append(length*rays[(l+h-1)//2])
                bearing=np.arctan2(goal[1],goal[0])
                if theta[l]<=bearing<=theta[h-1]:
                    candidates.append(length*unit(bearing))
                if count>=3:
                    idx=np.rint(np.linspace(l,h-1,2*count+1)[1:-1]).astype(int)
                    candidates.extend(length*rays[idx])
        return candidates,spans

    def evaluate(points):
        clearance=segment_clearance(tree,ZERO[:2],points)
        world=points@rotation(heading).T+pos
        visible=vis.segment(points)
        clear=clearance>=reserve
        lateral=abs(world[:,1])<=lab_limits.LATERAL_LIMIT
        facing=abs(np.arctan2(world[:,1]-pos[1],world[:,0]-pos[0]))<=HARD_HEADING
        if lab_limits.RELAXED:
            facing&=abs(heading_after(heading,points))<=MAX_HEADING
        valid=visible&clear&lateral&facing&goal_funnel(points,heading,pos[1],remaining)
        if exclude is not None:
            valid &= norm(points-exclude,axis=1)>.14
        before=valid.copy()
        for q in info.get('avoid_recent',()):
            valid &= norm(world-q,axis=1)>.12
        info.setdefault('filter_counts',[]).append(dict(
            points=len(points), geometric=int(before.sum()),
            memory_removed=int(before.sum()-valid.sum()),
            without_lateral=int((visible&clear&facing&goal_funnel(points,heading,pos[1],remaining)).sum())))
        counts=[len(points)]+[int(m.sum()) for m in (visible,clear,lateral,facing,valid)]
        return valid,clearance,counts

    lengths=(.68,.46,.32,.20,.12) if remaining<.70 else (.68,.46,.32)
    candidates,spans=sectors(lengths)
    counts=[0]*6
    expanded=[0]*6
    if candidates:
        pts=np.array(candidates)
        valid,clearance,counts=evaluate(pts)
    else:
        valid=np.zeros(0,dtype=bool)
    if not valid.any() and spans:
        pts=np.concatenate([length*rays[l:h] for length,l,h in spans])
        valid,clearance,expanded=evaluate(pts)
        info['sector_search']={'sparse':counts,'dense':expanded}
    if not valid.any():
        # Search shorter distances only after normal candidates are exhausted.
        # Preserve the paper's GP span/width gate and all raw segment checks.
        short_lengths=tuple(length for length in (.26,.20,.16,.12) if length not in lengths)
        _,short_spans=sectors(short_lengths)
        short=[0]*6
        if short_spans:
            pts=np.concatenate([length*rays[l:h] for length,l,h in short_spans])
            valid,clearance,short=evaluate(pts)
        info['sector_search']={'sparse':counts,'dense':expanded,'short':short}
        if valid.any():
            info['short_subgoal']=True
        else:
            # GP confidence can lag rotating or changing geometry. Only
            # fallback to *observed* raw sectors, never fill an unobserved ray.
            angles=np.arctan2(tree.data[:,1],tree.data[:,0])
            ranges=norm(tree.data,axis=1)
            near=abs(wrap(theta[:,None]-angles[None,:]))<=np.deg2rad(2.5)
            free=np.where(near.sum(axis=1)>=2,
                np.min(np.where(near,ranges[None,:],np.inf),axis=1),0.)
            free=np.minimum(free,R_OC)
            _,raw_spans=sectors((.68,.46,.32,.26,.20,.16,.12))
            if not raw_spans:
                info['sector_search']['raw']=[0]*6
                return None
            pts=np.concatenate([length*rays[l:h] for length,l,h in raw_spans])
            valid,clearance,raw=evaluate(pts)
            info['sector_search']['raw']=raw
            if not valid.any():
                return None
            info['raw_sector_fallback']=True
    # Alternate selection excludes targets close to a rejected first choice.
    # Eq. 8 clearance term only. Magnitude of bearing error avoids a sign bias.
    terrain=((NORMAL_SAFE if reserve>=RECOVERY_RESERVE else SAFE)/(clearance+1.e-6))**2
    distance=norm(pts-goal,axis=1)
    direction=abs(np.arctan2(pts[:,1],pts[:,0]))
    switch=norm(pts-previous,axis=1) if previous is not None else np.zeros(len(pts))
    costs=np.column_stack([terrain,distance,direction,switch])
    score=costs@np.array([.28,1.,.08,.56])
    # Still refresh candidate position and distance as the robot moves.
    # A geometrically eligible previous target provides side commitment,
    # not an unconditional waypoint lock. Overrides remain possible.
    if previous is not None and norm(previous)>.08:
        prev_world=rotation(heading)@previous
        deltas=pts@rotation(heading).T
        valid_previous=(segment_clearance(tree,ZERO[:2],previous)>=reserve
                        and vis.segment(previous[None])[0]
                        and abs(pos[1]+prev_world[1])<=lab_limits.LATERAL_LIMIT
                        and abs(np.arctan2(prev_world[1],prev_world[0]))<=HARD_HEADING
                        and goal_funnel(previous[None],heading,pos[1],remaining)[0])
        if valid_previous and abs(prev_world[1])>=.15:
            opposite=(deltas[:,1]*np.sign(prev_world[1])<-.15)
            score+=.45*opposite
            info['side_hysteresis']=bool(opposite.any())

    # A forward-only detour cannot pass an observed outer-side obstacle
    # if its clearance reserve would exceed the signed lateral envelope.
    # Advisory cost only: do not infer free unseen space or relax any gate.
    world_hits=tree.data@rotation(heading).T+pos
    ahead=(world_hits[:,0]>pos[0]+.35)&(world_hits[:,0]<pos[0]+remaining+.05)
    world_pts=pts@rotation(heading).T+pos
    outer=(abs(world_hits[:,1])>lab_limits.LATERAL_LIMIT-RESERVE)&(abs(world_hits[:,1])<lab_limits.LATERAL_LIMIT+RESERVE)
    # Require multiple supporting returns, rather than a single noisy beam.
    left=int(np.sum(ahead&outer&(world_hits[:,1]>0)))
    right=int(np.sum(ahead&outer&(world_hits[:,1]<0)))
    # Through-gap corridor (engineering ranking term, not a paper component).
    # If the observed returns ahead leave a lateral band that the robot can
    # drive straight through (every return >= reserve from the band centre,
    # inside the lateral limit), rank candidates by how close they point to
    # that band. This replaces the outer-side / second-cluster advisories,
    # which treated an obstacle at the far side of a passable gap as a reason
    # to avoid the gap. Ranking only: occluded space never certifies a path,
    # and every candidate still passes the raw clearance and visibility gates.
    bands=corridor_bands(world_hits,pos,remaining,reserve)
    if len(bands):
        # Only when the observations leave usable corridors on ONE side of the
        # robot is the side choice forced; with corridors on both sides the
        # original scoring (and its late detour) is kept unchanged.
        centre=.5*(bands[:,0]+bands[:,1])-pos[1]
        if (centre>.05).any() and (centre<-.05).any():
            bands=bands[:0]
    if len(bands):
        cy=world_pts[:,1]
        gap_to_band=np.min(np.maximum(0.,np.maximum(bands[:,0][None,:]-cy[:,None],cy[:,None]-bands[:,1][None,:])),axis=1)
        score+=CORRIDOR_WEIGHT*np.clip(gap_to_band/.45,0.,1.)
        info['corridor_bands']=[[round(float(a),3),round(float(b),3)] for a,b in bands]
        left=right=0
    if (left>=4)!=(right>=4):
        side=1. if left>=4 else -1.
        risk=np.clip(side*world_pts[:,1]/.45,0.,1.)
        score+=.60*risk
        info['outer_side_advisory']='left' if left>=4 else 'right'
    # Score the remaining width beside a second observed cluster.
    # Only the ranking changes. Occluded space never certifies a path.
    lane=world_hits[(abs(world_hits[:,1])<lab_limits.LATERAL_LIMIT+reserve)&
                    (world_hits[:,0]>pos[0]+.12)&
                    (world_hits[:,0]<pos[0]+remaining)]
    if len(lane)>=8 and not len(bands):
        split=lane[:,0].min()+.40
        far=lane[lane[:,0]>split]
        if len(far)>=4 and np.sum(lane[:,0]<split-.20)>=4:
            lo,hi=np.percentile(far[:,1],[5,95])
            bias=np.clip((hi+lo)*2.5,-1.,1.)
            score+=.5*bias*np.clip(world_pts[:,1]/.45,-1.,1.)
            info['second_bias']=round(float(bias),3)
    if preferred_side and (exclude is None or lab_limits.RELAXED):
        lateral_delta=(pts@rotation(heading).T)[:,1]
        if lab_limits.RELAXED:
            opposite=lateral_delta*preferred_side<-.06
            same=~opposite
        else:
            opposite=lateral_delta*preferred_side<-.15
            same=lateral_delta*preferred_side>.10
        if np.any(valid&same) and np.any(valid&opposite):
            score+=(1.5 if lab_limits.RELAXED else .9)*opposite
            info['side_commitment']=int(preferred_side)
    score[~valid]=np.inf
    k=score.argmin()
    info.update(candidates=int(valid.sum()),terms=costs[k].tolist())
    return pts[k]


def eligible_target(tree,vis,target,heading,pos,remaining,reserve=RESERVE):
    if target is None or norm(target)<=.08:
        return False
    delta=rotation(heading)@target
    return bool(segment_clearance(tree,ZERO[:2],target)>=reserve
                and vis.segment(target[None])[0] and abs(pos[1]+delta[1])<=lab_limits.LATERAL_LIMIT
                and abs(np.arctan2(delta[1],delta[0]))<=HARD_HEADING
                and goal_funnel(target[None],heading,pos[1],remaining)[0])


def stationary_solution(solution):
    return solution is not None and not np.any(np.abs(solution)>1.e-6)


class Route:
    def __init__(self,mode):
        self.threads=threadpool_limits(limits=1,user_api='blas')
        self.gp=AVSGP()
        self.goal=np.array([1.2,0.])
        self.escape=SimpleNamespace(mode='ready',sides='-')
        self.diagnostics={}
        self.coverage_history=[]
        self.failed=[]
        self.rng=np.random.default_rng(74)
        self.solves=self.reused=self.subgoal_switches=self.hold_resets=0
        self.motors_enabled=True
        self.yaw_cap=MAX_TURN_RATE
        self.target=self.plan=self.spin=None
        self.last=ZERO.copy()
        self.last_time=None
        self.direct_open=None
        self.invalidations=0
        self.geometry_refreshes=0
        self.last_invalidation_time=None
        self.last_invalidation_reason=None
        self.transition_hint=None
        self.transition_since=None
        self.transition_stable=0
        self.transition_last_scan=None
        self.transition_used=False
        self.transition_count=0
        self.transition_anchor=None
        self.transition_at_anchor=0
        self.transition_settle_pos=None
        self.target_selected_at=None
        self.side_anchor=None
        self.preferred_side=0
        self.recovery_solve=False
        self.recovery_until=None
        self.recovery_reserve=RECOVERY_RESERVE
        self.stagnation_pos=None
        self.stagnation_time=None

    def stop(self,reason):
        self.last=ZERO.copy()
        self.plan=self.spin=None
        self.transition_hint=None
        self.hold_resets+=1
        return self.last.copy(),reason

    def step(self,pos,hits,active=True,measured=None,scan_time=None,heading=0.,gyro_rate=0.):
        info=self.diagnostics={}
        if not np.isfinite(heading) or abs(heading)>HARD_HEADING:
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
            if lab_limits.RELAXED:
                if scan_time-t>=1.5:
                    self.spin=None
            else:
                if progress<-.025:
                    return self.stop('opposite_yaw')
                if scan_time-t>=1.5:
                    if progress<.035:
                        return self.stop('yaw_unverified')
                    self.spin=None
        R=rotation(heading)
        goal=(self.goal-pos)@R
        remaining=float(self.goal[0]-pos[0])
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
        # Raw observations always outrank the GP and a previously chosen goal.
        recovery_attempt=self.recovery_solve
        self.recovery_solve=False
        # RESERVE is a lookahead cushion, not SAFE. At a measured range
        # near its boundary a fixed segment-from-origin filter rejects ALL
        # targets (even those pointing away). Adapt only the cushion, never
        # the raw SAFE or speed-dependent braking constraint.
        nearest=float(r.min())
        reserve=max(RECOVERY_RESERVE,min(RESERVE,nearest-.006))
        if nearest<RECOVERY_RESERVE and self.recovery_reserve==COMPACT_RESERVE:
            reserve=max(COMPACT_RESERVE,nearest-.006)
        if self.recovery_until is not None and scan_time<self.recovery_until:
            reserve=self.recovery_reserve
        info['nearest_m']=nearest
        info['planning_reserve_m']=reserve
        if recovery_attempt:
            if not lab_limits.RELAXED:
                self.side_anchor=None
                self.preferred_side=0
            self.target_selected_at=None
            self.stagnation_time=scan_time
            self.stagnation_pos=pos.copy()
        old_target=self.target
        previous=None if old_target is None else (old_target-pos)@R
        direct=direct_available(tree,vis,goal,heading,reserve)
        opened=self.direct_open is False and direct
        if direct and self.direct_open is not True and norm(goal)>R_OC:
            print('DIRECT_LOCAL | 1.20 m goal-aligned connection clear',flush=True)
        self.direct_open=bool(direct)
        if direct or (self.side_anchor is not None and norm(pos-self.side_anchor)>=(1.2 if lab_limits.RELAXED else .15)):
            if self.preferred_side:
                print('SIDE_RELEASE | t=%.1f pos=(%.2f,%.2f) was=%s reason=%s travelled=%.2f nearest_m=%.2f'%(
                    scan_time,pos[0],pos[1],'L' if self.preferred_side>0 else 'R',
                    'direct_open' if direct else 'travel>=1.2m',
                    0. if self.side_anchor is None else float(norm(pos-self.side_anchor)),float(nearest)),flush=True)
            self.side_anchor=None
            self.preferred_side=0
        blocked=previous is not None and segment_clearance(tree,ZERO[:2],previous)<reserve
        hidden=previous is not None and not vis.segment(previous[None])[0]
        goal_blocked=tree.query(goal)[0]<GOAL_CLEARANCE_M
        # A far goal (beyond the 2 m GP horizon) is not judged from far-away returns
        # (chairs, desks, people near the goal point). The check applies once it is near.
        if lab_limits.RELAXED and goal_blocked and norm(goal)>R_OC+.5:
            goal_blocked=False
            if not getattr(self,'_far_goal_noted',False):
                self._far_goal_noted=True
                print('GOAL_FAR_RETURN | goal %.2f m away has a scan return within %.3f m of it; continuing, re-checked inside %.1f m'%(norm(goal),float(tree.query(goal)[0]),R_OC+.5),flush=True)
        invalid=bool(blocked or hidden)
        if direct:
            self.failed.clear()
        self.failed=[(t,q) for t,q in self.failed if 0<=scan_time-t<1.5]
        if blocked and not direct:
            self.failed.append((scan_time,old_target.copy()))
        info['avoid_recent']=[q.tolist() for _,q in self.failed[-4:]]
        if invalid:
            self.last_invalidation_time=scan_time
            self.last_invalidation_reason='target_blocked' if blocked else 'target_unobserved'
            self.transition_hint=None
            self.invalidations+=1
            self.target=self.plan=None
            previous=None  # no switch-cost attraction to unsafe subgoal
        if opened:
            self.transition_hint=None
            self.plan=None  # a clear main-goal connection wins immediately
        # A sudden intrusion inside the *previous command's* stopping corridor
        # cannot safely be resolved by just planning a different future input.
        # Latch a stop rather than automatically restarting in that case.
        speed=max(float(self.last[0]),float(measured[0]) if measured is not None else 0.)
        if active and speed>0:
            brake=speed*(.55+speed/.8)
            # Include a conservative lateral curvature allowance for the old turn.
            drift=brake*max(abs(self.last[2]),abs(gyro_rate))*(.55+speed/.4)
            if segment_clearance(tree,ZERO[:2],np.array([brake,0.]))<SAFE+drift:
                info['replan_reason']='braking_intrusion'
                return self.stop('braking_intrusion')
        if abs(heading)>MAX_HEADING:
            info['heading_recovery_deg']=round(float(np.degrees(heading)),3)
            if (self.last[0]>.001 or self.last[2]*heading>1.e-5
                    or (active and (gyro_rate*heading>.035*abs(heading)
                    or (measured is not None and norm(measured)>.025)))):
                info['replan_reason']='heading_settle'
                return self.stop('heading_settle')
            # Never continue an old plan chosen within the nominal envelope.
            self.plan=None
            self.transition_hint=None
        if active and self.motors_enabled and self.transition_since is None:
            if self.stagnation_pos is None or norm(pos-self.stagnation_pos)>=.08:
                self.stagnation_pos=pos.copy();self.stagnation_time=scan_time
            elif scan_time-self.stagnation_time>=8.:
                info['replan_reason']='translation_stagnation'
                return self.stop('no_progress')
        if self.transition_since is not None and scan_time-self.transition_since>=1.0:
            return self.stop('turn_transition_timeout')
        force=bool(blocked or opened or goal_blocked and not getattr(self,'goal_blocked',False))
        self.goal_blocked=bool(goal_blocked)
        if force:self.geometry_refreshes+=1
        changed=self.gp.observe(hits/r[:,None],r,scan_time,force=force)
        info.update(updated=changed,local_kl=self.gp.local_kl,gp_update_reason=self.gp.update_reason,
                    target_invalidated=invalid,goal_blocked=bool(goal_blocked),direct_open=bool(direct))
        if blocked:info['replan_reason']='target_blocked'
        elif hidden:info['replan_reason']='target_unobserved'
        elif opened:info['replan_reason']='direct_reopened'
        elif self.gp.update_reason=='local_kl':info['replan_reason']='local_kl'
        if goal_blocked:
            if not getattr(self,'_gb_printed',False):
                self._gb_printed=True
                print('GOAL_BLOCKED | goal %.2f m away is %.3f m from nearest scan point, needs >= %.3f m | move goal or boxes'%(norm(goal),float(tree.query(goal)[0]),GOAL_CLEARANCE_M),flush=True)
            self.target=self.plan=None
            info['replan_reason']='goal_blocked'
            return self.stop('goal_clearance')
        if self.transition_since is not None:
            # A bounded crossover pause must wait for three
            # distinct fresh settled samples; do not consume the old plan.
            fresh=self.transition_last_scan is None or scan_time>self.transition_last_scan
            if fresh:
                self.transition_last_scan=scan_time
                stationary=(self.transition_settle_pos is not None
                            and norm(pos-self.transition_settle_pos)<=.008)
                self.transition_settle_pos=pos.copy()
                settled=(measured is not None and norm(measured)<=.025
                         and abs(gyro_rate)<=.08 and stationary)
                self.transition_stable=self.transition_stable+1 if settled else 0
            info['transition_stable']=self.transition_stable
            info['replan_reason']='turn_transition_wait'
            if self.transition_stable<3:
                return self.stop('turn_transition')
            self.transition_since=None
            self.transition_last_scan=None
            self.target=self.plan=None
            previous=None
            info['replan_reason']='turn_transition_resume'
        target=previous
        # Every scan revalidates residual motion even when average KL is low.
        valid_plan=(not changed and not opened and self.plan is not None and len(self.plan)>0 and target is not None
                    and norm(target)>.08 and not invalid
                    and feasible(tree,vis,self.plan[None],heading,pos[1],target,remaining,require_progress=False,reserve=reserve)[0][0])
        reuse=(not changed and not opened and valid_plan
               and abs(scan_time-self.last_time-DT)<.045)
        if not changed and not opened and not valid_plan and self.plan is not None and len(self.plan)>0:
            info.setdefault('replan_reason','cached_plan_invalid')
        if reuse:
            self.reused+=1
            info['control']='reuse'
        else:
            # A short dwell prevents scan-to-scan left/right flipping, while
            # raw invalidation and main-goal reopening always override it.
            dwell=(not direct and not invalid and not recovery_attempt
                   and self.target_selected_at is not None
                   and scan_time-self.target_selected_at<.20
                   and eligible_target(tree,vis,target,heading,pos,remaining,reserve))
            if dwell:
                info['target_dwell']=True
            else:
                target=select(tree,vis,self.gp,goal,target,heading,pos,info,
                              preferred_side=self.preferred_side,reserve=reserve)
            def solve(tree,vis,q,*args,**kwargs):
                audit={'target':(pos+R@q).round(3).tolist()}
                info.setdefault('shooting',[]).append(audit)
                plan=optimize(tree,vis,q,*args,audit=audit,turn_cap=self.yaw_cap,**kwargs)
                if not direct and (plan is None or stationary_solution(plan)):
                    self.failed.append((scan_time,pos+R@q))
                    self.failed=self.failed[-4:]
                    info['avoid_recent']=[pt.tolist() for _,pt in self.failed]
                return plan
            solution=None
            if target is not None:
                self.solves+=1
                if recovery_attempt:
                    solution=solve(tree,vis,target,self.last[[0,2]],heading,pos[1],self.rng,remaining,
                                      recovery=True,reserve=reserve)
                else:
                    solution=solve(tree,vis,target,self.last[[0,2]],heading,pos[1],self.rng,remaining,reserve=reserve)
                if solution is None or stationary_solution(solution):
                    alternative=select(tree,vis,self.gp,goal,None,heading,pos,info,exclude=target,preferred_side=(self.preferred_side if lab_limits.RELAXED else 0),reserve=reserve)
                    if alternative is not None and norm(alternative-target)>.14:
                        self.solves+=1
                        alternate=solve(tree,vis,alternative,self.last[[0,2]],heading,pos[1],self.rng,remaining,
                                           reserve=reserve)
                        if alternate is not None and not stationary_solution(alternate):
                            target,solution=alternative,alternate
                            info['replan_reason']='alternate_subgoal_control'
            # A temporary planning reserve is not a collision threshold.
            # Only a settled retry can use it, and every predicted sample
            # still obeys SAFE+brake, visibility, all velocity and corridor limits.
            failure='no_feasible_subgoal' if target is None else 'no_feasible_control' if solution is None else 'no_progress'
            if recovery_attempt and (solution is None or stationary_solution(solution)):
                fallback=select(tree,vis,self.gp,goal,None,heading,pos,info,preferred_side=(self.preferred_side if lab_limits.RELAXED else 0),reserve=RECOVERY_RESERVE)
                if fallback is not None:
                    self.solves+=1
                    rescued=solve(tree,vis,fallback,self.last[[0,2]],heading,pos[1],self.rng,remaining,
                                     recovery=True,reserve=RECOVERY_RESERVE,require_progress=False)
                    if rescued is not None and not stationary_solution(rescued):
                        target,solution=fallback,rescued
                        reserve=RECOVERY_RESERVE
                        self.recovery_until=scan_time+.8
                        self.recovery_reserve=RECOVERY_RESERVE
                        info['planning_reserve_m']=reserve
                        info['replan_reason']='settled_safe_recovery'
            if recovery_attempt and (target is None or solution is None or stationary_solution(solution)):
                narrow=select(tree,vis,self.gp,goal,None,heading,pos,info,preferred_side=(self.preferred_side if lab_limits.RELAXED else 0),reserve=COMPACT_RESERVE)
                if narrow is not None:
                    self.solves+=1
                    trial=solve(tree,vis,narrow,self.last[[0,2]],heading,pos[1],self.rng,remaining,
                                recovery=True,reserve=COMPACT_RESERVE,require_progress=False)
                    if trial is not None and not stationary_solution(trial):
                        target,solution=narrow,trial
                        reserve=COMPACT_RESERVE
                        self.recovery_reserve=reserve
                        self.recovery_until=scan_time+1.5
                        info['planning_reserve_m']=reserve
                        info['replan_reason']='compact_clearance'
            # A settled retry can reconsider a failed region only after
            # every normal/short/raw alternative has been exhausted.
            if recovery_attempt and target is None and info['avoid_recent']:
                info['excluded_history']=info.pop('avoid_recent')
                q=select(tree,vis,self.gp,goal,None,heading,pos,info,preferred_side=(self.preferred_side if lab_limits.RELAXED else 0),reserve=reserve)
                if q is not None:
                    self.solves+=1
                    trial=solve(tree,vis,q,self.last[[0,2]],heading,pos[1],self.rng,
                                remaining,recovery=True,reserve=reserve)
                    if trial is not None and not stationary_solution(trial):
                        target,solution=q,trial
                        info['replan_reason']='revalidated_region'
            if target is None or solution is None:
                self.target=None
                return self.stop(failure)
            new=pos+R@target
            if old_target is not None and norm(new-old_target)>.12:
                self.subgoal_switches+=1
            if old_target is None or norm(new-old_target)>.12 or self.target_selected_at is None:
                self.target_selected_at=scan_time
            self.target=new
            lateral_delta=new[1]-pos[1]
            side_now=int(np.sign(lateral_delta)) if abs(lateral_delta)>.15 else 0
            side_prev=getattr(self,'_logged_side',0)
            if side_now and side_prev and side_now!=side_prev:
                self.side_switches=getattr(self,'side_switches',0)+1
                # passed: no return still AHEAD (body x>0.10 m, within 0.7 m) on the side being
                # left behind, i.e. the obstacle end was reached before the switch.
                body=tree.data
                still=(body[:,0]>.10)&(body[:,1]*side_prev<-.02)&(norm(body,axis=1)<.7)
                print('SIDE_SWITCH #%d | t=%.1f pos=(%.2f,%.2f) %s->%s passed=%s reason=%s commit=%s nearest_m=%.2f reserve=%.3f invalid=%s direct=%s bands=%s failed=%d'%(
                    self.side_switches,scan_time,pos[0],pos[1],'L' if side_prev>0 else 'R','L' if side_now>0 else 'R',
                    not bool(still.any()),info.get('replan_reason'),self.preferred_side,float(nearest),float(reserve),
                    info.get('replan_reason') in ('target_blocked','target_unobserved'),bool(direct),
                    info.get('corridor_bands'),len(self.failed)),flush=True)
            if side_now:
                self._logged_side=side_now
            if not direct and self.side_anchor is None and abs(lateral_delta)>.15:
                self.side_anchor=pos.copy()
                self.preferred_side=int(np.sign(lateral_delta))
            # Bound open-loop execution to Nc samples (Section IV).
            self.plan=solution[:N_C]
            # One extra predicted sample is diagnostic evidence only, not
            # part of the executable cached (Nc) controls.
            self.transition_hint=solution[N_C].copy() if len(solution)>N_C else None
            info['control']='solve'
        info['subgoal']=self.target.round(3).tolist()
        info['invalidations']=self.invalidations
        info['geometry_refreshes']=self.geometry_refreshes
        v,w=self.plan[0]
        self.plan=self.plan[1:]
        # One zero command can be a genuine slew-limit crossover rather than
        # a stationary optimum. The fresh target and next predicted yaw must
        # both explicitly oppose the old turn; raw/visibility invalidation
        # is diagnostic only. At the end of the Nc cache, a diagnostic-only lookahead
        # from the same solve may prove the crossing; revalidate that two-step
        # sequence with the CURRENT scan and never execute the lookahead.
        old_w=float(self.last[2])
        if active and self.motors_enabled and v<1.e-6 and abs(w)<1.e-6:
            following=self.plan[0] if len(self.plan)>0 else self.transition_hint
            recent=(self.last_invalidation_time is not None and
                    0<=scan_time-self.last_invalidation_time<=1.5)
            opposing_target=old_w*np.arctan2(target[1],target[0])<-.005
            opposing_next=(following is not None and following[1]*old_w< -1.e-6
                           and np.all(abs(following)<=RATE+1.e-8))
            has_reserve=tree.query([0.,0.])[0]>=reserve
            if self.transition_anchor is not None and norm(pos-self.transition_anchor)>=.15:
                self.transition_at_anchor=0
                self.transition_anchor=None
            available=(self.transition_count<4 and self.transition_at_anchor<2)
            checks=dict(budget_available=available,slew_zero=1.e-5<abs(old_w)<=.050001,
                        opposing_target=bool(opposing_target),opposing_next=bool(opposing_next),
                        reserve=bool(has_reserve))
            checks['fresh_pair_feasible']=bool(following is not None and
                feasible(tree,vis,np.array([[[v,w],following]]),heading,pos[1],target,remaining,require_progress=False,reserve=reserve)[0][0])
            info['transition_checks']={**checks,'recent_invalidation':bool(recent)}
            print('TURN_TRANSITION_CHECK',self.last_invalidation_reason,
                  'control',info['control'],'eligible',info['transition_checks'],flush=True)
            if all(checks.values()):
                self.transition_used=True
                self.transition_count+=1
                self.transition_at_anchor+=1
                if self.transition_anchor is None:
                    self.transition_anchor=pos.copy()
                self.transition_settle_pos=pos.copy()
                self.transition_since=scan_time
                self.transition_stable=0
                self.transition_last_scan=scan_time
                info['replan_reason']='turn_transition_zero'
                return self.stop('turn_transition')
        # Do not arm a fresh direction check while the chassis is still
        # rotating the other way. Stop and use the existing settled replan.
        if active and self.motors_enabled and abs(w)>=.05 and (
                w*gyro_rate<0 and abs(gyro_rate)>.08 or w*self.last[2]<0):
            info['replan_reason']='yaw_direction_settle'
            return self.stop('heading_settle')
        return self.dispatch(v,w,gap,hits,scan_time,heading,tree,info)

    def dispatch(self,v,w,gap,hits,scan_time,heading,tree,info):
        if abs(w)>self.yaw_cap+1.e-9:
            return self.stop('yaw_regulation_command_limit')
        if abs(w)>1e-6 and gap>np.deg2rad(20):
            info['blocked_turn']=(float(v),float(w))
            return self.stop('turn_gap')
        if v>0:
            end=np.array([v*(.55+v/.8),0.])
            gaps=coverage_gaps(hits,0.,SAFE+norm(end),end=end)
            if gaps is None or gaps:
                if gaps:
                    info['blocked_forward_m']=float(end[0])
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
