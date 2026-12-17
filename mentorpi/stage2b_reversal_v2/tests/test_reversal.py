"""Offline reconstruction of the reported zero-crossing, not raw sensor replay."""
from pathlib import Path
import sys,os
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,os.environ.get('MENTORPI_TEST_ARCHIVE',str(ROOT/'stage2b_reversal_v2'/'MentorPiStage2BReversalV2.pyz')))
sys.path.insert(1,str(ROOT/'stage2b'/'tests'))
import route
from route import Route
from planner import rotation
from scenarios import scan
P=np.array([.292,.086]); H=.8352; G=np.array([.455,-.574]); T=(G-P)@rotation(H)
BOX=[(.678,-.10,.878,.10)]
HITS=scan(P,H,BOX,np.random.default_rng(0))
def setup(recent=True):
    p=Route('route');p.goal=np.array([1.4,0.]);p.target=G.copy();p.last=np.array([0.,0.,.05]);p.last_time=.9
    p.last_invalidation_time=.4 if recent else None;p.last_invalidation_reason='target_blocked' if recent else None
    p.rng=np.random.default_rng(0)
    return p

def step(p,t,gyro=0.,hits=HITS,vel=(0.,0.)):
    with patch.object(route,'select',return_value=T.copy()):
        return p.step(P,hits,active=True,measured=np.array(vel),scan_time=t,heading=H,gyro_rate=gyro)

p=setup(); u,state=step(p,1.,.05)
assert state=='turn_transition' and not u.any() and p.transition_used
assert p.diagnostics['replan_reason']=='turn_transition_zero'
print('verified zero crossing holds instead of terminating')
# Excess rotational motion remains held, not classed as settled.
u,state=step(p,1.1,.14);assert state=='turn_transition' and not u.any() and p.transition_stable==0
for t in (1.2,1.3):
    u,state=step(p,t);assert state=='turn_transition' and not u.any()
u,state=step(p,1.4)
assert state=='tracking' and u[2]<0 and p.diagnostics['replan_reason']=='turn_transition_resume', (u,state,p.diagnostics)
print('three settled scans -> freshly solved opposing command',u)
# No recent raw blockage: original terminal zero remains terminal.
p=setup(False);u,state=step(p,1.)
assert state=='no_progress' and not u.any()
# A recent blockage alone is insufficient: a stationary optimum may not restart.
p=setup();zeros=np.zeros((15,2))
with patch.object(route,'optimize',return_value=zeros):
    u,state=step(p,1.)
assert state=='no_progress' and not u.any()
print('unqualified zero and stationary optimum remain terminal')
# An unsettled transition is terminal at one second.
p=setup(); assert step(p,1.)[1]=='turn_transition'
u,state=step(p,2.01,.15);assert state=='turn_transition_timeout' and not u.any()
# Hard proximity still takes priority during a pause.
p=setup();assert step(p,1.)[1]=='turn_transition'
u,state=step(p,1.1,hits=np.vstack([HITS,[.22,0.]]));assert state=='proximity_hard' and not u.any()
# Exactly one transition per run.
p=setup();p.transition_used=True;u,state=step(p,1.);assert state=='no_progress' and not u.any()
print('timeout, hard proximity and one-transition cap passed')

# The reported multi-box crossover occurred following target_unobserved,
# from a reused input. Reconstruct the estimated pose and target and use
# the same validated rate-limited pair. Cache contains just a zero; the next
# predicted input was beyond Nc and is evidence, never execution permission.
P2=np.array([.232,.038]);H2=.5614;G2=np.array([.371,-.396]);T2=(G2-P2)@rotation(H2)
BOX2=[(.64,-.10,.84,.10),(1.20,.30,1.40,.50)]
HITS2=scan(P2,H2,BOX2,np.random.default_rng(7))
def setup_reuse(hint=True,recent=True):
    p=Route('route');p.goal=np.array([2.,0.]);p.target=G2.copy();p.last=np.array([0.,0.,.05]);p.last_time=.9
    p.last_invalidation_time=.4 if recent else None;p.last_invalidation_reason='target_unobserved' if recent else None
    p.plan=np.zeros((1,2));p.transition_hint=np.array([0.,-.05]) if hint else None;p.gp.threshold=1e6
    ranges=np.linalg.norm(HITS2,axis=1);p.gp.observe(HITS2/ranges[:,None],ranges,.8)
    return p

def second_step(p,t=1.):
    return p.step(P2,HITS2,active=True,measured=np.zeros(2),scan_time=t,heading=H2,gyro_rate=.05)
p=setup_reuse();u,state=second_step(p)
assert state=='turn_transition' and not u.any(), (state,p.diagnostics)
assert p.diagnostics['control']=='reuse' and p.diagnostics['transition_checks']['fresh_pair_feasible']
assert p.transition_hint is None and p.plan is None
print('visibility invalidation + reuse final zero + revalidated hint: bounded zero hold')
p=setup_reuse(hint=False);u,state=second_step(p)
assert state=='no_progress' and not u.any()
p=setup_reuse(recent=False);u,state=second_step(p)
assert state=='no_progress' and not u.any()
print('missing hint or recent invalidation: terminal no_progress preserved')
# A retained lookahead is never sufficient if it fails fresh feasibility.
p=setup_reuse();real_feasible=route.feasible
def reject_pair(tree,vis,u,*args,**kwargs):
    ret=real_feasible(tree,vis,u,*args,**kwargs)
    if u.shape[1]==2:return (np.zeros_like(ret[0],dtype=bool),*ret[1:])
    return ret
with patch.object(route,'feasible',side_effect=reject_pair):
    u,state=second_step(p)
assert state=='no_progress' and not u.any()
assert not p.diagnostics['transition_checks']['fresh_pair_feasible']
print('a diagnostic lookahead rejected by CURRENT scan cannot authorize a pause')
