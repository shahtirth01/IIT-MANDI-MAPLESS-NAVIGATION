"""Offline reconstruction of the reported zero-crossing, not raw sensor replay."""
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'stage2b_reversal'/'MentorPiStage2BReversal.pyz'))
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
    p.last_block_time=.4 if recent else None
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
