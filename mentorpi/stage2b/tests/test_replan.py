"""Decision-level tests for local KL and mandatory raw geometry replanning."""
from scenarios import scan, APP, norm, SAFE, RESERVE
from planner import AVSGP, unit
from route import Route
import numpy as np

# A 12-degree sector changes while the rest of the scan does not. The
# mean KL remains below threshold but sector novelty triggers the posterior.
a=np.arange(500)*2*np.pi/500
beams=unit(a)
r=np.full(500,2.5)
gp=AVSGP();gp.threshold=50.;assert gp.observe(beams,r,0.)
r[(a>=np.deg2rad(24))&(a<np.deg2rad(36))]=.65
assert gp.observe(beams,r,.1), (gp.kl,gp.local_kl)
assert gp.kl<gp.threshold and gp.local_kl>gp.threshold and gp.update_reason=='local_kl'
print('local KL refresh with mean below threshold',gp.kl,gp.local_kl)
# Reverse the same coherent residual (obstacle removal). Use a separately
# seeded posterior so no forced-update state from the first test leaks in.
gp2=AVSGP();gp2.threshold=50.;assert gp2.observe(beams,r,0.)
assert gp2.observe(beams,np.full(500,2.5),.1)
assert gp2.kl<gp2.threshold and gp2.local_kl>gp2.threshold and gp2.update_reason=='local_kl'
print('local KL removal refresh with mean below threshold',gp2.kl,gp2.local_kl)


# Suppress all KL triggers. Geometry must still invalidate a cached direct
# target and force a refresh rather than treating update threshold as safety.
rng=np.random.default_rng(1); p=Route('route');p.goal=np.array([1.5,0.]);p.gp.threshold=1e6
p.motors_enabled=False
pos=np.zeros(2);heading=0.
clear=scan(pos,heading,[],rng,0.)
u,state=p.step(pos,clear,scan_time=1.,heading=heading)
assert state=='tracking' and np.allclose(p.target,p.goal)
assert p.plan is not None and len(p.plan)>0
old=p.target.copy(); updates=p.gp.updates
box=scan(pos,heading,[(.72,-.10,.92,.10)],rng,0.)
u,state=p.step(pos,box,active=True,scan_time=1.1,heading=heading)
assert state=='tracking' and p.diagnostics['target_invalidated']
assert p.diagnostics['replan_reason']=='target_blocked' and p.gp.updates==updates+1
assert p.gp.update_reason=='geometry' and p.gp.kl<p.gp.threshold
assert not np.allclose(p.target,old)
print('raw target invalidated with KL suppressed',old,p.target,u)
updates=p.gp.updates
u,state=p.step(pos,clear,scan_time=1.2,heading=heading)
assert state=='tracking' and p.diagnostics['replan_reason']=='direct_reopened'
assert np.allclose(p.target,p.goal) and p.gp.updates==updates+1
print('removal returns to original goal with KL suppressed',p.target)

# The current request's assumed stopping corridor is independent of the
# next optimizer candidate. Latch a protective stop rather than steer past.
p.last=np.array([.20,0.,0.]);p.target=p.goal.copy()
near=scan(pos,heading,[(.34,-.1,.54,.1)],rng,0.)
u,state=p.step(pos,near,active=True,scan_time=1.3,heading=heading,measured=np.array([.20,0.]))
assert state=='braking_intrusion' and not u.any() and p.plan is None
print('braking corridor intrusion stops')

# Goal capture does not move the main goal or widen the 4 cm tolerance.
from nmpc import goal_funnel
assert goal_funnel(np.array([[.01,.015]]),0.,0.,.05)[0]
assert not goal_funnel(np.array([[.08,0.]]),0.,0.,.05)[0]
assert not goal_funnel(np.array([[.05,.30]]),0.,0.,.05)[0]
p=Route('route');p.goal=np.array([2.,0.]);p.motors_enabled=False
pos=np.array([1.993,-.061]);heading=np.deg2rad(76.)
near_goal=scan(pos,heading,[],rng,0.)
u,state=p.step(pos,near_goal,scan_time=1.,heading=heading)
assert state=='tracking', (state,p.diagnostics)
assert p.diagnostics['goal_region_capture'] and norm(p.target-p.goal)<=.02801
assert np.array_equal(p.goal,[2.,0.])
print('goal-region candidate is inside unchanged 4 cm tolerance',p.target)
