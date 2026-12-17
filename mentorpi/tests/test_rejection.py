import sys,numpy as np
sys.path.insert(0,'MentorPiAlign.pyz')
from progress import Progress
from planner import unit
rays=unit(np.linspace(0,2*np.pi,502,endpoint=False))
p=Progress(2*rays,0.)
p.estimate(2*rays,0.)
p.last_offset=.04
before=p.pos.copy()
try:p.estimate(5*rays,.5)
except ValueError as e:assert str(e)=='scan_overlap'
else:raise AssertionError('unrelated geometry accepted')
assert p.last_offset is None and np.array_equal(before,p.pos)
print('unrelated geometry rejected, position unchanged, seed cleared')
