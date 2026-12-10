"""Optional simulation stressors. All distances here use internal full-scale metres."""
import math
from collections import deque
import numpy as np


def first_box_hit(origin, directions, lower, upper):
    """First forward intersection of each ray with an axis-aligned box."""
    parallel = np.abs(directions) < 1e-12
    outside = np.any(parallel & ((origin < lower) | (origin > upper)), axis=1)
    den = np.where(parallel, 1., directions)
    a, b = (lower-origin)/den, (upper-origin)/den
    near = np.max(np.where(parallel, -np.inf, np.minimum(a,b)), axis=1)
    far = np.min(np.where(parallel, np.inf, np.maximum(a,b)), axis=1)
    return np.where((far >= np.maximum(near,0.)) & ~outside, np.maximum(near,0.), np.inf)


class SceneObjects:
    """Opaque boxes for first-return experiments. Layers include traversable tufts."""
    def __init__(self, kind, start, goal, height):
        self.kind = kind
        self.middle = (start + goal)/2
        self.side = (goal-start)[::-1]*[-1.,1.]/np.linalg.norm(goal-start)
        self.height = height

    def boxes(self, seconds):
        mid = self.middle.copy()
        if self.kind == "moving":
            mid += 6.*np.sin(.5*seconds)*self.side
        specs = {"rock": [(mid, .95, 0., 2.)], "overhang": [(mid, 2., 4., 4.6)],
                 "moving": [(mid, .85, 0., 3.)],
                 "grass": [(mid + i*.45*self.side, .09, 0., .65) for i in range(-4,5)]}
        for xy, radius, bottom, top in specs[self.kind]:
            z = float(self.height(*xy))
            yield np.r_[xy-radius,z+bottom], np.r_[xy+radius,z+top]


class DelayedDrive:
    """A delayed, rate-limited drive with longitudinal traction loss."""
    def __init__(self, delay, slip, c):
        self.queue = deque([np.zeros(2) for _ in range(delay)])
        self.slip, self.c = slip,c
        self.wheel = np.zeros(2)
        self.ratio = 1.
        self.previous_xy = None

    def observe(self, xy):
        if self.previous_xy is not None and abs(self.wheel[0]) > .3:
            measured = np.linalg.norm(xy-self.previous_xy)/(self.c.dt*abs(self.wheel[0]))
            self.ratio = .8*self.ratio + .2*np.clip(measured,.25,1.)
        self.previous_xy = xy.copy()

    def advance(self, command):
        self.queue.append(command.copy())
        target = self.queue.popleft()
        limit = self.c.dt*np.array([self.c.acceleration,self.c.steer_rate])
        self.wheel += np.clip(target-self.wheel,-limit,limit)
        return self.wheel * [self.slip,1.]


def verified_speed(state, command, terrain, c, delay, step):
    """Check a constant-steer arc, reserving reaction travel and braking distance."""
    u = command.copy()
    if abs(u[0]) < 1e-8:
        return 0.
    u[0] = math.copysign(.18/c.dt,u[0])
    pose = state.copy()
    points = [pose[:2]]
    for _ in range(math.ceil(c.route_lookahead/.18)):
        pose = step(pose,u,c)
        points.append(pose[:2])
    bad = np.flatnonzero(terrain.margins(points) < .09)
    distance = .18*(len(points)-1 if not len(bad) else max(0,int(bad[0])-1))
    reaction = (delay+1)*c.dt
    return max(0., math.sqrt((c.acceleration*reaction)**2+2*c.acceleration*distance)-c.acceleration*reaction)
