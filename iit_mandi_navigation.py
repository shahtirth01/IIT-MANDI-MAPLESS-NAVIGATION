"""Mapless A-VSGP navigation. Run --help or --self-test. Distances in m, angles in rad."""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.linalg import cholesky, cho_solve, solve_triangular
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
from threadpoolctl import threadpool_limits


@dataclass(frozen=True)
class Config:
    range_jitter: float = .012  # synthetic sensor, internal full-scale metres
    dropout: float = 0.0
    always_update: bool = False
    legacy_retreat: bool = False
    gp_correction: bool = True
    odom_step_std: float = 0.
    heading_aware: bool = False
    scan_sectors: int = 1
    elevation_history: int = 0
    # Reported in Section V
    dt: float = .10
    wheelbase: float = 3.807
    horizon: int = 15
    range_max: float = 60.
    noise: float = .10
    forget: float = .95
    inducing_max: int = 100
    steer_max: float = math.radians(40.11)
    v_min: float = -5.
    v_max: float = 10.
    pitch_max: float = math.radians(28.65)
    roll_max: float = math.radians(28.65)
    rough_max: float = 2.5
    step_max: float = 1.
    clearance: float = 1.5
    # Demo choices. Paper uses KL 2500 and goal tolerance 7 m.
    kl_threshold: float = 5.
    tolerance: float = 1.0
    sensor_height: float = 1.8
    kernel_length: float = .55
    signal_std: float = 4.
    trusted_std: float = 3.8
    width: float = 1.8
    length: float = 4.5
    segment_margin: float = .35
    grid_step: float = .45
    grid_extent: float = 13.5
    support_radius: float = .62
    stride_limit: float = 3.6
    acceleration: float = 4.
    steer_rate: float = 1.
    lateral_accel: float = 3.
    terminal_radius: float = 1.8
    retain_scans: int = 4
    training_points: int = 640
    control_blocks: int = 3
    reuse_ticks: int = 5
    schedule: str = "guarded"
    recovery: bool = False
    route_lookahead: float = 12.
    branch_memory_ticks: int = 350
    reverse_speed: float = 1.4
    minimum_body_radius: float = 0.
    local_gp: bool = False  # S_k is the region under the local raster
    sphere_kernel: bool = False  # RBF distance between unit ray directions
    continue_on_arrival: bool = False  # next subgoal interval, same GP model
    ranked_subgoals: bool = False  # best J_SG candidate that NMPC can solve
    segment_range: bool = False  # segment width uses its own radial distance
    goal_candidate: bool = False  # also offer the goal bearing to Eq. 10
    retrace: bool = False  # back out of a dead end and penalise that subgoal
    retrace_penalty: float = 30.
    mecanum: bool = False  # F_nu of Eq. 1: input [vx, vy, yaw rate]
    vy_max: float = 5.  # placeholders until the MentorPi limits are measured
    yaw_rate_max: float = 2.
    yaw_accel: float = 4.

    @property
    def inputs(self):
        return 3 if self.mecanum else 2

    @property
    def body_radius(self):
        return max(self.minimum_body_radius, .5*math.hypot(self.width, self.length))


def norm(v):
    return np.linalg.norm(v, axis=-1)


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def rotation(yaw):
    return np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])


def to_world(points, sensor):
    xy = points[:, :2] @ rotation(sensor[3]).T + sensor[:2]
    return np.column_stack((xy, points[:, 2] + sensor[2]))


def to_sensor(points, sensor):
    xy = (points[:, :2] - sensor[:2]) @ rotation(sensor[3])
    return np.column_stack((xy, points[:, 2] - sensor[2]))


def spherical(points):
    r = norm(points)
    a = np.arctan2(points[:, 1], points[:, 0])
    b = np.arctan2(points[:, 2], norm(points[:, :2]))
    return np.column_stack((a, b)), r


def step(state, control, c):
    if len(control) == 3:
        return rollout(state, np.asarray(control, float)[None], c)[0]
    speed, steer = control
    dyaw = c.dt * speed * np.tan(steer) / c.wheelbase
    mid = state[2] + .5 * dyaw
    return state + [c.dt * speed * np.cos(mid), c.dt * speed * np.sin(mid), dyaw]


# Arena geometry and public coordinates are in miniature metres. The navigation
# algorithm uses the same reference units as the full-size synthetic experiments.
ARENA_SCALE = 30.
ARENA_SIZE = 2.
ARENA_KL = 375.  # Rounded above ten stationary / 5 mm calibration pairs (seed 7001).
# (gate x, gap midpoint y, gap width) in course coordinates, before rotation.
ARENA_LAYOUTS = (
    ("High saddle", ((.80, 1.11, .57), (1.28, 1.05, .60))),
    ("Offset pass", ((.71, .94, .54), (1.27, 1.15, .58))),
    ("Three narrows", ((.67, 1.06, .56), (1.01, .97, .53), (1.39, 1.08, .59))),
    ("Low traverse", ((.86, .85, .56), (1.34, .90, .55))),
    ("Wide approach", ((.70, 1.02, .68), (1.22, .85, .54))),
    ("Switching banks", ((.72, 1.14, .56), (1.37, .87, .58))),
    ("Tapered valley", ((.68, .93, .67), (1.03, 1.03, .60), (1.38, 1.10, .53))),
    ("Ridge gap", ((.98, 1.14, .50),)),
    ("Low saddle", ((.81, .88, .53), (1.30, 1.03, .61))),
    ("Rolling chicane", ((.69, 1.08, .55), (1.05, .92, .56), (1.39, .99, .54))),
    ("Open rise", ()),
    ("Raised gateway", ((1., 1.05, .66),)),
    ("Cross-slope traverse", ((1., .93, .59),)),
    ("Mixed banks", ((.77, 1.07, .46), (1.29, .94, .46))),
    ("Uphill pinch", ((1., 1., .36),)),
    ("Offset raised chicane", ((.75, .81, .44), (1.29, 1.18, .44))),
    ("Three-width slot", ((1., 1., .18),)),
    ("Near-limit traverse", ((1., 1., .48),)),
    ("One-and-half-width slot", ((1., 1., .09),)),
    ("Seeded mixed terrain", ((.76, 1., .48), (1.28, 1., .46))),
)


class MiniArena:
    """Finite height field for the simulated sensor and offline evaluation only."""
    def __init__(self, number, terrain_seed=0):
        self.number = number
        self.name, self.gates = ARENA_LAYOUTS[number-1]
        self.turns = (number-1) % 4
        rng = np.random.default_rng(48100 + number)
        self.hills = [(rng.uniform(.35, 1.65), rng.uniform(.65, 1.35),
                       rng.uniform(.026, .047), rng.uniform(.31, .48)) for _ in range(2)]
        self.grade_x, self.grade_y = {13: (0., .22), 15: (.27, 0.), 18: (0., .51)}.get(number, (0., 0.))
        if number in (13, 15, 18):
            self.hills = []
        if number == 20:
            rng = np.random.default_rng([terrain_seed, 20, 48100])
            self.gates = tuple((x, rng.uniform(.84, 1.16), rng.uniform(.42, .56)) for x, _, _ in self.gates)
            self.hills = [(rng.uniform(.5, 1.5), rng.uniform(.6, 1.4), rng.uniform(.04, .07), .4)]
        self.phase = rng.uniform(-np.pi, np.pi)
        self.barriers = []
        for x, mid, gap in self.gates:
            for bottom, top in ((0., mid-gap/2), (mid+gap/2, ARENA_SIZE)):
                half = rng.uniform(.045, .070)
                depth = rng.uniform(.072, .10)
                raised = number in (12, 16) or (number in (14, 20) and len(self.barriers) % 3 == 0)
                self.barriers.append((x-half, x+half, bottom, top, -depth if raised else depth))

    def rotate(self, x, y, turns):
        for _ in range(turns % 4):
            x, y = ARENA_SIZE-y, x
        return x, y

    def height(self, x, y):
        x, y = self.rotate(x, y, -self.turns)
        h = .012*np.sin(4*x+self.phase)*np.cos(3*y)
        if self.grade_x or self.grade_y:
            h = self.grade_x*(x-1.) + self.grade_y*(y-1.)
        for cx, cy, peak, width in self.hills:
            h = h + peak*np.exp(-((x-cx)**2+(y-cy)**2)/(2*width**2))
        for left, right, bottom, top, depth in self.barriers:
            h = h - depth*((x >= left) & (x <= right) & (y >= bottom) & (y <= top))
        return np.where((x >= 0) & (x <= ARENA_SIZE) & (y >= 0) & (y <= ARENA_SIZE), h, -np.inf)

    def endpoints(self, seed):
        # Fixed spawn zones leave clearance for the entire body and exclude trivial trips.
        rng = np.random.default_rng([seed, self.number, 7901])
        a = self.rotate(rng.uniform(.23, .34), rng.uniform(.92, 1.08), self.turns)
        b = self.rotate(rng.uniform(1.67, 1.77), rng.uniform(.92, 1.08), self.turns)
        return np.array(a), np.array(b)

    def clearance(self, xy):
        x, y = self.rotate(*np.asarray(xy).T, -self.turns)
        distance = np.minimum.reduce([x, y, ARENA_SIZE-x, ARENA_SIZE-y])
        for left, right, bottom, top, _ in self.barriers:
            dx = np.maximum(np.maximum(left-x, x-right), 0.)
            dy = np.maximum(np.maximum(bottom-y, y-top), 0.)
            distance = np.minimum(distance, np.hypot(dx, dy))
        return distance

    def validate(self, start, goal, c):
        # A sampled geometric witness through the gap centres. Never sent to the navigator.
        points = [start, *(self.rotate(x, mid, self.turns) for x, mid, _ in self.gates), goal]
        path = np.vstack([np.linspace(a, b, 301) for a, b in zip(points, points[1:])])
        spacing = np.max(norm(np.diff(path, axis=0)))
        radius = c.body_radius/ARENA_SCALE
        clearance = float(np.min(self.clearance(path)) - radius - .5*spacing)
        slope_bound = .012*5 + sum(peak/(width*math.sqrt(math.e)) for _, _, peak, width in self.hills)
        if self.grade_x or self.grade_y:
            slope_bound = math.hypot(self.grade_x, self.grade_y)
        distance = float(norm(goal-start))
        if not (c.tolerance/ARENA_SCALE < distance < 2. and (self.number in (17, 19) or clearance >= c.clearance/ARENA_SCALE)
                and math.atan(slope_bound) < min(c.pitch_max, c.roll_max)
                and all(abs(d[-1]) > c.step_max/ARENA_SCALE for d in self.barriers)):
            raise ValueError(f"arena {self.number}: endpoint or terrain validation failed")
        return dict(map_id=self.number, name=self.name, start_xy_m=start.tolist(), goal_xy_m=goal.tolist(),
                    separation_m=distance, min_gap_m=min((g[2] for g in self.gates), default=None),
                    clearance_feasible_by_witness=clearance >= c.clearance/ARENA_SCALE,
                    witness_footprint_clearance_m=clearance, smooth_slope_bound_deg=math.degrees(math.atan(slope_bound)))

    def draw(self, ax, height_limits=None):
        axes = np.linspace(0., ARENA_SIZE, 201)
        x, y = np.meshgrid(axes, axes)
        heights = self.height(x, y)
        if height_limits is None:
            height_limits = (-.10, .16) if self.number <= 10 else (heights.min(), heights.max())
        img = ax.pcolormesh(x, y, heights, shading="auto", cmap="terrain",
                            vmin=height_limits[0], vmax=height_limits[1])
        ax.set(aspect="equal", xlim=(0., ARENA_SIZE), ylim=(0., ARENA_SIZE))
        return img


def calibration_probe(arena, start, goal):
    """Freeze the initial model and measure repeat and displaced scans on the same terrain."""
    c = Config()
    lidar = SyntheticLidar(arena, 101, c)
    direction = (goal-start)/norm(goal-start)
    state = np.r_[start*ARENA_SCALE, np.arctan2(*direction[::-1])]
    scan, pose = lidar.scan(state)
    gp = SparseTerrainGP(c)
    gp.fit(to_world(scan, pose), pose, 1)
    scores = []
    for travel in (0., .005, .10, .20):
        moved = state + np.r_[travel*ARENA_SCALE*direction, 0.]
        scan, pose = lidar.scan(moved)
        scores.append(gp.observe(to_world(scan, pose))[0])
    return scores


def inspect_arenas(seed, output, plot, calibrate=False):
    configs = []
    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2 if calibrate else 4, 5, figsize=(15, 6.6 if calibrate else 13.2), layout="constrained")
    for i in range(1, 11 if calibrate else len(ARENA_LAYOUTS)+1):
        arena = MiniArena(i, seed)
        start, goal = arena.endpoints(seed)
        configs.append(arena.validate(start, goal, Config()))
        if calibrate:
            configs[-1]["frozen_model_kl"] = calibration_probe(arena, start, goal)
        if plot:
            ax = axes.flat[i-1]
            img = arena.draw(ax, (-.10, .16) if calibrate else (-.63, .63))
            ax.scatter(*start, marker="o", color="cyan", edgecolors="black")
            ax.scatter(*goal, marker="*", s=85, color="gold", edgecolors="black")
            ax.set_title(f"{i}. {arena.name}")
    result = dict(arena_seed=seed, side_m=ARENA_SIZE, maps=configs)
    if calibrate:
        samples = np.array([item["frozen_model_kl"] for item in configs])
        result.update(calibration_offsets_m=[0., .005, .10, .20], sensor_seed=101,
                      nominal_max=float(samples[:, :2].max()),
                      suggested_kl=25*math.ceil(samples[:, :2].max()/25),
                      default_kl=ARENA_KL,
                      triggers_by_offset=(samples > ARENA_KL).sum(axis=0).tolist())
    report = json.dumps(result, indent=2)
    print(report)
    if output:
        output.mkdir(parents=True, exist_ok=True)
        (output/"terrain_maps.json").write_text(report+"\n")
    if plot:
        fig.suptitle("2 m × 2 m terrain maps   •   circle = start   ★ = goal")
        fig.colorbar(img, ax=axes, shrink=.8, label="Surface height (m)")
        fig.savefig(output/"terrain_maps.png", dpi=140)
        plt.close(fig)


class SyntheticLidar:
    """First intersection with a height field. Only this simulator sees the terrain function."""
    def __init__(self, scene, seed, c):
        self.scene, self.rng, self.c = scene, np.random.default_rng(seed), c
        mini = isinstance(scene, MiniArena)
        elevations = -np.arctan2(c.sensor_height, np.linspace(.15, 18., 72 if mini else 40))
        if mini:
            # Shallow and upward beams see beyond a rising approach or an intervening crest.
            elevations = np.r_[elevations, np.linspace(elevations[-1], np.deg2rad(8), 60)[1:]]
        az, el = np.meshgrid(np.linspace(-np.pi, np.pi, 192 if mini else 128, endpoint=False), elevations)
        self.az, self.el = az.ravel(), el.ravel()

    def height(self, x, y):
        if isinstance(self.scene, MiniArena):
            return ARENA_SCALE*self.scene.height(x/ARENA_SCALE, y/ARENA_SCALE)
        h = .05 * x + .09 * np.sin(.35 * x) * np.cos(.25 * y)
        if self.scene == "flat":
            return np.zeros_like(x)
        if self.scene == "ditch-passage":
            return np.zeros_like(x) - 2.1*((x >= 13.) & (x <= 16.) & (y >= -7.) & (y <= .4))
        if self.scene == "dead-end":
            # A blind alley with an opening at its entrance and a route around its upper wall.
            sides = (x >= 15.) & (x <= 31.) & (np.abs(np.abs(y)-6.5) < .55)
            end = (x >= 30.) & (x <= 31.) & (np.abs(y) <= 7.05)
            return np.zeros_like(x) + 1.8*(sides | end)
        if self.scene == "ditch":
            return h - 2.1 * ((x >= 7.) & (x <= 10.))
        if self.scene == "obstacle":
            return h + 2.3 * (((x - 9.) / 1.8)**2 + ((y - 1.) / 1.4)**2 < 1.)
        return h

    def scan(self, state, beams=None, tilt=None):
        x, y, yaw = state
        sensor = np.array([x, y, self.height(x, y) + self.c.sensor_height, yaw])
        # Vectorized ray marching with bisection at the first crossing.
        az = self.az if beams is None else self.az[beams]
        el = self.el if beams is None else self.el[beams]
        a = az + yaw
        dirs = np.column_stack((np.cos(a)*np.cos(el), np.sin(a)*np.cos(el),
                                np.sin(el)))
        if tilt is not None:
            dirs[:, :2] = dirs[:, :2] @ rotation(yaw)
            dirs = dirs @ tilt.T
            dirs[:, :2] = dirs[:, :2] @ rotation(yaw).T
        active = np.arange(len(dirs))
        hits = np.full(len(dirs), np.nan)
        if isinstance(self.scene, MiniArena):
            with np.errstate(divide="ignore"):
                far_side = np.where(dirs[:, :2] > 0., ARENA_SIZE*ARENA_SCALE, 0.)
                axis_exit = np.divide(far_side-sensor[:2], dirs[:, :2],
                                      out=np.full_like(dirs[:, :2], np.inf), where=dirs[:, :2] != 0.)
            exit_range = axis_exit.min(axis=1)
        increment = .35
        for upper in np.arange(increment, self.c.range_max + increment, increment):
            upper = min(upper, self.c.range_max)
            p = sensor[:3] + upper * dirs[active]
            hit = p[:, 2] <= self.height(p[:, 0], p[:, 1])
            ids = active[hit]
            if len(ids):
                lo, hi = np.full(len(ids), upper-increment), np.full(len(ids), upper)
                for _ in range(6):
                    mid = .5 * (lo+hi)
                    p = sensor[:3] + mid[:, None] * dirs[ids]
                    above = p[:, 2] > self.height(p[:, 0], p[:, 1])
                    lo, hi = np.where(above, mid, lo), np.where(above, hi, mid)
                hits[ids] = .5 * (lo+hi)
            keep = ~hit
            if isinstance(self.scene, MiniArena):
                # Rays leaving the convex arena cannot return.
                keep &= upper <= exit_range[active]
            active = active[keep]
            if not len(active):
                break
        if getattr(self, "objects", None) is not None:
            from stress_model import first_box_hit
            for lower, upper in self.objects.boxes(self.seconds):
                hits = np.minimum(hits, first_box_hit(sensor[:3], dirs, lower, upper))
        valid = np.isfinite(hits) & (hits <= self.c.range_max)
        # Smaller synthetic range jitter than the assumed GP noise floor.
        dist = hits[valid] + self.rng.normal(0., self.c.range_jitter, np.sum(valid))
        local_dirs = dirs[valid].copy()
        if self.c.dropout:
            keep = self.rng.random(len(dist)) >= self.c.dropout
            local_dirs, dist = local_dirs[keep], dist[keep]
        local_dirs[:, :2] = local_dirs[:, :2] @ rotation(yaw)
        if tilt is not None:
            local_dirs = local_dirs @ tilt
        return local_dirs * dist[:, None], sensor

    def rolling_scan(self, previous, current, previous_error, current_error):
        from scipy.spatial.transform import Rotation
        n = self.c.scan_sectors
        packets = []
        for sector in range(n):
            t = (sector + .5)/n
            pose = previous + t*(current-previous)
            pose[2] = previous[2] + t*wrap(current[2]-previous[2])
            x, y, yaw = pose
            grad = np.array([self.height(x+.1, y)-self.height(x-.1, y),
                             self.height(x, y+.1)-self.height(x, y-.1)])/.2
            forward, left = grad @ rotation(yaw)
            pitch = -np.arctan(forward)
            if self.c.heading_aware:
                roll = np.arctan(left*np.cos(pitch))
                tilt = Rotation.from_euler("YX", [pitch, roll]).as_matrix()
            else:
                tilt = Rotation.from_euler("yx", [pitch, np.arctan(left)]).as_matrix()
            beams = np.flatnonzero(((self.az+np.pi)*n/(2*np.pi)).astype(int) == sector)
            body, sensor = self.scan(pose, beams, tilt)
            sensor[:2] += (1-t)*previous_error + t*current_error
            packets.append(to_world(body @ tilt.T, sensor))
        anchor = np.r_[current[:2]+current_error, self.height(*current[:2])+self.c.sensor_height, current[2]]
        return to_sensor(np.vstack(packets), anchor), anchor


class SparseTerrainGP:
    """Gaussian-likelihood variational optimum in whitened inducing coordinates, Eq. 7."""
    def __init__(self, c):
        self.c = c
        self.history = deque(maxlen=c.retain_scans)
        self.anchor = None

    def embed(self, z):
        a, b = z.T
        if self.c.sphere_kernel:
            # All azimuths meet straight below the sensor. Compare unit rays.
            return np.column_stack((np.cos(b)*np.cos(a), np.cos(b)*np.sin(a), np.sin(b)))
        # Chordal azimuth distance makes the covariance continuous at +/- pi.
        return np.column_stack((np.cos(a), np.sin(a), b))

    def kernel(self, a, b):
        embed = self.embed
        return self.c.signal_std**2 * np.exp(-cdist(embed(a), embed(b), "sqeuclidean")
                                               / (2*self.c.kernel_length**2))

    def fit(self, world, sensor, tick):
        c = self.c
        current = to_sensor(world, sensor)
        near = current[norm(current[:, :2]) < 12.]
        self.plane = np.array([0., 0., -c.sensor_height])
        if len(near) >= 12:
            design = np.column_stack((near[:, :2], np.ones(len(near))))
            # Robust tangent plane for the GP mean; all inputs come from the scan.
            for _ in range(3):
                err = near[:, 2] - design @ self.plane
                weight = np.sqrt(np.minimum(1., .12/np.maximum(abs(err), 1e-8)))
                self.plane = np.linalg.lstsq(weight[:, None]*design, weight*near[:, 2], rcond=None)[0]
        ids = np.linspace(0, len(world)-1, min(c.training_points, len(world)), dtype=int)
        self.history.append((world[ids].copy(), tick))
        self.anchor = sensor.copy()
        positions = np.vstack([w for w, _ in self.history])
        weights = np.concatenate([np.full(len(w), c.forget**(tick-t)) for w, t in self.history])
        z, r = spherical(to_sensor(positions, sensor))
        keep = (r > .1) & (r <= c.range_max)
        z, r, weights = z[keep], r[keep], weights[keep]
        y = c.range_max - r
        residual = y - self.prior(z)
        self.bias = np.average(residual, weights=weights)
        # Greedy age-weighted farthest-point coverage; recompute the capped set each update.
        features = self.embed(z)
        idx = int(np.argmax(weights))
        nearest = np.full(len(z), np.inf)
        selected = []
        for _ in range(min(c.inducing_max, len(z))):
            selected.append(idx)
            nearest = np.minimum(nearest, np.sum((features-features[idx])**2, axis=1))
            idx = int(np.argmax(nearest*weights))
            if nearest[idx] < 1e-10:
                break
        self.inducing = z[selected]
        self.L = cholesky(self.kernel(self.inducing, self.inducing)
                          + 1e-7*np.eye(len(selected)), lower=True)
        A = self.features(z)
        precision = weights / c.noise**2
        self.B = cholesky(np.eye(len(selected)) + (A*precision) @ A.T, lower=True)
        self.mean = cho_solve((self.B, True), A @ (precision*(residual-self.bias)))

    def prior(self, z):
        a, b = z.T
        dx, dy, offset = self.plane
        height = max(.1, -offset)
        down = np.cos(b)*(dx*np.cos(a)+dy*np.sin(a))-np.sin(b)
        return self.c.range_max - height/np.maximum(down, height/self.c.range_max)

    def features(self, z):
        return solve_triangular(self.L, self.kernel(self.inducing, z), lower=True)

    def predict(self, z):
        A = self.features(z)
        post = solve_triangular(self.B, A, lower=True)
        variance = self.c.signal_std**2 - (A*A).sum(axis=0) + (post*post).sum(axis=0)
        return self.prior(z) + self.bias + self.mean @ A, np.maximum(variance, 0.)

    def observe(self, world):
        """Score all valid returns in the last fitted sensor frame, before admitting this scan."""
        xyz = to_sensor(world, self.anchor)
        z, r = spherical(xyz)
        mean, var = self.predict(z)
        noise2 = self.c.noise**2
        pred_var = var + noise2
        kl = .5*(np.log(pred_var/noise2) + (noise2+(self.c.range_max-r-mean)**2)/pred_var - 1)
        predicted_r = self.c.range_max-mean
        predicted = to_world(xyz * (predicted_r/np.maximum(r, 1e-8))[:, None], self.anchor)
        if getattr(self, "capture_variance", False):
            self.last_variance = var
        trusted = ((var <= self.c.trusted_std**2) & (predicted_r > 0)
                   & (predicted_r <= self.c.range_max) & (r > .1))
        return float(np.mean(kl)), predicted, trusted


class LocalTerrain:
    """Local raster rebuilt from current returns; unseen terrain and raw breaks remain excluded."""
    def __init__(self, world, predicted, trusted, state, c, history=()):
        self.c = c
        n = int(np.ceil(c.grid_extent/c.grid_step))
        self.origin = state[:2] - n*c.grid_step
        self.shape = (2*n+1, 2*n+1)
        grid = np.indices(self.shape).reshape(2, -1).T*c.grid_step + self.origin
        count = len(grid)
        self.slope = np.zeros((count, 2))
        self.rough = np.zeros(count)
        self.jump = np.zeros(count)
        valid = np.zeros(count, dtype=bool)
        # Large disagreement with a raw return must never silently bridge a ditch.
        trusted = trusted & (norm(predicted-world) <= .9)
        if len(world) >= 10 and (c.recovery or np.sum(trusted) >= 10):
            # Nearest points plus four surrounding offsets capture both sides of a raw edge.
            offsets = c.grid_step*np.array([[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]])
            rawtree = cKDTree(world[:, :2])
            d, idx = rawtree.query((grid[:, None, :]+offsets).reshape(-1, 2))
            d, idx = d.reshape(count, -1), idx.reshape(count, -1)
            raw = world[idx]
            self.jump = np.ptp(raw[:, :, 2], axis=1)
            if c.recovery:
                # Preserve directly measured ground around depth discontinuities. The GP
                # only adjusts a measured return where it has support and agrees.
                trusted_pts = world.copy()
                if c.gp_correction:
                    trusted_pts[trusted] += .2*(predicted[trusted]-world[trusted])
            elif c.schedule == "paper" and c.gp_correction:
                trusted_pts = predicted[trusted]
            else:
                trusted_pts = (.8*world[trusted] + .2*predicted[trusted]) if c.gp_correction else world[trusted]
            dp, ip = cKDTree(trusted_pts[:, :2]).query((grid[:, None, :]+offsets).reshape(-1, 2))
            dp, ip = dp.reshape(count, -1), ip.reshape(count, -1)
            pts = trusted_pts[ip]
            centered = pts - np.mean(pts, axis=1, keepdims=True)
            xy = centered[:, :, :2]
            gram = xy.transpose(0, 2, 1) @ xy
            rhs = (xy.transpose(0, 2, 1) @ centered[:, :, 2:])[:, :, 0]
            self.slope = np.linalg.solve(gram + 1e-5*np.eye(2), rhs[..., None])[..., 0]
            residual = centered[:, :, 2] - np.einsum("ijk,ik->ij", xy, self.slope)
            self.rough = np.sqrt(np.mean(residual**2, axis=1))
            # All orientations admitted by this mask satisfy pitch and roll limits.
            valid = ((d.max(axis=1) <= c.support_radius) & (dp[:, 0] <= c.support_radius)
                     & (dp.max(axis=1) <= c.support_radius) & (np.linalg.eigvalsh(gram)[:, 0] > .001)
                     & (self.jump <= c.step_max) & (self.rough <= c.rough_max))
        if history:
            # Re-bin recent measured elevations on the current local grid.
            # A stale observation may veto a cell but cannot certify unseen space.
            points = np.vstack(history)
            ij = np.rint((points[:, :2]-self.origin)/c.grid_step).astype(int)
            inside = ((ij >= 0) & (ij < self.shape)).all(axis=1)
            cells = np.ravel_multi_index(ij[inside].T, self.shape)
            z = points[inside, 2]
            hits = np.bincount(cells, minlength=count)
            divisor = np.maximum(hits, 1)
            mean = np.bincount(cells, z, minlength=count)/divisor
            variance = np.bincount(cells, z*z, minlength=count)/divisor - mean**2
            valid &= (hits < 3) | (variance <= (.5*c.step_max)**2)
        mask = valid.reshape(self.shape)
        mask[[0, -1], :] = False
        mask[:, [0, -1]] = False
        self.slope = self.slope.reshape(*self.shape, 2)
        self.rough = self.rough.reshape(self.shape)
        self.jump = self.jump.reshape(self.shape)
        # f is a lower bound on clearance from the footprint to rejected raster cells:
        # circumscribed footprint plus cell and interpolation allowances.
        self.radius = c.body_radius
        self.support_mask = mask
        self.heading_fields = {}
        all_headings = mask & (np.arctan(norm(self.slope)) <= min(c.pitch_max, c.roll_max))
        self.clearance = (distance_transform_edt(all_headings)*c.grid_step
                          - self.radius - math.sqrt(2)*c.grid_step)

    def field(self, f, xy, outside=0.):
        coords = (np.atleast_2d(xy)-self.origin).T / self.c.grid_step
        return map_coordinates(f, coords, order=1, mode="constant", cval=outside)

    def margins(self, xy, heading=None):
        if heading is None or not self.c.heading_aware:
            return self.field(self.clearance, xy, -10.) - self.c.clearance
        points = np.atleast_2d(xy)
        # Opposite headings share absolute pitch/roll limits. Bound every
        # heading within the bin before computing the footprint clearance field.
        width = np.pi/36
        bins = np.broadcast_to(np.rint(np.asarray(heading)/width).astype(int)%36, (len(points),))
        result = np.empty(len(points))
        for idx in np.unique(bins):
            if idx not in self.heading_fields:
                angle = idx*width
                dx, dy = self.slope[:,:,0], self.slope[:,:,1]
                f = abs(dx*np.cos(angle)+dy*np.sin(angle))
                l = abs(dy*np.cos(angle)-dx*np.sin(angle))
                error = 2*np.sin(width/4)*np.hypot(dx,dy)
                pitch_ok = f+error <= np.tan(self.c.pitch_max)
                roll_ok = l+error <= np.tan(self.c.roll_max)*np.hypot(1,np.maximum(0,f-error))
                grid = distance_transform_edt(self.support_mask & pitch_ok & roll_ok)*self.c.grid_step
                self.heading_fields[idx] = grid-self.radius-math.sqrt(2)*self.c.grid_step
            select = bins==idx
            result[select] = self.field(self.heading_fields[idx],points[select],-10.)
        return result-self.c.clearance

    def terms(self, xy, heading):
        c = self.c
        dx = self.field(self.slope[:, :, 0], xy)
        dy = self.field(self.slope[:, :, 1], xy)
        sn, cs = np.sin(heading), np.cos(heading)
        pitch = np.abs(np.arctan(dx*cs + dy*sn))/c.pitch_max
        lateral = -dx*sn + dy*cs
        if c.heading_aware:
            lateral = lateral/np.hypot(1., dx*cs + dy*sn)
        roll = np.abs(np.arctan(lateral))/c.roll_max
        if c.schedule == "paper":
            distance = self.margins(xy, heading) + c.clearance
            clearance_ratio = c.clearance / (np.maximum(distance, 0.) + 1e-6)
        else:
            clearance_ratio = c.clearance/np.clip(self.field(self.clearance, xy), .1, 4*c.clearance)
        return np.column_stack((pitch, roll, self.field(self.rough, xy)/c.rough_max,
                                self.field(self.jump, xy)/c.step_max,
                                clearance_ratio))

    def path(self, start, end):
        length = norm(end-start)
        points = np.linspace(start, end, max(2, int(np.ceil(length/.18))+1))
        # Sample with half-spacing reserve for clearance between checks.
        if np.min(self.margins(points,np.arctan2(*(end-start)[::-1]))) < .09:
            return None
        heading = np.arctan2(*(end-start)[::-1])
        return self.terms(points, heading).max(axis=0)


TERRAIN_WEIGHTS = np.array([50., 20., 10., 100., 4.])


def paper_subgoal(state, goal, previous, terrain, c, ranked=False, penalised=()):
    """Eqs. 8–10 on the angular profile of the locally verified raster."""
    pos = state[:2]
    if np.max(np.abs(goal-pos)) <= c.grid_extent and terrain.path(pos, goal) is not None:
        return [goal.copy()] if ranked else goal.copy()
    # A ray ends at its first unverified sample. Adjacent rays with the
    # same quantized reach define a segment of the unfolded local boundary.
    spacing = .18
    radii = np.arange(0., c.grid_extent, spacing)
    angles = np.deg2rad(np.arange(-180., 180., 4.))
    headings = angles + state[2]
    unit = np.column_stack((np.cos(headings), np.sin(headings)))
    xy = pos + unit[:, None, :] * radii[None, :, None]
    margins = terrain.margins(xy.reshape(-1, 2), np.repeat(headings, len(radii)))
    counts = np.logical_and.accumulate(margins.reshape(len(angles), -1) >= spacing/2, axis=1).sum(axis=1)
    reach = radii[np.maximum(0, counts-1)]
    # A ray beyond the local target cap has the same usable length as its
    # neighbour at that cap. Segment in the same coordinates used for g.
    full_reach = reach
    reach = np.minimum(reach, c.stride_limit)
    bands = np.floor(reach/c.grid_step).astype(int)
    # Start at a segment boundary so a contiguous rear sector is not split at pi.
    changes = np.flatnonzero(bands != np.roll(bands, 1))
    start = int(changes[0]) if len(changes) else 0
    order = np.roll(np.arange(len(angles)), -start)
    bounds = np.r_[0, np.flatnonzero(np.diff(bands[order]))+1, len(order)]
    best_cost, best = np.inf, None
    scored = []
    da = np.deg2rad(4.)
    for left, right in zip(bounds[:-1], bounds[1:]):
        representative = reach[order[left:right]].min()
        width = (full_reach[order[left:right]].min() if c.segment_range else representative)*(right-left)*da
        slots = int(width/(c.width+c.segment_margin))
        if width <= c.width+c.segment_margin:
            continue
        low = angles[order[left]] - da/2
        spread = (right-left)*da
        bearings = [low+spread/2]
        if slots >= 3:
            bearings.extend(low+(np.arange(slots)+.5)*spread/slots)
        for bearing in bearings:
            yaw = state[2]+bearing
            g = pos + min(representative,c.stride_limit)*np.array([np.cos(yaw),np.sin(yaw)])
            terms = terrain.path(pos, g)
            if terms is None:
                continue
            switch = norm(g-previous) if previous is not None else 0.
            cost = 5.*(TERRAIN_WEIGHTS @ terms**2) + norm(goal-g) + .2*wrap(bearing) + 5.*switch
            scored.append((cost, g))
            if cost < best_cost:
                best_cost, best = cost, g
    if c.goal_candidate:
        bearing = wrap(np.arctan2(*(goal-pos)[::-1])-state[2])
        ray = np.argmin(np.abs(wrap(angles-bearing)))
        length = min(full_reach[ray], c.stride_limit, norm(goal-pos))
        g = pos + length*np.array([np.cos(state[2]+bearing), np.sin(state[2]+bearing)])
        terms = terrain.path(pos, g) if length > c.tolerance else None
        if terms is not None:
            switch = norm(g-previous) if previous is not None else 0.
            cost = 5.*(TERRAIN_WEIGHTS @ terms**2) + norm(goal-g) + .2*wrap(bearing) + 5.*switch
            scored.append((cost, g))
            if cost < best_cost:
                best_cost, best = cost, g
    if penalised:
        # A lower preference near subgoals that led into a dead end, never a veto.
        scored = [(cost + c.retrace_penalty*max([0.]+[1.-norm(g-q)/c.stride_limit for q in penalised]), g)
                  for cost, g in scored]
        best = min(scored, key=lambda pair: pair[0])[1] if scored else None
    if ranked:
        return [g for _, g in sorted(scored, key=lambda pair: pair[0])]
    return best


def subgoal(state, goal, previous, terrain, c):
    if c.schedule == "paper":
        return paper_subgoal(state, goal, previous, terrain, c)
    pos = state[:2]
    look = min(norm(goal-pos), c.stride_limit)
    goal_bearing = wrap(np.arctan2(*(goal-pos)[::-1])-state[2])
    curvature_limit = np.tan(c.steer_max)/c.wheelbase
    if (norm(goal-pos) <= look+1e-8 and abs(goal_bearing) < np.pi/2
            and terrain.path(pos, goal) is not None):
        return goal.copy()
    # A visible goal can be farther away than the finite-horizon terminal set.
    # Track its bearing in manageable increments when the next two strides are verified.
    distance = norm(goal-pos)
    direction = (goal-pos)/distance
    probe = pos + min(distance, 2*look)*direction
    if (abs(goal_bearing) < np.pi/2 and 2*abs(np.sin(goal_bearing)) <= curvature_limit*look
            and terrain.path(pos, probe) is not None):
        return pos + look*direction
    # Discretized angular boundary of a near-field ring. Include only corridors with
    # footprint clearance; contiguous angular bins form the paper's width segments.
    angles = np.deg2rad(np.arange(-80., 81., 4.))
    for radius in (look, .78*look):
        def endpoint(a):
            return pos + radius*np.array([np.cos(state[2]+a), np.sin(state[2]+a)])
        # Determine segment width first, then perform full swept-footprint checks.
        ends = np.array([endpoint(a) for a in angles])
        ok = terrain.margins(ends,np.arctan2(ends[:,1]-pos[1],ends[:,0]-pos[0])) + terrain.radius >= 0
        edges = np.flatnonzero(np.diff(np.r_[False, ok, False]))
        scored = []
        for left, right in edges.reshape(-1, 2):
            lo, hi = angles[left]-.5*np.deg2rad(4), angles[right-1]+.5*np.deg2rad(4)
            slots = int(radius*(hi-lo)/(c.width+c.segment_margin))
            if slots < 1:
                continue
            candidates = [(lo+hi)/2]
            if slots >= 3:
                candidates.extend(lo+(np.arange(slots)+.5)*(hi-lo)/slots)
                if lo <= goal_bearing <= hi:
                    candidates.append(goal_bearing)
            for a in candidates:
                if 2*abs(np.sin(a)) > curvature_limit*radius:
                    continue
                g = endpoint(a)
                terms = terrain.path(pos, g)
                if terms is None or norm(goal-g) >= norm(goal-pos)-.05:
                    continue
                switch = norm(g-previous) if previous is not None else 0.
                cost = 5.*(TERRAIN_WEIGHTS @ terms**2) + norm(goal-g) + .2*abs(wrap(a)) + 5.*switch
                scored.append((cost, g))
        if scored:
            return min(scored, key=lambda pair: pair[0])[1]
    return None


def rollout(state, controls, c):
    if controls.shape[1] == 3:
        dyaw = c.dt*controls[:, 2]
        yaw = state[2]+np.cumsum(dyaw)
        mid = yaw-.5*dyaw
        vx, vy = c.dt*controls[:, 0], c.dt*controls[:, 1]
        return np.column_stack((state[0]+np.cumsum(vx*np.cos(mid)-vy*np.sin(mid)),
                                state[1]+np.cumsum(vx*np.sin(mid)+vy*np.cos(mid)), yaw))
    ds = c.dt*controls[:, 0]
    dyaw = ds*np.tan(controls[:, 1])/c.wheelbase
    yaw = state[2]+np.cumsum(dyaw)
    mid = yaw-.5*dyaw
    return np.column_stack((state[0]+np.cumsum(ds*np.cos(mid)),
                            state[1]+np.cumsum(ds*np.sin(mid)), yaw))


def solve_nmpc(state, target, last, terrain, c):
    """Direct shooting with move blocking and SLSQP; validate the returned trajectory."""
    paper = c.schedule == "paper"
    decisions = c.reuse_ticks if paper else c.control_blocks
    block = np.minimum(np.arange(c.horizon)*c.control_blocks//c.horizon, c.control_blocks-1)
    distance = norm(target-state[:2])
    bearing = wrap(np.arctan2(*(target-state[:2])[::-1])-state[2])
    # Each decision is an increment per tick in one block, then integrated to controls.
    nu = len(last)
    initial = np.zeros((decisions, nu))
    if nu == 3:
        wanted = distance/c.dt/c.horizon*np.array([np.cos(bearing), np.sin(bearing)])
        initial[0, :2] = np.clip((wanted-last[:2])/5, -c.acceleration*c.dt, c.acceleration*c.dt)
    else:
        initial[0] = [np.clip((distance/c.dt/c.horizon-last[0])/5, -c.acceleration*c.dt,
                              c.acceleration*c.dt), np.clip(bearing/5, -c.steer_rate*c.dt, c.steer_rate*c.dt)]
    cache_x, cache = None, None
    def evaluate(x):
        nonlocal cache_x, cache
        if cache_x is not None and np.array_equal(x, cache_x):
            return cache
        increments = x.reshape(-1, nu)
        if paper:
            # Nc independent moves, followed by zero increments (Eq. 14).
            du = np.pad(increments, ((0, c.horizon-decisions), (0, 0)))
        else:
            du = increments[block]
        u = last + np.cumsum(du, axis=0)
        states = rollout(state, u, c)
        # The bound covers the complete footprint between discrete poses.
        starts = np.vstack((state, states[:-1]))
        mids = (starts[:, :2]+states[:, :2])/2
        speed = norm(u[:, :2]) if nu == 3 else np.abs(u[:, 0])
        half_gap = .25*c.dt*speed + .01
        clear = np.minimum.reduce([terrain.margins(starts[:, :2],starts[:,2]), terrain.margins(mids,(starts[:,2]+states[:,2])/2),
                                   terrain.margins(states[:, :2],states[:,2])]) - half_gap
        delta = target - starts[:, :2]
        d2 = np.sum(delta**2, axis=1)
        along = delta[:, 0]*np.cos(starts[:, 2])+delta[:, 1]*np.sin(starts[:, 2])
        # Smooth faded heading penalty. Finite even at coincident positions.
        head_cost = (d2 - along*np.sqrt(d2+1e-12))/(d2+.25)
        terms = terrain.terms(starts[:, :2], starts[:, 2])
        terminal2 = np.sum((states[-1, :2]-target)**2)
        heading_cost = 4.*head_cost.sum()
        if paper:
            yaw_error = wrap(starts[:, 2] - np.arctan2(delta[:, 1], delta[:, 0]))
            heading_cost = 2.*np.where(d2 > 1e-12, yaw_error**2, 0.).sum()
        r_w, s_w = ([1.5, 1.5, 2.25], [2.70, 2.70, 2.50]) if nu == 3 else ([1.5, 2.25], [2.70, 2.50])
        cost = (3.*d2.sum() + heading_cost + np.sum(u*u*r_w)
                + np.sum(du*du*s_w) + 2.5*np.sum((terms**2) @ TERRAIN_WEIGHTS)
                + 15.*terminal2 + 2.*np.sum(u[-1, :nu-1]**2))
        if nu == 3:
            margins = np.r_[u[:, 0]-c.v_min, c.v_max-u[:, 0], c.vy_max-np.abs(u[:, 1]),
                            c.yaw_rate_max-np.abs(u[:, 2]), c.lateral_accel-speed*np.abs(u[:, 2]),
                            clear, c.terminal_radius**2-terminal2]
            cache_x, cache = x.copy(), (cost, margins, u)
            return cache
        lat = u[:, 0]**2*np.tan(u[:, 1])/c.wheelbase
        margins = np.r_[u[:, 0]-c.v_min, c.v_max-u[:, 0], c.steer_max-np.abs(u[:, 1]),
                        c.lateral_accel-np.abs(lat), clear, c.terminal_radius**2-terminal2]
        cache_x, cache = x.copy(), (cost, margins, u)
        return cache
    limits = ([c.acceleration, c.acceleration, c.yaw_accel] if nu == 3 else [c.acceleration, c.steer_rate])
    bounds = [(-a*c.dt, a*c.dt) for a in limits]*decisions
    result = minimize(lambda x:evaluate(x)[0], initial.ravel(), method="SLSQP", bounds=bounds,
                      constraints=[{"type":"ineq", "fun":lambda x:evaluate(x)[1]}],
                      options={"maxiter":65, "ftol":1e-5})
    _, margins, u = evaluate(result.x)
    if not result.success or not np.all(np.isfinite(u)) or margins.min() < -1e-5:
        return None
    return u.copy()


class PID:
    """Comparison controller with separate distance and steering PID loops and anti-windup."""
    def __init__(self):
        self.integral = np.zeros(2)
        self.previous = None

    def command(self, state, target, last, c):
        delta = target-state[:2]
        err = np.array([norm(delta), wrap(np.arctan2(*delta[::-1])-state[2])])
        derivative = np.zeros(2) if self.previous is None else (err-self.previous)/c.dt
        self.integral = np.clip(self.integral+c.dt*err, -2., 2.)
        self.previous = err
        u = np.array([1.3, .9])*err + [.04, .02]*self.integral + [.04, .04]*derivative
        cap = min(c.v_max, np.sqrt(c.lateral_accel*c.wheelbase/max(1e-5, abs(np.tan(last[1])))))
        u = np.clip(u, [0., -c.steer_max], [cap, c.steer_max])
        limits = c.dt*np.array([c.acceleration, c.steer_rate])
        return last + np.clip(u-last, -limits, limits)


@dataclass
class DecisionPoint:
    trail_index: int
    xy: np.ndarray
    heading: float
    alternatives: tuple


class RouteRecovery:
    """Scan-local arc search and temporary world-frame branch memory."""
    def __init__(self, c):
        self.c = c
        self.trail = []
        self.decisions = []
        self.penalties = []  # (origin, failed departure heading, trail tree, expiry tick)
        self.retreat = None
        self.cursor = 0
        self.resumed = False

    def visit(self, state):
        if not self.trail or norm(self.trail[-1]-state[:2]) >= .18:
            self.trail.append(state[:2].copy())

    def rank(self, state, goal, terrain, tick):
        c = self.c
        self.penalties = [p for p in self.penalties if tick < p[3]]
        dist = norm(goal-state[:2])
        stride = min(c.stride_limit, dist)
        # Score a short attainable target and the visible continuation of the same turn.
        # A radius-limited arc leads into a straight tangent after one stride.
        distances = np.arange(0., c.route_lookahead+.001, .15)
        kmax = np.tan(c.steer_max)/c.wheelbase
        bearing = wrap(np.arctan2(*(goal-state[:2])[::-1])-state[2])
        aimed = np.clip(2*np.sin(bearing)/max(stride,.1), -kmax, kmax)
        curves = np.unique(np.r_[np.linspace(-kmax, kmax, 17), aimed])
        ranked = []
        for k in curves:
            def positions(ds):
                turn = np.minimum(ds, stride)
                angle = k*turn
                arc = turn*np.sinc(angle/(2*np.pi))
                xy = np.column_stack((arc*np.cos(angle/2), arc*np.sin(angle/2)))
                xy += (ds-turn)[:, None]*np.column_stack((np.cos(angle), np.sin(angle)))
                return state[:2] + xy @ rotation(state[2]).T
            path = positions(distances)
            margins = terrain.margins(path,state[2]+k*np.minimum(distances,stride))
            blocked = np.flatnonzero(margins < .10)
            count = int(blocked[0]) if len(blocked) else len(path)
            if count == 0 or distances[count-1] < stride:
                continue
            target = positions(np.array([stride]))[0]
            heading = state[2]+k*stride
            if abs(bearing) < np.pi/2 and dist <= c.stride_limit and terrain.path(state[:2], goal) is not None:
                if abs(k-aimed) < 1e-8:
                    target = goal.copy()
            usable = min(distances[count-1], max(stride, dist))
            end = positions(np.array([usable]))[0]
            # Finite preview approximates future goal progress; reward clearance only
            # within the observed corridor. All rejected cells remain hard constraints.
            terms = terrain.terms(path[:count:3], state[2]+k*np.minimum(distances[:count:3],stride))
            cost = (norm(goal-end) + .22*(TERRAIN_WEIGHTS @ terms.max(axis=0)**2)
                    + .25*abs(k)*stride + 2.5*max(0., 2.-margins[:count].min())**2)
            for origin, failed, failed_trail, _ in self.penalties:
                # Penalize future overlap with the driven branch. Ignore the shared
                # stem near the fork, where every departure must start.
                preview = path[:count:2]
                separation = failed_trail.query(preview)[0]
                overlap = np.maximum(0., 1.-separation/(1.5*c.stride_limit))
                beyond_fork = norm(preview-origin) > .75*c.stride_limit
                cost += 12.*.30*np.sum(overlap*beyond_fork)
                influence = max(0., 1.-norm(state[:2]-origin)/c.stride_limit)
                angle_weight = max(0., 1.-abs(wrap(heading-failed))/.65)
                cost += 45.*influence*angle_weight
            ranked.append((float(cost), target, heading, end))
        return sorted(ranked, key=lambda candidate: candidate[0])

    def remember(self, state, chosen, ranked):
        _, _, selected, endpoint = chosen
        if any(tree.query(state[:2])[0] <= self.c.stride_limit or
               norm(origin-state[:2]) < self.c.stride_limit
               for origin, _, tree, _ in self.penalties):
            return
        # Record only forks with visibly distinct continuations beyond the next goal.
        alternatives = tuple(h for _, _, h, end in ranked
                             if abs(wrap(h-selected)) > .50
                             and norm(end-state[:2]) > 2*self.c.stride_limit
                             and norm(end-endpoint) > self.c.width+self.c.clearance)
        if not alternatives:
            return
        if self.decisions and norm(state[:2]-self.decisions[-1].xy) < self.c.stride_limit:
            return
        self.decisions.append(DecisionPoint(len(self.trail)-1, state[:2].copy(), selected, alternatives))

    def begin_retreat(self, state, tick):
        # Prefer the most recent decision with enough travelled distance to change course.
        while self.decisions:
            point = self.decisions.pop()
            if norm(state[:2]-point.xy) < .8:
                continue
            trail = np.array(self.trail[point.trail_index:] + [state[:2].copy()])
            self.penalties.append((point.xy, point.heading, cKDTree(trail),
                                   tick+self.c.branch_memory_ticks))
            self.retreat = point
            self.cursor = len(self.trail)-1
            return True
        return False

    def backtrack(self, state, last, terrain, tick, diagnostics=None):
        c, point = self.c, self.retreat
        remaining = norm(state[:2]-point.xy)
        if remaining <= .26 and abs(last[0]) <= c.acceleration*c.dt:
            origin, heading, tree, _ = self.penalties[-1]
            self.penalties[-1] = (origin, heading, tree, tick+c.branch_memory_ticks)
            self.trail = self.trail[:point.trail_index+1]
            self.retreat = None
            self.resumed = True
            return np.zeros(2), "decision_reached"
        while self.cursor > point.trail_index and norm(state[:2]-self.trail[self.cursor]) < .70:
            self.cursor -= 1
        waypoint = self.trail[self.cursor]
        delta = (waypoint-state[:2]) @ rotation(state[2])
        if diagnostics is not None:
            diagnostics["retreat_pose_margin_m"] = float(terrain.margins(state[:2],state[2])[0])
        if delta[0] >= 0:
            if diagnostics is not None:
                diagnostics["retreat_guard"] = "waypoint_not_behind"
            return np.zeros(2), "retreat_blocked"
        if c.legacy_retreat and terrain.path(state[:2], waypoint) is None:
            if diagnostics is not None:
                diagnostics["retreat_guard"] = "legacy_waypoint_path"
            return np.zeros(2), "retreat_blocked"
        curvature = 2*delta[1]/max(.01, delta@delta)
        desired = np.clip(np.arctan(c.wheelbase*curvature), -c.steer_max, c.steer_max)
        steer = last[1] + np.clip(desired-last[1], -c.steer_rate*c.dt, c.steer_rate*c.dt)
        target_speed = -min(c.reverse_speed, np.sqrt(2*c.acceleration*max(0.,remaining-.20)),
                            norm(delta)/c.dt)
        speed = last[0] + np.clip(target_speed-last[0], -c.acceleration*c.dt,c.acceleration*c.dt)
        control = np.array([speed, steer])
        nxt = step(state, control, c)
        samples = np.linspace(state[:2], nxt[:2], 5)
        reserve = norm(nxt[:2]-state[:2])/8
        surplus = float(np.min(terrain.margins(samples,np.linspace(state[2],nxt[2],len(samples)))) - reserve)
        if diagnostics is not None:
            diagnostics["retreat_swept_surplus_m"] = surplus
        if surplus < 0:
            if diagnostics is not None:
                diagnostics["retreat_guard"] = "next_motion_clearance"
            return np.zeros(2), "retreat_blocked"
        return control, "backtrack"


def brake(last, c):
    """One admissible step toward rest."""
    control = last.copy()
    moving = slice(0, 2) if len(last) == 3 else slice(0, 1)
    control[moving] -= np.clip(control[moving], -c.acceleration*c.dt, c.acceleration*c.dt)
    if len(last) == 3:
        control[2] -= np.clip(control[2], -c.yaw_accel*c.dt, c.yaw_accel*c.dt)
    return control


def holonomic(state, target, last, c, cap):
    """Mecanum velocity toward a point. The body keeps its heading."""
    delta = (target-state[:2]) @ rotation(state[2])
    wanted = 2.*delta
    wanted *= min(1., cap/max(norm(wanted), 1e-9))
    wanted = np.clip(wanted, [c.v_min, -c.vy_max], [c.v_max, c.vy_max])
    control = brake(last, c)
    control[:2] = last[:2] + np.clip(wanted-last[:2], -c.acceleration*c.dt, c.acceleration*c.dt)
    return control


def terminal_feedback(state, target, last, c):
    """Numerical kappa_f for the virtual bicycle or mecanum base. Caller checks swept terrain."""
    delta = target-state[:2]
    distance = norm(delta)
    if distance <= 1e-6:
        return None
    if len(last) == 3:
        control = holonomic(state, target, last, c, c.v_max)
        remain = norm(step(state, control, c)[:2]-target)
        return None if remain >= distance-1e-8 else control
    error = wrap(np.arctan2(delta[1], delta[0])-state[2])
    # Pure pursuit curvature, with a proportional longitudinal approach.
    steer = np.arctan2(2*c.wheelbase*np.sin(error), distance)
    steer = np.clip(steer, -c.steer_max, c.steer_max)
    steer = np.clip(steer, last[1]-c.steer_rate*c.dt, last[1]+c.steer_rate*c.dt)
    desired = np.clip(2.*distance*np.cos(error), c.v_min, c.v_max)
    speed = np.clip(desired, last[0]-c.acceleration*c.dt, last[0]+c.acceleration*c.dt)
    control = np.array([speed, steer])
    remain = norm(step(state, control, c)[:2]-target)
    if not np.isfinite(remain) or remain >= distance-1e-8:
        return None
    return control


class Navigator:
    """One tick consumes an XYZ LiDAR scan, sensor pose [x,y,z,yaw], and robot [x,y,yaw]."""
    def __init__(self, goal, mode, c):
        if c.schedule == "paper" and (c.recovery or c.always_update or not c.gp_correction):
            raise ValueError("Paper schedule requires KL scheduling, GP reconstruction and no recovery")
        self.goal, self.mode, self.c = np.asarray(goal, float), mode, c
        gp_config = c if mode == "adaptive" else replace(c, retain_scans=1, forget=1.)
        self.gp, self.pid = SparseTerrainGP(gp_config), PID()
        self.buffer = deque()
        self.active_goal = None
        self.preview = None
        self.hold_ticks = 0
        self.held_input = np.zeros(c.inputs)
        self.last = np.zeros(c.inputs)
        self.trail, self.departures, self.penalised = [], [], []
        self.retreat = None
        self.counts = Counter()
        self.tick = 0
        self.recent_elevations = deque(maxlen=c.elevation_history)
        self.routes = RouteRecovery(c) if c.recovery else None

    def act(self, scan, sensor, state):
        c, gp = self.c, self.gp
        self.tick += 1
        record = dict(tick=self.tick, kl=None, gp_update=0, solve=0, event="", sub_x=None,
                      sub_y=None, clearance_m=None, retreat_pose_margin_m=None, retreat_swept_surplus_m=None, retreat_guard="")
        def stop(reason):
            self.buffer.clear()
            self.hold_ticks = 0
            self.last = np.zeros(c.inputs)
            record["event"] = reason
            return self.last.copy(), record
        if self.routes is not None:
            record.update(route_event="", checkpoint_x=None, checkpoint_y=None, saved_alternatives=None, candidate_count=0,
                          direct_clear_m=None, low_return_m=None, departure_deg=None, goal_offset_deg=None,
                          preview_x=None, preview_y=None, branch_penalties=0)
        capturing = norm(state[:2]-self.goal) <= c.tolerance
        if capturing and norm(self.last[:2 if c.mecanum else 1]) <= c.acceleration*c.dt:
            # Speed reaches zero within one admissible increment; steering can relax later.
            self.buffer.clear()
            self.last[:2 if c.mecanum else 1] = 0.
            record["event"] = "goal"
            return self.last.copy(), record
        scan = np.asarray(scan, float)
        if scan.ndim != 2 or scan.shape[1] != 3:
            raise ValueError("scan must have shape (n, 3)")
        r = norm(scan)
        scan = scan[np.isfinite(r) & (r > .1) & (r <= c.range_max)]
        if len(scan) < 10:
            return stop("insufficient_scan")
        world = to_world(scan, sensor)
        if c.local_gp:
            world = world[np.abs(world[:, :2]-state[:2]).max(axis=1) <= c.grid_extent]
            if len(world) < 10:
                return stop("insufficient_scan")
        first = gp.anchor is None
        if not first:
            score, predicted, trusted = gp.observe(world)
            record["kl"] = score
        update = first or c.always_update or self.mode != "adaptive" or record["kl"] > c.kl_threshold
        if update:
            gp.fit(world, sensor, self.tick)
            _, predicted, trusted = gp.observe(world)
            self.counts["gp_updates"] += 1
            record["gp_update"] = 1
        terrain = LocalTerrain(world, predicted, trusted, state, c, self.recent_elevations)
        if getattr(self, "capture_terrain", False):
            self.last_terrain = terrain
            self.last_world = world
        if c.elevation_history:
            self.recent_elevations.append(world.copy())
        routes = self.routes
        if routes is not None and not capturing:
            direction = (self.goal-state[:2])/norm(self.goal-state[:2])
            distances = np.linspace(0., min(c.route_lookahead, norm(self.goal-state[:2])), 81)
            blocked = np.flatnonzero(terrain.margins(state[:2]+distances[:,None]*direction) < .10)
            record["direct_clear_m"] = float(distances[max(0,blocked[0]-1)] if len(blocked) else distances[-1])
            rel = world[:, :2]-state[:2]
            along = rel @ direction
            across = abs(rel[:,0]*direction[1]-rel[:,1]*direction[0])
            local = to_sensor(world, gp.anchor)
            below = local[:,2] - (local[:,:2] @ gp.plane[:2]+gp.plane[2]) < -c.step_max
            low = below & (along>0.) & (across<=terrain.radius)
            if np.any(low):
                record["low_return_m"] = float(np.min(along[low]))
        if c.retrace and (not self.trail or norm(self.trail[-1]-state[:2]) >= .3):
            self.trail.append(state[:2].copy())
        def recover(reason):
            if c.retrace:
                if self.retreat is not None:
                    self.retreat = None
                while self.departures:
                    point, chosen, index = self.departures.pop()
                    if norm(state[:2]-point) < 2*c.tolerance:
                        self.penalised.append(chosen)
                        continue
                    self.penalised.append(chosen)
                    self.retreat = (point, index, len(self.trail)-1)
                    return stop("begin_retreat")
            if routes is not None and routes.begin_retreat(state, self.tick):
                record.update(route_event=reason, checkpoint_x=routes.retreat.xy[0],
                              checkpoint_y=routes.retreat.xy[1], saved_alternatives=len(routes.retreat.alternatives))
                return stop("begin_retreat")
            return stop(reason)
        invalidated = False
        # Eqs. 21-22: an interval ends inside the goal tolerance of its subgoal.
        arrived = (c.continue_on_arrival and self.active_goal is not None and not capturing
                   and norm(state[:2]-self.active_goal) <= c.tolerance)
        if routes is not None and routes.retreat is None:
            routes.visit(state)
            if self.buffer and not capturing:
                next_pos = step(state, self.buffer[0], c)[:2]
                invalidated = (terrain.path(state[:2], next_pos) is None or
                               terrain.path(state[:2], self.active_goal) is None)
        if routes is not None and routes.retreat is not None:
            self.buffer.clear()
            self.active_goal = routes.retreat.xy.copy()
            record.update(checkpoint_x=self.active_goal[0], checkpoint_y=self.active_goal[1])
            control, reason = routes.backtrack(state, self.last, terrain, self.tick, record)
            if reason in ("decision_reached", "retreat_blocked"):
                return stop(reason)
            self.buffer.append(control)
        elif capturing:
            reason = "goal_braking"
            self.buffer.clear()
            self.active_goal = self.goal.copy()
            control = brake(self.last, c)
            self.buffer.append(control)
        elif self.retreat is not None:
            point, index, cursor = self.retreat
            self.buffer.clear()
            if norm(state[:2]-point) <= c.tolerance:
                del self.trail[index+1:]
                self.retreat, self.active_goal = None, None
                return stop("decision_reached")
            while cursor > index and norm(state[:2]-self.trail[cursor]) < .7:
                cursor -= 1
            self.retreat = (point, index, cursor)
            self.active_goal = self.trail[cursor].copy()
            control = holonomic(state, self.active_goal, self.last, c, c.reverse_speed)
            self.buffer.append(control)
            reason = "backtrack"
        elif (self.mode == "adaptive" and c.schedule == "paper" and not update
              and not arrived and self.active_goal is not None
              and norm(state[:2]-self.active_goal) <= c.terminal_radius):
            # Eq. 14 terminal branch. No model update or new subgoal is implied.
            self.buffer.clear()
            control = terminal_feedback(state, self.active_goal, self.last, c)
            if control is None and not c.continue_on_arrival:
                return stop("terminal_stalled")
            if control is None:
                # kappa_f cannot close the gap: brake and close this interval.
                control = brake(self.last, c)
                self.active_goal = state[:2].copy()
            self.buffer.append(control)
            reason = "terminal_feedback"
        elif (self.mode == "adaptive" and c.schedule == "paper" and not update and not self.buffer
              and not arrived and not (c.continue_on_arrival and self.hold_ticks <= 0)):
            # Eq. 14, corrected to index Nc-1. Never extend the hold past Np.
            if self.hold_ticks <= 0:
                return stop("horizon_expired")
            self.hold_ticks -= 1
            self.buffer.append(self.held_input.copy())
            reason = "paper_hold"
        elif update or not self.buffer or invalidated or arrived:
            reason = "initial" if first else ("update" if update else
                                              ("next_subgoal" if arrived else "buffer_expired"))
            if invalidated:
                reason = "route_invalidated"
            self.buffer.clear()
            if routes is None and c.ranked_subgoals and c.schedule == "paper":
                ranked = [(0., g, state[2], g) for g in
                          paper_subgoal(state, self.goal, self.active_goal, terrain, c, True, self.penalised)]
            elif routes is None:
                target = subgoal(state, self.goal, self.active_goal, terrain, c)
                ranked = [] if target is None else [(0., target, state[2], target)]
            else:
                ranked = routes.rank(state, self.goal, terrain, self.tick)
                record["candidate_count"] = len(ranked)
            if not ranked:
                return recover("no_feasible_subgoal")
            for candidate in ranked:
                _, target, heading, preview = candidate
                if self.mode == "pid":
                    self.buffer.append(self.pid.command(state, target, self.last, c))
                else:
                    self.counts["solver_calls"] += 1
                    record["solve"] += 1
                    controls = solve_nmpc(state, target, self.last, terrain, c)
                    if controls is None:
                        self.counts["solver_failures"] += 1
                        continue
                    self.buffer.extend(controls[:c.reuse_ticks])
                    self.held_input = controls[c.reuse_ticks-1].copy()
                    self.hold_ticks = c.horizon-c.reuse_ticks
                self.active_goal = target
                if c.retrace and (not self.departures or norm(self.departures[-1][0]-state[:2]) >= 2*c.tolerance):
                    self.departures.append((state[:2].copy(), target.copy(), len(self.trail)-1))
                if routes is not None:
                    relative_goal = np.arctan2(*(self.goal-state[:2])[::-1])
                    relative_target = np.arctan2(*(target-state[:2])[::-1])
                    record["goal_offset_deg"] = float(np.rad2deg(wrap(relative_target-relative_goal)))
                    self.preview = preview
                    routes.remember(state, candidate, ranked)
                    record["departure_deg"] = float(np.rad2deg(wrap(heading-state[2])))
                    if routes.resumed:
                        record["route_event"] = "reranked_after_retreat"
                        routes.resumed = False
                break
            else:
                return recover("infeasible_nmpc")
        else:
            reason = "reuse"

        record["sub_x"], record["sub_y"] = self.active_goal
        control = self.buffer.popleft()
        nxt = step(state, control, c)
        # Recheck the entire next move against this tick's scan, including on reuse.
        samples = np.linspace(state[:2], nxt[:2], 5)
        margin = np.min(terrain.margins(samples,np.linspace(state[2],nxt[2],len(samples))))
        record["clearance_m"] = float(margin+c.clearance)
        lat = (norm(control[:2])*abs(control[2]) if c.mecanum else
               abs(control[0]**2*np.tan(control[1])/c.wheelbase))
        if margin < norm(nxt[:2]-state[:2])/8 or lat > c.lateral_accel+1e-5:
            if routes is not None and routes.retreat is not None:
                return stop("retreat_blocked")
            return recover("motion_rejected")
        record["event"] = reason
        if routes is not None:
            record["branch_penalties"] = len(routes.penalties)
            if self.preview is not None and routes.retreat is None:
                record["preview_x"], record["preview_y"] = self.preview
        if reason in ("reuse", "paper_hold"):
            self.counts["reused_commands"] += 1
        self.last = control.copy()
        return control, record


MOVING = ("next_subgoal", "terminal_feedback", "route_invalidated", "begin_retreat", "backtrack", "decision_reached", "initial", "update", "buffer_expired", "reuse", "goal_braking", "paper_hold")


def simulate(scene, mode, seed, ticks, goal, c, start_state=None):
    sim = SyntheticLidar(scene, seed, c)
    nav = Navigator(goal, mode, c)
    state = np.zeros(3) if start_state is None else start_state.copy()
    assert not (c.mecanum and mode == "pid"), "PID baseline is bicycle only"
    rows = []
    status = "tick_limit"
    previous = state.copy()
    error = np.zeros(2)
    odometry = np.random.default_rng([seed, 495])
    for _ in range(ticks):
        next_error = error + odometry.normal(0., c.odom_step_std, 2) if rows and c.odom_step_std else error
        estimate = state.copy()
        estimate[:2] += next_error
        if c.scan_sectors > 1:
            scan, sensor = sim.rolling_scan(previous, state, error, next_error)
        else:
            scan, sensor = sim.scan(state)
            sensor[:2] += next_error
        previous, error = state.copy(), next_error
        start = time.perf_counter()
        u, row = nav.act(scan, sensor, estimate)
        elapsed = 1000*(time.perf_counter()-start)
        row.update(actual_yaw_end=step(state,u,c)[2] if row["event"] in MOVING else state[2], x=state[0], y=state[1], yaw=state[2],
                   speed=float(norm(u[:2])) if c.mecanum else u[0], steer=0. if c.mecanum else u[1], compute_ms=elapsed)
        if c.mecanum:
            row.update(vx=u[0], vy=u[1], omega=u[2])
        rows.append(row)
        if row["event"] not in MOVING:
            status = row["event"]
            break
        state = step(state, u, c)
    if status == "goal" and norm(goal-state[:2]) > c.tolerance:
        status = "estimated_goal_only"
    summary = dict(scene=scene, mode=mode, status=status, ticks=len(rows),
                   sim_seconds=sum(r["event"] in MOVING
                                   for r in rows)*c.dt,
                   final_xy=state[:2].tolist(), goal_error_m=float(norm(goal-state[:2])),
                   path_m=float(sum(abs(r["speed"])*c.dt for r in rows)),
                   gp_updates=nav.counts["gp_updates"], solver_calls=nav.counts["solver_calls"],
                   solver_failures=nav.counts["solver_failures"],
                   reused_commands=nav.counts["reused_commands"],
                   mean_compute_ms=float(np.mean([r["compute_ms"] for r in rows])))
    if c.recovery:
        summary.update(retreats=sum(r["event"]=="begin_retreat" for r in rows),
                       rerankings=sum(r["route_event"]=="reranked_after_retreat" for r in rows),
                       reverse_m=float(sum(max(0.,-r["speed"])*c.dt for r in rows)))
    if isinstance(scene, MiniArena):
        # Evaluate geometry after control has finished and convert logs to miniature SI units.
        xy = np.array([[r["x"], r["y"]] for r in rows] + [state[:2].tolist()])/ARENA_SCALE
        gaps = norm(np.diff(xy, axis=0))
        body = c.body_radius/ARENA_SCALE
        clearance = np.min(scene.clearance(xy)) - body - .5*gaps.max()
        scores = [r["kl"] for r in rows if r["kl"] is not None]
        summary.update(scene=f"map-{scene.number:02d}", footprint_clearance_lower_bound_m=float(clearance),
                       required_clearance_m=c.clearance/ARENA_SCALE,
                       kl_threshold=c.kl_threshold, kl_above_threshold=sum(v > c.kl_threshold for v in scores),
                       observed_kl_max=max(scores, default=None), scale_ratio=ARENA_SCALE,
                       goal_tolerance_m=c.tolerance/ARENA_SCALE)
        summary["final_xy"] = xy[-1].tolist()
        for key in ("goal_error_m", "path_m", "reverse_m"):
            if key in summary:
                summary[key] /= ARENA_SCALE
        for r in rows:
            for key in ("x", "y", "speed", "vx", "vy", "sub_x", "sub_y", "clearance_m", "checkpoint_x",
                        "retreat_pose_margin_m", "retreat_swept_surplus_m", "checkpoint_y", "direct_clear_m", "low_return_m", "preview_x", "preview_y"):
                if r.get(key) is not None:
                    r[key] /= ARENA_SCALE
    return summary, rows


def carla_run(host, port, role, mode, ticks, goal, c):
    """Run on a dedicated, already loaded CARLA world with a stationary ego vehicle."""
    import queue
    try:
        import carla
    except ImportError as exc:
        raise SystemExit("Install the Python client matching your CARLA server.") from exc

    client = carla.Client(host, port)
    client.set_timeout(10.)
    world = client.get_world()
    matches = [a for a in world.get_actors().filter("vehicle.*")
               if a.attributes.get("role_name") == role]
    if len(matches) != 1:
        raise ValueError(f"Expected one vehicle with role {role!r}; found {len(matches)}.")
    vehicle = matches[0]
    if vehicle.get_velocity().length() > .2:
        raise ValueError("Start the CARLA experiment with the ego vehicle stationary.")
    # Use the actual bounding box to avoid checking a demo footprint on a larger car.
    box = vehicle.bounding_box
    wheels = vehicle.get_physics_control().wheels
    if len(wheels) != 4:
        raise ValueError("This adapter expects a four-wheel Ackermann vehicle.")
    local_from_world = np.asarray(vehicle.get_transform().get_inverse_matrix())
    wheel_xyz = np.array([[w.position.x, w.position.y, w.position.z] for w in wheels])*.01
    wheel_local = wheel_xyz @ local_from_world[:3, :3].T + local_from_world[:3, 3]
    measured_base = float(np.ptp(wheel_local[:, 0]))
    if measured_base <= .3 or measured_base > 2*box.extent.x:
        raise ValueError("CARLA wheel coordinates did not give a plausible wheelbase.")
    c = replace(c, wheelbase=measured_base, width=2*(box.extent.y + abs(box.location.y)),
                length=2*(box.extent.x + abs(box.location.x)))
    nav = Navigator(goal, mode, c)
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = c.dt/5
    sensor = None
    rows = []
    distance = 0.
    last_xy = None
    status = "tick_limit"
    try:
        world.apply_settings(settings)
        bp = world.get_blueprint_library().find("sensor.lidar.ray_cast")
        for name, value in {"channels":128, "points_per_second":100000, "range":c.range_max,
                            "rotation_frequency":25, "upper_fov":10., "lower_fov":-85.,
                            "sensor_tick":0.}.items():
            bp.set_attribute(name, str(value))
        mount = carla.Transform(carla.Location(z=c.sensor_height))
        sensor = world.spawn_actor(bp, mount, attach_to=vehicle)
        packets = queue.Queue()
        sensor.listen(packets.put)
        recent = deque(maxlen=2)
        for tick in range(ticks):
            # Five 20 ms physics ticks per control decision. Register the last two half spins.
            for _ in range(5):
                frame = world.tick()
                packet = packets.get(timeout=5.)
                while packet.frame < frame:
                    packet = packets.get(timeout=5.)
                if packet.frame != frame:
                    raise RuntimeError("CARLA sensor frame mismatch; check for another tick client.")
                pts = np.frombuffer(packet.raw_data, dtype=np.float32).reshape(-1, 4)[:, :3]
                matrix = np.asarray(packet.transform.get_matrix())
                recent.append(pts @ matrix[:3, :3].T + matrix[:3, 3])
            measured = vehicle.get_transform()
            xy = [measured.location.x, measured.location.y]
            state = np.array([*xy, math.radians(measured.rotation.yaw)])
            pose = np.r_[matrix[:3, 3], math.radians(packet.transform.rotation.yaw)]
            if last_xy is not None:
                distance += norm(state[:2]-last_xy)
            last_xy = state[:2].copy()
            scan = to_sensor(np.vstack(recent), pose)
            start = time.perf_counter()
            u, row = nav.act(scan, pose, state)
            row.update(actual_yaw_end=step(state,u,c)[2] if row["event"] in MOVING else state[2], x=state[0], y=state[1], yaw=state[2], speed=u[0], steer=u[1],
                       compute_ms=1000*(time.perf_counter()-start))
            rows.append(row)
            if row["event"] not in MOVING:
                status = row["event"]
                break
            vehicle.apply_ackermann_control(carla.VehicleAckermannControl(
                steer=float(u[1]), speed=float(u[0]), steer_speed=c.steer_rate))
    finally:
        try:
            vehicle.apply_control(carla.VehicleControl(brake=1.))
            world.tick()
        finally:
            try:
                if sensor is not None:
                    sensor.stop()
                    sensor.destroy()
            finally:
                world.apply_settings(original)
    return dict(scene=world.get_map().name, mode=mode, status=status, ticks=len(rows),
                sim_seconds=c.dt*len(rows), final_xy=last_xy.tolist(), path_m=float(distance),
                goal_error_m=float(norm(last_xy-goal)), gp_updates=nav.counts["gp_updates"],
                solver_calls=nav.counts["solver_calls"], solver_failures=nav.counts["solver_failures"],
                reused_commands=nav.counts["reused_commands"],
                mean_compute_ms=float(np.mean([r["compute_ms"] for r in rows]))), rows


def self_test():
    c = Config()
    for number in range(1, len(ARENA_LAYOUTS)+1):
        arena = MiniArena(number)
        for seed in (0, 7, 2026):
            start, goal = arena.endpoints(seed)
            arena.validate(start, goal, c)
            assert np.array_equal(start, MiniArena(number).endpoints(seed)[0])
        assert not np.array_equal(start, arena.endpoints(7)[0])
        assert not np.isfinite(arena.height(-.1, .5))
    print("PASS: twenty bounded terrain maps and seeded endpoints.")
    s = np.array([2., 1., 1.])
    assert np.allclose(step(s, [0., .5], c), s)
    assert np.allclose(step(np.array([0., 0., np.pi/2]), [2., 0.], c), [0., .2, np.pi/2])
    controls = np.tile([2., .3], (8, 1))
    states = rollout(s, controls, c)
    for expected in states:
        s = step(s, controls[0], c)
        assert np.allclose(s, expected)
    sim = SyntheticLidar("flat", 0, c)
    state = np.zeros(3)
    scan, sensor = sim.scan(state)
    cloud = to_world(scan, sensor)
    assert np.allclose(to_sensor(cloud, sensor), scan)
    gp = SparseTerrainGP(c)
    gp.fit(cloud, sensor, 1)
    score, pred, trusted = gp.observe(cloud)
    shifted = sensor.copy()
    shifted[0] += .4
    shifted[3] += .6
    assert np.isclose(score, gp.observe(to_world(to_sensor(cloud, shifted), shifted))[0])
    assert gp.observe(to_world(scan*.6, sensor))[0] > score
    assert len(gp.inducing) <= c.inducing_max
    # With all training locations inducing, a Gaussian variational GP matches dense GPR.
    small = SparseTerrainGP(c)
    sample = cloud[::240]
    small.fit(sample, sensor, 1)
    angles, radii = spherical(to_sensor(sample, sensor))
    K = small.kernel(angles, angles)
    prior = small.prior(angles) + small.bias
    noisy = K+c.noise**2*np.eye(len(K))
    expected_mean = prior + K @ np.linalg.solve(noisy, c.range_max-radii-prior)
    expected_var = np.diag(K-K @ np.linalg.solve(noisy, K))
    mu, var = small.predict(angles)
    assert np.allclose(mu, expected_mean, atol=1e-4)
    assert np.allclose(var, expected_var, atol=1e-5)
    field = LocalTerrain(cloud, pred, trusted, state, c)
    assert field.path(state[:2], np.array([3., 0.])) is not None
    keep = ~((cloud[:, 0] > 1.5) & (cloud[:, 0] < 4.0))
    hole = LocalTerrain(cloud[keep], pred[keep], trusted[keep], state, c)
    assert hole.path(state[:2], np.array([5., 0.])) is None
    nav = Navigator([15., 0.], "adaptive", c)
    u, record = nav.act(np.empty((0, 3)), sensor, state)
    assert record["event"] == "insufficient_scan" and not np.any(u)
    # Exercise the recovery state machine on real accepted/rejected scan rasters.
    recovery_config = replace(c, recovery=True)
    routes = RouteRecovery(recovery_config)
    assert not routes.begin_retreat(state, 1)
    routes.visit(state)
    candidates = routes.rank(state, np.array([16., 0.]), field, 1)
    routes.remember(state, candidates[0], candidates)
    assert routes.decisions
    later = np.array([2., 0., 0.])
    for x in np.arange(.2, 2.01, .2):
        routes.visit(np.array([x, 0., 0.]))
    assert routes.begin_retreat(later, 2)
    u, event = routes.backtrack(later, np.zeros(2), hole, 3)
    assert event == "retreat_blocked" and np.allclose(u, 0.)
    u, event = routes.backtrack(later, np.zeros(2), field, 3)
    assert event == "backtrack" and u[0] < 0.
    _, event = routes.backtrack(state, np.zeros(2), field, 5)
    assert event == "decision_reached" and routes.retreat is None
    reranked = routes.rank(state, np.array([16., 0.]), field, 6)
    assert abs(wrap(reranked[0][2]-candidates[0][2])) > .3
    expired = routes.rank(state, np.array([16., 0.]), field, 5+c.branch_memory_ticks)
    assert not routes.penalties and np.allclose(expired[0][1], candidates[0][1])
    print("PASS: fork memory, reverse clearance, reranking, penalty expiry.")
    print("PASS: dynamics, coordinate frames, sparse posterior, KL direction response, "
          "footprint corridor, unknown gap, empty scan.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=["flat", "rolling", "ditch", "obstacle", "ditch-passage", "dead-end"])
    parser.add_argument("--map", choices=["random", *(str(i) for i in range(1, len(ARENA_LAYOUTS)+1))],
                        help="2 m arena: random (default) or fixed map number 1..10")
    parser.add_argument("--map-seed", type=int, help="Replay map selection and random endpoints")
    parser.add_argument("--terrain-only", action="store_true", help="Generate and validate all twenty arenas without driving")
    parser.add_argument("--calibrate-kl", action="store_true", help="With --terrain-only, score repeat and displaced scans")
    parser.add_argument("--mode", choices=["adaptive", "continuous", "pid", "compare"], default="adaptive")
    parser.add_argument("--recovery", action=argparse.BooleanOptionalAction, default=None, help="Use scan-ranked arcs and decision-point backtracking")
    parser.add_argument("--schedule", choices=["guarded", "paper"], default="guarded",
                        help="Replan on buffer exhaustion, or use a bounded Eq. 14 hold")
    parser.add_argument("--lookahead", type=float, default=None,
                        help="Maximum local recovery preview distance in metres")
    parser.add_argument("--goal", type=float, nargs=2, default=None, metavar=("X","Y"))
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--elevation-history", type=int, choices=range(9), default=0, help="Number of prior scans contributing a local elevation variance veto")
    parser.add_argument("--legacy-retreat", action="store_true", help="Replay the original waypoint-path gate")
    parser.add_argument("--no-gp-correction", action="store_true", help="Disable GP displacement only; retain fit, trust and trigger")
    parser.add_argument("--odom-step-std", type=float, default=0., help="Synthetic odometry random walk per tick, internal metres per horizontal axis")
    parser.add_argument("--heading-aware", action="store_true", help="Enforce heading-specific terrain pitch and roll constraints")
    parser.add_argument("--scan-sectors", type=int, default=1, choices=(1, 2, 4, 8), help="2 or more enables rolling acquisition, terrain attitude and IMU leveling")
    parser.add_argument("--always-update", action="store_true", help="Refit the adaptive GP on every eligible scan, retaining adaptive memory")
    parser.add_argument("--range-jitter", type=float, default=.012, help="Synthetic range noise standard deviation in internal full-scale metres")
    parser.add_argument("--dropout", type=float, default=0., help="Probability of dropping each synthetic return")
    parser.add_argument("--ticks", type=int, help="Tick limit (500 for miniature maps and dead-end, 200 otherwise)")
    parser.add_argument("--kl", type=float, default=None, help="Mean forward KL threshold (arenas 375, full-size demo 5)")
    parser.add_argument("--tolerance", type=float, default=None)
    parser.add_argument("--output", type=Path, help="Directory for per-tick CSV and summary JSON")
    parser.add_argument("--plot", action="store_true", help="Write a path and KL plot under --output")
    parser.add_argument("--carla-host", help="Connect to a dedicated CARLA simulation server")
    parser.add_argument("--carla-port", type=int, default=2000)
    parser.add_argument("--ego-role", default="hero")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.odom_step_std < 0 or not np.isfinite(args.odom_step_std):
        parser.error("odometry noise must be finite and nonnegative")
    if (args.carla_host or args.terrain_only) and (args.odom_step_std or args.scan_sectors > 1):
        parser.error("synthetic pose faults apply to driving simulations")
    if not (np.isfinite(args.range_jitter) and args.range_jitter >= 0 and 0 <= args.dropout <= 1):
        parser.error("range jitter must be finite and nonnegative; dropout must be in [0, 1]")
    if (args.carla_host or args.terrain_only) and (args.range_jitter != .012 or args.dropout):
        parser.error("sensor fault options apply to synthetic driving runs")
    if args.plot and args.output is None:
        parser.error("--plot requires --output")
    if args.seed < 0 or (args.map_seed is not None and args.map_seed < 0):
        parser.error("seeds must be nonnegative")
    if args.self_test:
        self_test()
        return
    if (args.map is not None or args.map_seed is not None or args.terrain_only) and (
            args.scene is not None or args.carla_host or args.goal is not None):
        parser.error("map experiments draw their own endpoints; use --scene or --carla-host separately")
    if args.calibrate_kl and not args.terrain_only:
        parser.error("--calibrate-kl requires --terrain-only")
    if args.terrain_only and args.map is not None:
        parser.error("--terrain-only generates the map suite")
    arena = None
    map_info = {}
    start_state = None
    scale = 1.
    if args.scene is None and not args.carla_host and args.goal is None:
        map_seed = args.map_seed if args.map_seed is not None else int(np.random.SeedSequence().entropy)
        if args.terrain_only:
            inspect_arenas(map_seed, args.output, args.plot, args.calibrate_kl)
            return
        pick = args.map or "random"
        number = int(np.random.default_rng(map_seed).integers(1, len(ARENA_LAYOUTS)+1)) if pick == "random" else int(pick)
        arena = MiniArena(number, map_seed)
        start, goal = arena.endpoints(map_seed)
        scale = ARENA_SCALE
        start_state = np.r_[start*scale, np.arctan2(*(goal-start)[::-1])]
        args.goal = goal.tolist()
        map_info.update(arena_seed=map_seed, sensor_seed=args.seed)
    args.scene = args.scene or "rolling"
    if args.ticks is None:
        args.ticks = 500 if arena or args.scene == "dead-end" else 200
    if args.goal is None:
        args.goal = {"ditch-passage":[30., 0.], "dead-end":[49., 0.]}.get(args.scene, [16., 2.])
    lookahead = Config.route_lookahead if args.lookahead is None else args.lookahead*scale
    tolerance = Config.tolerance if args.tolerance is None else args.tolerance*scale
    if not np.isfinite(lookahead) or not Config.stride_limit <= lookahead <= Config.range_max:
        parser.error(f"--lookahead must be between {Config.stride_limit/scale:g} and {Config.range_max/scale:g} m")
    recovery = (arena is not None and args.schedule == "guarded") if args.recovery is None else args.recovery
    if recovery and args.schedule == "paper":
        parser.error("--recovery uses the guarded schedule")
    if args.kl is None:
        args.kl = ARENA_KL if arena else Config.kl_threshold
    if args.ticks < 1 or not np.isfinite([args.kl, tolerance, *args.goal]).all() or args.kl < 0 or tolerance <= 0:
        parser.error("use finite coordinates, ticks >= 1, KL >= 0 and tolerance > 0")
    if args.carla_host and args.mode == "compare":
        parser.error("reset the CARLA world to the same start before each individual mode")
    c = replace(Config(), kl_threshold=args.kl, tolerance=tolerance, schedule=args.schedule,
                recovery=recovery, legacy_retreat=args.legacy_retreat, gp_correction=not args.no_gp_correction,
                heading_aware=args.heading_aware, odom_step_std=args.odom_step_std, scan_sectors=args.scan_sectors, elevation_history=args.elevation_history, always_update=args.always_update, route_lookahead=lookahead, range_jitter=args.range_jitter, dropout=args.dropout)
    if arena:
        if tolerance/scale >= norm(goal-start):
            parser.error("the capture tolerance already covers this arena's start")
        map_info.update(arena.validate(start, goal, c))
        print(f"Map {arena.number}: {arena.name} | arena_seed={map_seed} | sensor_seed={args.seed}"
              f" | start={start.round(3)} m | goal={goal.round(3)} m", file=sys.stderr, flush=True)
    modes = ("adaptive", "continuous", "pid") if args.mode == "compare" else (args.mode,)
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
    for mode in modes:
        if args.carla_host:
            summary, rows = carla_run(args.carla_host, args.carla_port, args.ego_role, mode,
                                      args.ticks, np.array(args.goal), c)
        else:
            summary, rows = simulate(arena or args.scene, mode, args.seed, args.ticks, np.array(args.goal)*scale, c, start_state)
            summary.update(map_info, elevation_history=c.elevation_history, gp_correction=c.gp_correction, legacy_retreat=c.legacy_retreat, odom_step_std=c.odom_step_std, scan_sectors=c.scan_sectors, range_jitter_internal_m=c.range_jitter, dropout=c.dropout,
                           recovery=c.recovery, always_update=c.always_update, p95_compute_ms=float(np.percentile([r["compute_ms"] for r in rows], 95)),
                           over_budget_ticks=sum(r["compute_ms"] > 1000*c.dt for r in rows))
        print(json.dumps(summary, indent=2), flush=True)
        if args.output:
            stem = f"{'carla' if args.carla_host else args.scene}_{mode}"
            if arena:
                stem = f"map-{arena.number:02d}_s{map_seed}_lidar{args.seed}_{mode}"
            if c.recovery:
                stem += "_recovery"
            (args.output/f"{stem}.json").write_text(json.dumps(summary, indent=2)+"\n")
            with (args.output/f"{stem}.csv").open("w", newline="") as handle:
                writer = csv.DictWriter(handle, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
            if args.plot:
                import matplotlib
                matplotlib.use("Agg")
                import matplotlib.pyplot as plt
                fig, (ax, kl) = plt.subplots(1, 2, figsize=(9, 4), layout="constrained")
                xy = np.array([[r["x"], r["y"]] for r in rows])
                if arena:
                    img = arena.draw(ax)
                    fig.colorbar(img, ax=ax, label="Surface height (m)", shrink=.75)
                    ax.scatter(*start, color="cyan", edgecolors="black", label="start")
                    ax.set_title(f"Map {arena.number}: {arena.name}")
                if not args.carla_host and args.scene in ("ditch-passage", "dead-end"):
                    # Ground truth is available to the renderer after the experiment.
                    bounds = np.vstack((xy, args.goal))
                    low, high = bounds.min(axis=0)-8., bounds.max(axis=0)+8.
                    gx, gy = np.meshgrid(np.arange(low[0], high[0], .15),
                                         np.arange(low[1], high[1], .15))
                    height = SyntheticLidar(args.scene, args.seed, c).height(gx, gy)
                    ax.contourf(gx, gy, np.abs(height), levels=[.5, 3.], colors=["#dcc7ad"])
                ax.plot(*xy.T, label="driven path")
                if c.recovery:
                    reversing = np.array([r["event"]=="backtrack" for r in rows])
                    if reversing.any():
                        ax.scatter(*xy[reversing].T, s=6, color="tab:orange", label="retreat")
                    for r in rows:
                        if r["event"] == "begin_retreat":
                            ax.scatter(r["checkpoint_x"], r["checkpoint_y"], marker="x", color="black")

                ax.scatter(*args.goal, marker="*", label="goal")
                ax.set(xlabel="World x (m)", ylabel="World y (m)", aspect="equal")
                ax.legend()
                kl.plot([r["tick"] for r in rows], [r["kl"] for r in rows])
                kl.axhline(c.kl_threshold, ls="--", color="gray", label="KL threshold")
                kl.set(xlabel="Control tick", ylabel="Mean forward KL (nats)")
                kl.legend()
                fig.savefig(args.output/f"{stem}.png", dpi=140)
                plt.close(fig)


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()

