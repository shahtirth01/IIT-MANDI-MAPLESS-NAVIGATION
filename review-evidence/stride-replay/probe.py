"""First-scan ablations and optimistic atlas connectivity. Run from the repository root."""
import csv
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.ndimage import label
from threadpoolctl import threadpool_limits

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from image_terrain import ImageTerrain
from iit_mandi_navigation import ARENA_SCALE, Config, Navigator, SyntheticLidar


def evaluate(panel, seed, config):
    arena = ImageTerrain(panel, config)
    goal = arena.goal * ARENA_SCALE
    heading = math.atan2(*(arena.goal - arena.start)[::-1])
    state = np.r_[arena.start * ARENA_SCALE, heading]
    nav = Navigator(goal, "adaptive", config)
    nav.capture_terrain = True
    scan, sensor = SyntheticLidar(arena, seed, config).scan(state)
    _, record = nav.act(scan, sensor, state)
    terrain = nav.last_terrain
    result = dict(panel=panel, seed=seed, event=record["event"],
                  start_scan_surplus_m=terrain.margins(state[:2])[0] / ARENA_SCALE)
    for divisor in (1, 2, 4, 8):
        stride = config.stride_limit / divisor
        ranked = nav.routes.rank_stride(state, goal, terrain, stride)
        result[f"arcs_at_{stride / ARENA_SCALE:g}_m"] = len(ranked)

    # Bilinear interpolation of the Euclidean distance transform is at most
    # sqrt(2)-Lipschitz (each coordinate increment is bounded by one).
    # Rounding a position to its nearest node therefore costs at most dx.
    radius = math.hypot(config.length, config.width) / (2 * ARENA_SCALE)
    proxy = arena.distance - math.sqrt(2) * arena.dx - radius
    clearance = config.clearance / ARENA_SCALE
    components, _ = label(proxy >= clearance - arena.dx, np.ones((3, 3)))
    start = components[tuple(np.rint(arena.start[::-1] / arena.dx).astype(int))]
    y, x = np.indices(proxy.shape) * arena.dx
    goal_disk = (np.hypot(x - arena.goal[0], y - arena.goal[1])
                 <= config.tolerance / ARENA_SCALE + arena.dx / math.sqrt(2))
    result.update(start_proxy_m=float(arena.clearance(arena.start[None])[0] - radius),
                  goal_disk_proxy_upper_m=proxy[goal_disk].max() + arena.dx,
                  optimistic_connection=bool(start and np.any(components[goal_disk] == start)))
    return result


if __name__ == "__main__":
    config = replace(Config(), recovery=True, kl_threshold=375)
    assert (config.tolerance, config.clearance, ARENA_SCALE) == (1, 1.5, 30)
    with threadpool_limits(limits=1):
        results = [evaluate(panel, 7, config) for panel in range(11, 21)]
    writer = csv.DictWriter(sys.stdout, fieldnames=results[0])
    writer.writeheader()
    writer.writerows(results)
