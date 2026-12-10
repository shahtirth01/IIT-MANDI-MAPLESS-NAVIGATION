"""Evaluate first-scan mask ablations offline, without issuing a second command."""
from pathlib import Path
import sys
import csv
import numpy as np
from scipy.ndimage import distance_transform_edt
from dataclasses import replace
from unittest.mock import patch
from threadpoolctl import threadpool_limits
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from image_terrain import Config, ImageTerrain, ARENA_SCALE, ARENA_KL
from iit_mandi_navigation import SyntheticLidar, Navigator, LocalTerrain

def omit_slope_gate(terrain, xy, heading=None):
    if not hasattr(terrain, "diagnostic_field"):
        terrain.diagnostic_field = distance_transform_edt(terrain.support_mask)*terrain.c.grid_step-terrain.radius-np.sqrt(2)*terrain.c.grid_step
    return terrain.field(terrain.diagnostic_field,xy,-10.)-terrain.c.clearance


with threadpool_limits(limits=1), Path(__file__).with_name("first_scan.csv").open("w", newline="") as f:
    w=csv.writer(f)
    w.writerow(["panel","seed","first_event","pose_margin_m","pose_margin_ignoring_slope_m","first_event_without_hard_slope_gate"])
    for m in range(11,21):
        for seed in (7,8,9):
            c=replace(Config(),heading_aware=True,scan_sectors=4,recovery=True,kl_threshold=ARENA_KL)
            arena=ImageTerrain(m,c)
            state=np.r_[arena.start*ARENA_SCALE,np.arctan2(*(arena.goal-arena.start)[::-1])]
            sensor=SyntheticLidar(arena,seed,c)
            scan,pose=sensor.rolling_scan(state,state,np.zeros(2),np.zeros(2))
            nav=Navigator(arena.goal*ARENA_SCALE,"adaptive",c)
            nav.capture_terrain=True
            _,record=nav.act(scan,pose,state)
            terrain=nav.last_terrain
            raw=distance_transform_edt(terrain.support_mask)*c.grid_step-terrain.radius-np.sqrt(2)*c.grid_step
            with patch.object(LocalTerrain,"margins",omit_slope_gate):
                _,diagnostic=Navigator(arena.goal*ARENA_SCALE,"adaptive",c).act(scan,pose,state)
            w.writerow([m,seed,record["event"],terrain.margins(state[:2],state[2])[0]/ARENA_SCALE,
                        (terrain.field(raw,state[:2],-10.)[0]-c.clearance)/ARENA_SCALE,diagnostic["event"]])
