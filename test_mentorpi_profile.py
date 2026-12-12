import unittest
from dataclasses import replace
import numpy as np
from iit_mandi_navigation import ARENA_SCALE, Config
from mentorpi_profile import WIDTH_M, LENGTH_M, planning_radius
from mentorpi_guard import safe_command
from mentorpi_flat import flat_proposal
from mentorpi_lidar_shadow import propose
from mentorpi_map_audit import audit


class MentorPiProfileTests(unittest.TestCase):
    def setUp(self):
        self.c = replace(Config(), width=WIDTH_M*ARENA_SCALE, length=LENGTH_M*ARENA_SCALE,
                         minimum_body_radius=planning_radius()*ARENA_SCALE)
        self.bounds = ARENA_SCALE*np.array([-1., -1., 1., 1.])
        self.empty = np.empty((0, 2))

    def test_radius_covers_dimensions_and_map_envelope(self):
        self.assertEqual(self.c.body_radius / ARENA_SCALE, .16)
        self.assertGreaterEqual(planning_radius(.30,.40,.16), .25)
        with self.assertRaises(ValueError):
            planning_radius(float("nan"))

    def test_flat_half_metre_with_ideal_pose_feedback(self):
        state = np.zeros(3)
        goal = ARENA_SCALE*np.array([.5,0.])
        for i in range(110):
            u, event, diag = flat_proposal(state,goal,self.empty,self.bounds,self.c)
            self.assertLessEqual(abs(diag["planned_yaw_rad_s"]),.15)
            if event == "flat_goal":
                self.assertEqual(u[0],0.)
                break
            self.assertEqual(event,"flat_proposal")
            self.assertAlmostEqual(u[0]/ARENA_SCALE,.05)
            decision = dict(diag, event=event, mode="surveyed_flat_shadow", oldest_sensor_stamp_ns=1,
                            forward_mps=u[0]/ARENA_SCALE, lateral_mps=0., yaw_rad_s=diag["planned_yaw_rad_s"])
            self.assertEqual(safe_command(decision, 2), (.05, 0.))
            self.assertEqual(safe_command(dict(decision, forward_mps=.6), 2), (0., 0.))
            state[0] += u[0]*self.c.dt
        self.assertLessEqual(np.linalg.norm(state[:2]-goal),self.c.tolerance)
        self.assertEqual(event,"flat_goal")

    def test_turn_and_inflated_obstacle(self):
        state = np.zeros(3)
        goal = ARENA_SCALE*np.array([0.,.5])
        u, event, diag = flat_proposal(state,goal,self.empty,self.bounds,self.c)
        self.assertEqual(event,"flat_proposal")
        self.assertEqual(u[0],0.)
        self.assertAlmostEqual(diag["planned_yaw_rad_s"],.15)
        _, event, _ = flat_proposal(state,goal,ARENA_SCALE*np.array([[.21,0.]]),self.bounds,self.c)
        self.assertEqual(event,"flat_pose_blocked")

    def test_forward_gap_reason_survives_detour_search(self):
        ranges = np.full(503, 3.)
        ranges[:4] = 0.
        angles = np.arange(503)*2*np.pi/503
        info = {}
        v, _, _ = propose(ranges, angles, .05, 12., np.eye(3), np.array([-.012,0.,.163]),
                          0., .5, diagnostics=info)
        self.assertEqual(v, 0.)
        self.assertEqual(info["forward_rejection"], "unbracketed_gap")
        self.assertEqual(info["forward_invalid_beams"], 4)

    def test_map_audit(self):
        rows = {r["map"]: r for r in audit(7)}
        self.assertEqual(len(rows),20)
        self.assertEqual(rows[11]["geometry"],"witness")
        for n in (15,17,19):
            self.assertEqual(rows[n]["geometry"],"slot_too_narrow")
