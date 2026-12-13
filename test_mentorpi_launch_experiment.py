import unittest
from dataclasses import replace
import numpy as np

from mentorpi_launch_experiment import AdaptiveKL, StaticDepthMemory, config
from iit_mandi_navigation import Navigator, SyntheticLidar, LocalTerrain, paper_subgoal, to_world


class LaunchTests(unittest.TestCase):
    def test_future_threshold_and_cap(self):
        policy = AdaptiveKL(3., [1., 3.]*8, 375.)
        self.assertEqual(policy.threshold, 3.)
        policy.after_fit(2.)
        self.assertAlmostEqual(policy.threshold, 2.+3*1.4826)
        policy.after_fit(500.)
        self.assertEqual(policy.threshold, 375.)
        for scores in ([], [1.]*11, [float('nan')]*16):
            policy = AdaptiveKL(375., scores, 375.)
            policy.after_fit(1.)
            self.assertEqual(policy.threshold, 375.)

    def test_memory_disagreement_and_no_invented_points(self):
        c = config()
        mem = StaticDepthMemory(c, True)
        raw = np.array([[1.,0.,0.],[2.,0.,0.]])
        xyz, fitted, ok = mem.integrate(raw,raw+[0.,0.,2.],np.ones(2,bool),np.zeros(3))
        self.assertFalse(ok.any())
        np.testing.assert_equal(xyz,raw)
        self.assertLessEqual(np.abs(fitted-raw).max(),3*c.range_jitter+1e-12)

    def test_first_fit_independent_of_threshold(self):
        state = np.zeros(3)
        scan, sensor = SyntheticLidar('flat',7,config()).scan(state)
        rows = []
        for threshold in (1e-6,375.):
            nav = Navigator(np.array([3.,0.]),'adaptive',config())
            u, rec = nav.act(scan,sensor,state,kl_policy=AdaptiveKL(threshold,[],375.))
            self.assertEqual(rec['gp_update'],1)
            self.assertIsNone(rec['kl'])
            rows.append((rec['event'],*u))
        self.assertEqual(rows[0],rows[1])

    def test_reachable_segment_still_requires_support(self):
        c = replace(config(),segment_at_target_radius=True,reachable_segments=True)
        state = np.zeros(3)
        scan,sensor = SyntheticLidar('flat',7,c).scan(state)
        world = to_world(scan,sensor)
        goal = np.array([2*c.grid_extent,0.])
        field = LocalTerrain(world,world,np.ones(len(world),bool),state,c)
        target = paper_subgoal(state,goal,None,field,c)
        self.assertIsNotNone(target)
        self.assertIsNotNone(field.path(state[:2],target))
        self.assertLessEqual(2*abs(target[1])*c.wheelbase,np.dot(target,target)*np.tan(c.steer_max)+1e-9)
        rim = world[np.linalg.norm(world[:,:2],axis=1)>7.]
        hole = LocalTerrain(rim,rim,np.ones(len(rim),bool),state,c)
        self.assertIsNone(paper_subgoal(state,goal,None,hole,c))
