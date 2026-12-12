import unittest
from dataclasses import replace

import numpy as np
from threadpoolctl import threadpool_limits

from iit_mandi_navigation import (Config, LocalTerrain, Navigator, SyntheticLidar,
                                  paper_subgoal, solve_nmpc, to_world)


class PaperTerrainTests(unittest.TestCase):
    def setUp(self):
        self.c = replace(Config(), schedule="paper", kl_threshold=375)
        self.state = np.zeros(3)
        self.scan, self.sensor = SyntheticLidar("flat", 7, self.c).scan(self.state)
        world = to_world(self.scan,self.sensor)
        self.field = LocalTerrain(world,world,np.ones(len(world),bool),self.state,self.c)

    def test_goal_requires_connected_observed_path(self):
        goal = np.array([3., 0.])
        np.testing.assert_allclose(paper_subgoal(self.state,goal,None,self.field,self.c),goal)
        world = to_world(self.scan,self.sensor)
        world = world[np.linalg.norm(world[:,:2],axis=1)>6.]
        hole = LocalTerrain(world,world,np.ones(len(world),bool),self.state,self.c)
        self.assertIsNone(paper_subgoal(self.state,goal,None,hole,self.c))

    def test_distant_goal_uses_a_swept_verified_segment(self):
        goal = np.array([2*self.c.grid_extent, 0.])
        candidate = paper_subgoal(self.state,goal,None,self.field,self.c)
        self.assertIsNotNone(candidate)
        self.assertLessEqual(np.linalg.norm(candidate),self.c.stride_limit+1e-9)
        self.assertIsNotNone(self.field.path(self.state[:2],candidate))

    def test_last_input_held_in_prediction(self):
        with threadpool_limits(limits=1):
            u = solve_nmpc(self.state,np.array([3.,0.]),np.zeros(2),self.field,self.c)
        self.assertIsNotNone(u)
        tail = u[self.c.reuse_ticks-1:]
        np.testing.assert_allclose(tail,np.broadcast_to(tail[0],tail.shape))

    def test_repeated_scan_uses_sequence_without_refit(self):
        with threadpool_limits(limits=1):
            nav = Navigator(np.array([3.,0.]),"adaptive",self.c)
            _, first = nav.act(self.scan,self.sensor,self.state)
            self.assertEqual((first["event"],first["solve"]),("initial",1))
            for i in range(self.c.reuse_ticks):
                _, row = nav.act(self.scan,self.sensor,self.state)
                self.assertEqual((row["gp_update"],row["solve"]),(0,0))
                self.assertEqual(row["event"],"paper_hold" if i==self.c.reuse_ticks-1 else "reuse")
