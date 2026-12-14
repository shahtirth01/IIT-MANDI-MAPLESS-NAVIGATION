import unittest
import numpy as np
from planner import Planner, unit
from replay_scans import directional, OFFSET, POSE, GOAL


class Coverage(unittest.TestCase):
    def test_wedge(self):
        a = np.deg2rad(np.arange(-180,180))
        for bearing,expected in [(0,'hold_unknown'), (90,'hold_unknown'),
                                 (180,'rear_only'),(-45,'hold_unknown')]:
            gap = a-np.deg2rad(bearing)
            hits = unit(a[np.cos(gap)<np.cos(.09)])+OFFSET
            self.assertEqual(directional(hits,[.04,0.,0.]),expected)
            self.assertEqual(Planner().step(POSE,GOAL,hits)[1],'coverage')
            self.assertEqual(directional(hits,[.04,0.,.1]),'hold')

    def test_proximity(self):
        hits = unit(np.deg2rad(np.arange(350)))
        hits[0] *= .2
        cmd,state = Planner()._propose(POSE,GOAL,hits,0.)
        self.assertEqual(state,'proximity')
        self.assertFalse(cmd.any())

    def test_full(self):
        hits = unit(np.deg2rad(np.arange(360)))+OFFSET
        self.assertEqual(directional(hits,[.04,0.,0.]),'observed')
