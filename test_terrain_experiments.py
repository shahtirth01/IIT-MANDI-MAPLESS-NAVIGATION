"""Focused regression checks for the synthetic validation features."""
import unittest
from dataclasses import replace

import numpy as np
from iit_mandi_navigation import Config, MiniArena, SyntheticLidar, norm, rotation, step
from stress_model import DelayedDrive, first_box_hit, verified_speed


class TerrainTests(unittest.TestCase):
    def test_aperture_controls_and_procedural_seed(self):
        for seed in (0, 7, 8, 9, 2026):
            for number in range(11,21):
                arena = MiniArena(number,seed)
                data = arena.validate(*arena.endpoints(seed), Config())
                self.assertEqual(data["clearance_feasible_by_witness"], number not in (17,19))
        self.assertNotEqual(MiniArena(20,7).gates, MiniArena(20,8).gates)

    def test_stationary_flat_scan_deskew(self):
        c=replace(Config(),scan_sectors=4,range_jitter=0.)
        state=np.array([1.,2.,.4])
        a=SyntheticLidar("flat",7,c)
        p,s=a.scan(state)
        q,t=a.rolling_scan(state,state,np.zeros(2),np.zeros(2))
        np.testing.assert_allclose(s,t)
        # Packets reorder beams, so compare point sets using nearest neighbours.
        from scipy.spatial import cKDTree
        self.assertEqual(len(p),len(q))
        self.assertLess(cKDTree(p).query(q)[0].max(),1e-8)

    def test_ray_parallel_to_box_face(self):
        rays=np.array([[1.,0.,0.],[-1.,0.,0.],[0.,1.,0.]])
        hits=first_box_hit(np.zeros(3),rays,np.array([2.,-1.,-1.]),np.array([3.,1.,1.]))
        np.testing.assert_allclose(hits,[2.,np.inf,np.inf])

    def test_delay_and_residual_travel(self):
        c=Config()
        plant=DelayedDrive(1,.5,c)
        command=np.array([2.,0.])
        self.assertEqual(plant.advance(command)[0],0.)
        self.assertAlmostEqual(plant.advance(command)[0],.5*c.dt*c.acceleration)
        self.assertGreater(plant.advance(np.zeros(2))[0],0.)
        for _ in range(8): plant.advance(np.zeros(2))
        self.assertEqual(plant.wheel[0],0.)

    def test_braking_cap_decreases_with_delay(self):
        class Margin:
            def margins(self, points):
                return 2.-np.asarray(points)[:,0]
        state=np.zeros(3)
        u=np.array([2.,0.])
        quick=verified_speed(state,u,Margin(),Config(),0,step)
        slow=verified_speed(state,u,Margin(),Config(),2,step)
        self.assertTrue(0.<slow<quick)


if __name__ == "__main__":
    unittest.main()
