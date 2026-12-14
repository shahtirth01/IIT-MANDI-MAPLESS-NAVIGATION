import unittest
from types import SimpleNamespace as NS
import numpy as np
from route_check import preview, stationary_twist, STILL_YAW

YAW = 9.206785118552939e-06


class StationaryCheck(unittest.TestCase):
    def scan(self, angle):
        a = np.arange(-180,180)
        r = np.full(360,2.)
        r[np.cos(np.radians(a-angle))>np.cos(np.radians(6))] = np.inf
        return NS(ranges=r,angle_min=-np.pi,angle_increment=np.pi/180,
                  range_min=.05,range_max=12.)

    def test_rear_and_yaw_noise(self):
        for w in (YAW,-YAW,STILL_YAW):
            raw = np.array([0.,0.,w])
            details = {}
            u,s = preview(self.scan(180),.30,velocity=raw,details=details)
            self.assertEqual(s,'tracking')
            self.assertTrue(details['would_block_raw'])
            self.assertEqual(raw[2],w)
            np.testing.assert_allclose(u,[.04,0,0])

    def test_front_still_rejected(self):
        details = {}
        u,s = preview(self.scan(0),.30,velocity=[0,0,YAW],details=details)
        self.assertEqual(s,'leading_gap')
        self.assertGreater(details['gap'][1],4)
        self.assertFalse(u.any())

    def test_no_real_motion_or_invalid_data(self):
        for v in ([.0001,0,YAW],[0,-.001,0],[0,0,.00021],[0,0,np.inf],[np.nan,0,0]):
            u,s = preview(self.scan(180),.30,velocity=v)
            self.assertNotEqual(s,'tracking')
            self.assertFalse(u.any())

    def test_residual_at_one_metre(self):
        for sign in (-1,1):
            raw = sign*np.array([1.225018287009227e-78,0,.00014256876020462612])
            original = raw.copy()
            for angle in (0,180):
                scan = self.scan(angle)
                u,state = preview(scan,1.,velocity=raw)
                baseline,expected = preview(scan,1.,velocity=np.zeros(3))
                self.assertEqual(state,expected)
                np.testing.assert_allclose(u,baseline)
            np.testing.assert_array_equal(original,raw)

    def test_joint_threshold(self):
        for raw in ([8e-7,-8e-7,0],[0,0,-.000201],[0,1.01e-6,0]):
            self.assertEqual(preview(self.scan(180),1.,velocity=raw)[1],'motion_detected')
        self.assertFalse(stationary_twist([0,-1e-6,STILL_YAW]).any())

    def test_diagonal_gap_outside_straight_sector(self):
        from unittest.mock import patch
        from corridor import CorridorPlanner
        for sign in (-1,1):
            d = {}
            with patch.object(CorridorPlanner,'_propose',return_value=(np.array([.0346,.02*sign,0]),'tracking')):
                u,state = preview(self.scan(120*sign),1.,velocity=[0,0,0],details=d)
            self.assertEqual(state,'leading_gap')
            self.assertFalse(u.any())
            self.assertNotIn('gap',d)
            self.assertAlmostEqual(d['blocking']['bearing_deg'],30*sign,delta=.2)
            self.assertAlmostEqual(d['blocking']['center_deg'],120*sign,delta=1)
