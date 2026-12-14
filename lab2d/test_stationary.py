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
        for v in ([.0001,0,YAW],[0,-.001,0],[0,0,.00011],[0,0,np.inf],[np.nan,0,0]):
            u,s = preview(self.scan(180),.30,velocity=v)
            self.assertNotEqual(s,'tracking')
            self.assertFalse(u.any())
