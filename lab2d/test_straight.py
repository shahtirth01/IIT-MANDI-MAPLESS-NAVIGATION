import unittest
from types import SimpleNamespace as N
from unittest.mock import patch
import numpy as np
from straight import Trial
from replay_scans import TF
from planner import unit


class Straight(unittest.TestCase):
    def setUp(self):
        self.p = Trial()
        self.odom = N(header=N(frame_id='odom'),twist=N(twist=N(
            linear=N(x=0.,y=0.),angular=N(z=0.))))
        self.imu = N(header=N(frame_id='imu_link'),angular_velocity=N(z=.001))
        self.hits = 2*unit(np.arange(500)*2*np.pi/500)

    def frame(self,i,x=0.):
        return self.p.step(np.array([x,0.,0.]),self.hits,self.odom,self.imu,TF,i*.1)

    def test_ramp_and_raw_pose(self):
        x = 0.
        ramp = []
        for i in range(43):
            u,state = self.frame(i,x)
            ramp.append(u[0])
            self.assertLessEqual(abs(u[0]),.100001)
            self.odom.twist.twist.linear.x = u[0]
            x += .1*u[0]
            if state=='goal':
                break
        np.testing.assert_allclose(ramp[:5],[0,0,.04,.08,.1])
        self.assertEqual(state,'goal')
        self.assertLess(abs(x-.3),.035)
        self.assertEqual(u[0],0)

    def test_stall(self):
        for i in range(4):
            self.frame(i)
        with patch('straight.time.monotonic',return_value=self.p.started+4.1):
            with self.assertRaisesRegex(ValueError,'time_limit'):
                self.frame(4)

    def test_sensor(self):
        self.imu.angular_velocity.z = np.nan
        with self.assertRaisesRegex(ValueError,'unexpected_motion'):
            self.frame(0)

    def test_obstacle(self):
        for i in range(4):
            self.frame(i)
        self.hits[0] = [.52,0.]
        with self.assertRaisesRegex(ValueError,'corridor_obstacle'):
            self.frame(4)

    def test_dropout(self):
        for i in range(4):
            self.frame(i)
        with self.assertRaisesRegex(ValueError,'scan_interval'):
            self.frame(5)
