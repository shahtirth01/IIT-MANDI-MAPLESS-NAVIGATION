import unittest
import numpy as np
from corridor import CorridorPlanner, OFFSET
from planner import norm, unit
from route_check import preview
from types import SimpleNamespace as NS


class TestCorridor(unittest.TestCase):
    def setUp(self):
        self.p = CorridorPlanner()
        self.a = np.deg2rad(np.arange(-180,180))
        self.pose = np.zeros(3)
        self.goal = np.array([7.,0.])

    def scan(self,deg):
        mask = np.cos(self.a-np.deg2rad(deg))<np.cos(.12)
        return unit(self.a[mask])*2+OFFSET

    def test_rear(self):
        u,s = self.p.step(self.pose,self.goal,self.scan(180))
        self.assertEqual(s,'tracking')
        self.assertGreater(u[0],0)
        self.assertAlmostEqual(u[1],0.)

    def test_cached_veto(self):
        self.p.step(self.pose,self.goal,self.scan(180))
        self.assertTrue(self.p.queue)
        u,s = self.p.step(self.pose,self.goal,self.scan(0))
        self.assertEqual(s,'previous_coverage')
        self.assertEqual(norm(u),0)
        self.assertFalse(self.p.queue)

    def test_measured(self):
        for v in ([-.04,0,0],[0,0,.1],[0,0,np.nan]):
            u,s = self.p.step(self.pose,self.goal,self.scan(180),measured=np.array(v))
            self.assertEqual(norm(u),0)

    def test_flank(self):
        for d in (0,90,-90,100):
            u,s = self.p.step(self.pose,self.goal,self.scan(d))
            self.assertEqual(s,'leading_gap')
            self.assertEqual(norm(u),0)

    def test_quality(self):
        msg = NS(ranges=np.r_[np.ones(300),np.full(60,np.inf)],
                 angle_increment=np.pi/180,angle_min=0.,range_min=.05,range_max=12.)
        u,s = preview(msg,7.)
        self.assertEqual(s,'scan quality')
        self.assertEqual(norm(u),0)


class TestAudit(unittest.TestCase):
    def test_body_frame(self):
        from motion_audit import summarize
        q = np.pi/2
        poses = [(0,np.array([0.,0.,q])),(1,np.array([-.08,0.,q]))]
        commands = [(k/10,np.array([0.,.1,0.])) for k in range(10)]
        s = summarize(poses,commands,1)
        self.assertTrue(s['same_sign'])
        self.assertAlmostEqual(s['odom_to_command_ratio'],.8)
        self.assertEqual(s['dominant_axis'],'left')
        self.assertEqual(summarize([],[],1)['result'],'incomplete')


class TestRecovery(unittest.TestCase):
    def test_latch_and_blind_retreat(self):
        from recovery import Recovery
        p = Recovery(True)
        for i in range(8):
            p.crumbs.append(np.array([i*.05,0.]))
        _,r = p.retreat(np.array([.4,0.]),np.eye(2),[np.pi])
        self.assertEqual(r,'retreat_unobserved')
        self.assertEqual(p.mode,'SAFE_STOP')
        u,s = p.step(np.zeros(3),np.array([7.,0]),unit(np.arange(360)*np.pi/180))
        self.assertEqual(s,r)
        self.assertEqual(norm(u),0)

    def test_new_return_blocks_retreat(self):
        from recovery import Recovery
        p = Recovery(True)
        for i in range(8):
            p.crumbs.append(np.array([i*.05,0.]))
        p.retreat(np.array([.4,0.]),np.eye(2),[])
        h = unit(np.arange(360)*np.pi/180)
        h[180] *= .28
        u,s = p.step(np.array([.4,0.,0.]),np.array([7.,0.]),h)
        self.assertEqual(s,'retreat_obstructed')
        self.assertEqual(norm(u),0)
