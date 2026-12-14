import unittest
from types import SimpleNamespace as Obj
import numpy as np
from planner import Planner, AVSGP, norm, SPEED, RATE, rotation
from robot import interlock, cloud
from sim import BEAMS, layout, scan


class Checks(unittest.TestCase):
    def test_adaptation(self):
        gp = AVSGP()
        r = np.ones(len(BEAMS))
        self.assertTrue(gp.observe(BEAMS,r))
        self.assertFalse(gp.observe(BEAMS,r))
        self.assertTrue(gp.observe(BEAMS,.6*r))
        self.assertGreater(gp.kl,1.5)

    def test_cached_veto(self):
        p = Planner()
        u, reason = p.step(np.zeros(3),np.array([1.,0.]),BEAMS)
        self.assertGreater(u[0],0)
        self.assertTrue(p.queue)
        hit = BEAMS.copy()
        hit[0] *= .22
        for h in (hit,BEAMS[10:],BEAMS*np.nan,BEAMS[:0]):
            u,reason = p.step(np.zeros(3),np.array([1.,0.]),h)
            self.assertEqual(norm(u),0)
            self.assertNotEqual(reason,'tracking')

    def test_limits(self):
        p = Planner()
        old = np.zeros(3)
        pose = np.array([0.,0.,.4])
        for _ in range(10):
            u,state = p.step(pose,np.array([0.,2.]),BEAMS*2)
            self.assertEqual(state,'tracking')
            self.assertLessEqual(norm(u[:2]),SPEED+1e-8)
            self.assertLessEqual(abs(u[2]),.15)
            self.assertLessEqual(norm(u[:2]-old[:2]),RATE+1e-8)
            self.assertLessEqual(abs(u[2]-old[2]),.060001)
            old = u
        self.assertGreater(u[1],0)
        self.assertLess(u[2],0)

    def test_timing(self):
        t = [1.,1.,1.]
        for stamps,receipts in [(t,t),([.7,1.,1.],t),(t,[.7,1.,1.]),
                                ([1.,1.,1.1],t),([1.,.8,1.],t)]:
            self.assertEqual(interlock(1.,1.,stamps,receipts,[0.,0.,0.])=='ok',
                             stamps==receipts)
        for bad in [[.09,.09,0],[0,0,.16],[np.nan,0,0]]:
            self.assertEqual(interlock(1.,1.,t,t,bad),'limits')

    def test_laser_transform(self):
        s = Obj(ranges=np.ones(504),angle_min=0.,angle_increment=2*np.pi/504,
                range_min=.05,range_max=12.)
        trans = Obj(rotation=Obj(x=1.,y=0.,z=0.,w=0.),translation=Obj(x=-.012,y=0.))
        hits = cloud(s,trans)
        np.testing.assert_allclose(hits[126],[-.012,-1.])
        s.ranges[:200]=np.inf
        with self.assertRaises(ValueError):
            cloud(s,trans)

    def test_goal(self):
        u,state = Planner().step(np.zeros(3),np.zeros(2),BEAMS)
        self.assertEqual(state,'goal')
        self.assertEqual(norm(u),0)


if __name__=='__main__':
    unittest.main()
