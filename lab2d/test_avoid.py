import unittest
from types import SimpleNamespace as N
from robot import interlock
from avoid import Inputs
from planner import ZERO


def packet(ms):
    return N(header=N(stamp=N(sec=10,nanosec=ms*1000000))),10.+ms/1000


class Timing(unittest.TestCase):
    def test_nearest(self):
        q = Inputs()
        for topic in q.history:
            for ms in [5,20,200]:
                q.record(topic,packet(ms))
        matched = q.match(packet(22),10.21,10.21)
        self.assertEqual([p[1] for p in matched],[10.022,10.02,10.02])

    def test_frozen(self):
        q = Inputs()
        q.record('/odom_raw',packet(5))
        with self.assertRaisesRegex(ValueError,'stale /odom_raw'):
            q.match(packet(300),10.31,10.31)

    def test_old_skew_rule(self):
        t = [10.,10.18,10.19]
        self.assertEqual(interlock(10.2,10.2,t,t,ZERO,matched=True),'ok')
        self.assertNotEqual(interlock(10.26,10.26,t,t,ZERO,matched=True),'ok')


class EscapeChecks(unittest.TestCase):
    def setUp(self):
        import numpy as np
        from escape import Escape
        from planner import unit
        self.np = np
        self.ring = unit(np.linspace(-np.pi,np.pi,500,endpoint=False))*2.
        self.e = Escape()

    def step(self,now,d=.29,extra=(),active=True):
        h = self.np.vstack([self.ring,[d,0],*extra])
        return self.e.update(h,h,self.np.zeros(2),now,active)

    def test_brake_reverse_and_select(self):
        self.assertFalse(self.step(0.,active=False)[0].any())
        self.assertEqual(self.e.mode,'navigate')
        self.assertFalse(self.step(1.)[0].any())
        self.assertLess(self.step(1.25)[0][0],0.)
        self.assertFalse(self.step(1.6,d=.38)[0].any())
        self.assertIsNone(self.step(1.9,d=.38,extra=[[0.,.4]]))
        self.assertEqual(self.e.side,-1)

    def test_unseen_rear(self):
        self.ring = self.ring[self.ring[:,0]>-1.9]
        self.assertEqual(self.step(0.)[1],'rear_unverified')

    def test_new_rear_obstacle(self):
        self.step(1.)
        self.assertLess(self.step(1.25)[0][0],0.)
        u,state = self.step(1.4,extra=[[-.32,0.]])
        self.assertFalse(u.any())
        self.assertEqual(state,'rear_unverified')

    def test_no_reverse_progress(self):
        self.step(1.)
        self.step(1.25)
        self.assertEqual(self.step(2.7)[1],'reverse_no_clearance')
