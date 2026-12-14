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
