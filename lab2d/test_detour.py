import unittest
from types import SimpleNamespace as NS
import numpy as np
from route_check import preview, cloud, TF, OFFSET, gaps, covered
from corridor import CorridorPlanner
from planner import ZERO


def scene(sign=1, both=False, distance=.56, offset=.03, width=7.9):
    a = np.arange(-180,180,.5)
    b = np.radians(a)
    r = np.full(len(a),2.)
    for y in (-.04,.04):
        along = distance*np.cos(b)+(y-offset)*np.sin(b)
        across = distance*np.sin(b)-(y-offset)*np.cos(b)
        mask = (along>0)&(abs(across)<.038)
        r[mask] = along[mask]-np.sqrt(.038**2-across[mask]**2)
    r[abs(a-126.2)<(width-.5)/2] = np.inf
    if both:
        r[abs(a+126.2)<(width-.5)/2] = np.inf
    return NS(ranges=r,angle_min=-sign*np.pi,angle_increment=sign*np.pi/360,
              range_min=.05,range_max=12.)


class Detour(unittest.TestCase):
    def test_mirrored(self):
        for sign in (-1,1):
            scan = scene(sign)
            details = {}
            u,state = preview(scan,1.,velocity=ZERO,details=details)
            self.assertEqual(state,'tracking')
            self.assertTrue(details['rerouted'])
            self.assertLess(sign*u[1],0)
            self.assertTrue(covered(*gaps(cloud(scan,TF),OFFSET),u))

    def test_both_blocked(self):
        u,state = preview(scene(both=True),1.,velocity=ZERO)
        self.assertEqual(state,'leading_gap')
        self.assertFalse(u.any())
