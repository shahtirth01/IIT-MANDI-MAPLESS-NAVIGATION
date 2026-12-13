import unittest
import numpy as np
from mentorpi_3d import profile, attitude, audit, S, FlatControl
from iit_mandi_navigation import step, terminal_feedback, MiniArena, SyntheticLidar, Navigator


class StageOneTests(unittest.TestCase):
    def test_frozen_settings(self):
        c = profile()
        self.assertEqual((c.schedule,c.recovery,c.kl_threshold,c.always_update),("paper",False,375,False))
        np.testing.assert_allclose(np.array([c.width,c.length,c.body_radius,c.clearance,c.tolerance])/S,
                                   [.171,.212,.16,.05,1/30])
        self.assertTrue(c.heading_aware)
        self.assertGreater(c.scan_sectors,1)

    def test_rotated_grade(self):
        field = MiniArena(13)
        for yaw,expected in [(0.,[np.arctan(.22),0.]),(np.pi/2,[0.,-np.arctan(.22)])]:
            np.testing.assert_allclose(attitude(field,[1.,1.],yaw),expected,atol=1e-10)

    def test_audit_rejects_excessive_roll_pitch_and_inconsistent_yaw(self):
        c = profile()
        scene = MiniArena(13)
        scene.grade_y = 1.
        for yaw in [0.,np.pi/2]:
            row=dict(x=1.,y=1.,yaw=yaw,speed=0.,steer=0.,actual_yaw_end=yaw)
            self.assertEqual(audit(scene,[row],[1.,1.],c)['invalid_ticks'],1)
        row['actual_yaw_end'] += .1
        self.assertEqual(audit(FlatControl(11),[row],[1.,1.],c)['invalid_ticks'],1)

    def test_local_feedback(self):
        c = profile()
        state = np.zeros(3)
        goal = np.array([1.,.1])
        u = terminal_feedback(state,goal,np.zeros(2),c)
        self.assertLessEqual(abs(u[0]),c.acceleration*c.dt)
        self.assertLessEqual(abs(u[1]),c.steer_rate*c.dt)
        self.assertLess(np.linalg.norm(step(state,u,c)[:2]-goal),np.linalg.norm(goal))
        self.assertIsNone(terminal_feedback(state,state[:2],np.zeros(2),c))

    def test_grouping_arena_13(self):
        c = profile()
        scene = MiniArena(13,7)
        start,goal = scene.endpoints(7)
        state = np.r_[start*S,np.arctan2(*(goal-start)[::-1])]
        scan,sensor = SyntheticLidar(scene,7,c).rolling_scan(state,state,np.zeros(2),np.zeros(2))
        u,row = Navigator(goal*S,"adaptive",c).act(scan,sensor,state)
        self.assertEqual(row['event'],'initial')
        self.assertGreater(u[0],0.)
        self.assertGreaterEqual(row['clearance_m'],c.clearance)
