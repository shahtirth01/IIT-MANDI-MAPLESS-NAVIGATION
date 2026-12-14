"""In-memory exercise of adapter callbacks. No ROS transport or hardware."""
import sys
import time
import unittest
from types import SimpleNamespace as N
from unittest.mock import patch, MagicMock
import numpy as np
import robot


class AdapterTest(unittest.TestCase):
    def exercise(self, enabled, event, trial=False):
        node = MagicMock()
        bus, published = {}, {}
        params = {'forward_m':1.}
        if enabled:
            params['enable_motors'] = True
        node.declare_parameter.side_effect = lambda k,d:N(value=params.get(k,d))
        node.create_subscription.side_effect = lambda _,k,f,q:bus.update({k:f})
        node.create_service.side_effect = lambda _,k,f:bus.update({k:f})
        node.create_publisher.side_effect = lambda _,k,q:N(publish=published.setdefault(k,[]).append)
        node.create_timer.side_effect = lambda dt,f:bus.update(tick=f)
        node.count_publishers.return_value = node.count_subscribers.return_value = 1
        node.get_clock().now.return_value.nanoseconds = 10**9
        q = N(x=0.,y=0.,z=0.,w=1.)
        tf = N(transform=N(rotation=q,translation=N(x=0.,y=0.)))
        h = N(stamp=N(sec=1,nanosec=0),frame_id='base_link')
        scan = N(header=h,ranges=np.ones(504),angle_min=0.,
                 angle_increment=2*np.pi/504,range_min=.05,range_max=12.)
        odom = N(header=N(stamp=h.stamp,frame_id='odom'),child_frame_id='base_link',
                 pose=N(pose=N(position=N(x=0.,y=0.),orientation=q)))
        imu = N(header=N(stamp=h.stamp,frame_id='imu_link'),angular_velocity=N(z=0.))
        if trial=='avoid':
            params['confirm_detour'] = True
            if event!='open':
                scan.ranges[:12] = .55
                scan.ranges[-12:] = .55
        if trial=='empty':
            scan.ranges[-16:-2] = np.inf
        if trial=='lane':
            scan.ranges[-10:-2] = np.inf
        if trial:
            params['confirm_straight_trial'] = True
            tf.transform.translation.x = -.012
            h.frame_id = 'lidar_frame'
            odom.child_frame_id = 'base_footprint'
            odom.twist = N(twist=N(linear=N(x=0.,y=0.),angular=N(z=0.)))
        ros = MagicMock()
        ros.create_node.return_value = node
        ros.ok.return_value = True
        mods = {k:MagicMock() for k in ['rclpy.qos','rclpy.time','rclpy.signals',
                'tf2_ros','nav_msgs.msg','sensor_msgs.msg','geometry_msgs.msg',
                'std_msgs.msg','std_srvs.srv']}
        mods['rclpy'] = ros
        mods['tf2_ros'].Buffer.return_value.lookup_transform.return_value = tf
        mods['geometry_msgs.msg'].Twist = lambda:N(linear=N(),angular=N())
        mods['std_msgs.msg'].String = N

        # Keep mock receipt time aligned with the simulated ROS clock.
        # A slow test host must not age synthetic messages during a callback.
        clock = N(monotonic=lambda:node.get_clock().now.return_value.nanoseconds*1e-9,
                  sleep=time.sleep)

        def spin(*args,**kwargs):
            bus['/scan_raw'](scan)
            bus['/odom_raw' if trial else '/odom'](odom)
            bus['/imu'](imu)
            if trial:
                for i in (0,1):
                    bus['tick']()
                    self.assertFalse(published.get('/cmd_vel'))
                    h.stamp.nanosec += 100000000
                    node.get_clock().now.return_value.nanoseconds += 100000000
            bus['tick']()
            if trial in ('lane','empty','avoid') and enabled:
                self.assertFalse(published.get('/cmd_vel'))
                def advance():
                    h.stamp.nanosec += 100000000
                    node.get_clock().now.return_value.nanoseconds += 100000000
                    for key,msg in [('/scan_raw',scan),('/odom_raw',odom),('/imu',imu)]:
                        bus[key](msg)
                    bus['tick']()
                if event=='gap':
                    scan.ranges[-15:-2] = np.inf
                    with patch('start_gate.read_line',return_value='START'):
                        advance()
                    scan.ranges[-15:-10] = 1.
                    for _ in range(3):
                        advance()
                    self.assertFalse(published.get('/cmd_vel'))
                with patch('start_gate.read_line',return_value='START'):
                    advance()
            self.assertTrue(published['/lab/decision'])
            if enabled:
                out = published['/cmd_vel']
                self.assertGreater(out[-1].linear.x,0)
                if event=='open':
                    self.assertAlmostEqual(out[-1].linear.y,0.)
                elif trial=='avoid':
                    self.assertGreater(abs(out[-1].linear.y),0)
                if event=='gap':
                    scan.ranges[-15:-2] = np.inf
                    advance()
                elif event=='lost_box':
                    scan.ranges[:] = 2.
                    advance()
                    self.assertGreater(out[-1].linear.x,0.)
                    bus['/lab/stop'](None,N())
                elif event in ('obstacle','quality'):
                    if event=='obstacle':
                        scan.ranges[0] = .18 if trial=='avoid' else .48
                    else:
                        scan.ranges[:80] = np.inf
                    advance()
                elif event=='stop':
                    bus['/lab/stop'](None,N())
                elif event=='watchdog':
                    node.get_clock().now.return_value.nanoseconds += 300000000
                    time.sleep(.10)
                    self.assertEqual(out[-1].linear.x,0)
                elif event=='stale':
                    node.get_clock().now.return_value.nanoseconds += 300000000
                    if trial=='avoid':
                        h.stamp.nanosec += 10000000
                elif event=='conflict':
                    node.count_publishers.return_value = 2
                else:
                    bus['/lab/estop'](N(data=True))
                bus['tick']()
                self.assertEqual(out[-1].linear.x,0)
                h.stamp.nanosec = 1
                bus['tick']()
                self.assertEqual(out[-1].linear.x,0)
            else:
                self.assertNotIn('/cmd_vel',published)
            raise KeyboardInterrupt

        ros.spin_once.side_effect = spin
        with patch.dict(sys.modules,mods), patch('signal.signal'), patch.object(robot,'time',clock), patch('straight.time',clock), patch('avoid.time',clock), patch('start_gate.read_line',return_value=None):
            from straight import Trial
            if trial=='avoid':
                from avoid import main
                main()
            elif trial=='empty':
                from straight import empty_lane
                empty_lane()
            elif trial=='lane':
                from straight import supervised_lane
                supervised_lane()
            else:
                robot.main(Trial() if trial else None)
        node.destroy_node.assert_called_once()

    def test_default_dry(self):
        self.exercise(False,None)

    def test_latched(self):
        for event in ['stop','estop','watchdog','stale','conflict']:
            with self.subTest(event=event):
                self.exercise(True,event)

    def test_trial(self):
        self.exercise(False,None,True)
        for event in ['stop','estop','watchdog','stale','conflict']:
            with self.subTest(event=event):
                self.exercise(True,event,True)

    def test_lane(self):
        self.exercise(False,None,'lane')
        self.exercise(True,'gap','lane')
        for event in ['stop','estop','watchdog','stale','conflict']:
            with self.subTest(event=event):
                self.exercise(True,event,'lane')

    def test_empty_lane(self):
        self.exercise(False,None,'empty')
        for event in ['stop','estop','watchdog','stale','conflict','obstacle','quality']:
            with self.subTest(event=event):
                self.exercise(True,event,'empty')

    def test_avoid(self):
        self.exercise(False,None,'avoid')
        for event in ['stop','estop','watchdog','stale','quality','obstacle','lost_box','open']:
            with self.subTest(event=event):
                self.exercise(True,event,'avoid')
