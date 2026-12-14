"""Stationary 30 cm straight-line readiness check. No motor publisher."""
import json
import time
from collections import Counter
import numpy as np
from planner import Planner, ZERO
from replay_scans import directional, OFFSET, POSE, TF
from robot import cloud, stamp, interlock, matrix


class Monitor:
    def __init__(self):
        self.streak = 0
        self.counts = Counter()

    def record(self, reason):
        self.streak = self.streak+1 if reason=='straight' else 0
        label = reason if self.streak==0 else ('ready_preview' if self.streak>=3 else 'confirming')
        self.counts[label] += 1
        return label

    def observe(self, scan, transform=TF):
        try:
            hits = cloud(scan, transform)
        except ValueError as e:
            return str(e)
        if len(hits)<120 or not np.isfinite(hits).all():
            return 'invalid'
        # Cold starts avoid pretending that the stationary robot followed a command.
        u,state = Planner()._propose(POSE,np.array([.30,0.]),hits,0.)
        if state!='tracking':
            return state
        if u[0]<=0 or np.max(np.abs(u[1:]))>1e-7:
            return 'not_straight'
        status = directional(hits,u)
        return 'straight' if status in ('rear_only','observed') else status


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('lab_readiness',enable_rosout=False)
    buf = Buffer()
    listener = TransformListener(buf,node)
    data = {}
    for kind,key in [(LaserScan,'/scan_raw'),(Odometry,'/odom'),(Imu,'/imu')]:
        node.create_subscription(kind,key,lambda m,k=key: data.update({k:(m,time.monotonic())}),
                                 qos_profile_sensor_data)
    monitor = Monitor()
    last = None
    times = []
    start = time.monotonic()
    try:
        while time.monotonic()-start<15 and sum(monitor.counts.values())<60:
            rclpy.spin_once(node,timeout_sec=.05)
            if len(data)<3:
                continue
            pairs = [data[k] for k in ('/scan_raw','/odom','/imu')]
            scan,odom,imu = [p[0] for p in pairs]
            stamps = [stamp(m) for m in (scan,odom,imu)]
            if stamps[0]==last:
                continue
            if last is not None and not 0<stamps[0]-last<=.18:
                monitor.streak = 0
            last = stamps[0]
            def health():
                return interlock(node.get_clock().now().nanoseconds*1e-9,time.monotonic(),
                                 stamps,[p[1] for p in pairs],ZERO)
            t = time.monotonic()
            reason = health()
            if reason=='ok':
                try:
                    if (odom.child_frame_id!='base_footprint' or scan.header.frame_id!='lidar_frame'
                            or odom.header.frame_id!='odom'):
                        raise ValueError('frames')
                    tr = buf.lookup_transform('base_footprint','lidar_frame',
                                              Time.from_msg(scan.header.stamp)).transform
                    if not (np.allclose(matrix(tr.rotation),np.eye(3),atol=.001)
                            and np.allclose([tr.translation.x,tr.translation.y],OFFSET,atol=.001)):
                        raise ValueError('mount')
                    reason = monitor.observe(scan,tr)
                    if health()!='ok':
                        reason = 'stale_after_compute'
                except Exception as e:
                    reason = str(e) if isinstance(e,ValueError) else type(e).__name__
            times.append(1000*(time.monotonic()-t))
            monitor.record(reason)
        print(json.dumps(dict(preview_only=True,frames=len(times),counts=dict(monitor.counts),
                              topics=list(data),p95_ms=round(float(np.percentile(times,95)),2)
                              if times else None)))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
