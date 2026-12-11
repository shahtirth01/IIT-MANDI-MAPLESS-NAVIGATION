"""MentorPi ROS 2 sensor-only navigation diagnostics. No actuator publisher."""
import json
import time
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation
from threadpoolctl import threadpool_limits

from iit_mandi_navigation import ARENA_KL, ARENA_SCALE, Config, Navigator, to_sensor


def depth_xyz(msg, stride):
    """Read organized or unorganized XYZ while respecting row padding and byte order."""
    fields = {f.name: f for f in msg.fields}
    endian = ">" if msg.is_bigendian else "<"
    names = ("x", "y", "z")
    formats, offsets = [], []
    for name in names:
        field = fields.get(name)
        if field is None or field.count != 1 or field.datatype not in (7, 8):
            raise ValueError("Depth cloud needs scalar FLOAT32 or FLOAT64 x, y and z fields")
        formats.append(endian + ("f4" if field.datatype == 7 else "f8"))
        offsets.append(field.offset)
    dtype = np.dtype(dict(names=names, formats=formats, offsets=offsets, itemsize=msg.point_step))
    cloud = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                       strides=(msg.row_step, msg.point_step))[::stride, ::stride]
    xyz = np.column_stack([cloud[n].ravel() for n in names])
    return xyz[np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > .01)]


def laser_xyz(msg):
    ranges = np.asarray(msg.ranges)
    valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max) & (ranges > 0)
    angles = msg.angle_min + np.flatnonzero(valid)*msg.angle_increment
    return np.column_stack((ranges[valid]*np.cos(angles), ranges[valid]*np.sin(angles), np.zeros(len(angles))))


def rigid(transform):
    t, q = transform.translation, transform.rotation
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), np.array([t.x, t.y, t.z])


def prepare_inputs(depth, laser, camera_tf, laser_tf, body_tf):
    camera_r, camera_t = camera_tf
    laser_r, laser_t = laser_tf
    body_r, body_t = body_tf
    yaw = np.arctan2(body_r[1, 0], body_r[0, 0])
    sensor = np.r_[camera_t*ARENA_SCALE, yaw]
    depth_world = (depth @ camera_r.T + camera_t)*ARENA_SCALE
    laser_world_xy = ((laser @ laser_r.T + laser_t)*ARENA_SCALE)[:, :2]
    return to_sensor(depth_world, sensor), sensor, np.r_[body_t[:2]*ARENA_SCALE, yaw], laser_world_xy


def fresh_pair(stamps_ns, now_ns, max_age_s):
    limit_ns = round(max_age_s * 1_000_000_000)
    return all(t > 0 and 0 <= now_ns - t <= limit_ns for t in stamps_ns)


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import String
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from tf2_ros import Buffer, TransformListener, TransformException

    class ShadowNode(Node):
        def __init__(self):
            super().__init__("mentorpi_shadow")
            def param(k, default):
                return self.declare_parameter(k, default).value

            self.world = param("world_frame", "odom")
            self.body = param("body_frame", "base_footprint")
            self.goal = np.array([param("goal_x_m", 1.), param("goal_y_m", 0.)])*ARENA_SCALE
            width = param("width_m", .171)
            length = param("length_m", .212)
            self.stride = param("cloud_stride", 2)
            self.max_age = param("max_age_s", .5)
            slop = param("sync_slop_s", .08)
            if not (self.stride >= 1 and min(width,length,self.max_age,slop)>0 and
                    np.isfinite([width,length,self.max_age,slop,*self.goal]).all()):
                raise ValueError("Invalid geometry, goal or synchronization parameters")
            self.config = replace(Config(), width=width*ARENA_SCALE,length=length*ARENA_SCALE,
                                  recovery=True, heading_aware=True, kl_threshold=ARENA_KL)
            self.tf = Buffer()
            self.listener = TransformListener(self.tf,self)
            self.publisher = self.create_publisher(String,"~/decision",10)
            self.nav = None
            self.last_stamp = None
            self.laser = Subscriber(self,LaserScan,param("scan_topic","/scan_raw"),qos_profile=qos_profile_sensor_data)
            self.depth = Subscriber(self,PointCloud2,param("cloud_topic","/ascamera/camera_publisher/depth0/points"),qos_profile=qos_profile_sensor_data)
            self.sync = ApproximateTimeSynchronizer([self.laser,self.depth],queue_size=6,slop=slop)
            self.sync.registerCallback(self.pair)
            self.started = time.monotonic()
            self.last_pair = self.started
            self.timer = self.create_timer(1.,self.watchdog)

        def status(self, event, **fields):
            self.publisher.publish(String(data=json.dumps(dict(event=event,**fields),allow_nan=False)))

        def watchdog(self):
            if time.monotonic()-self.last_pair > 1.:
                self.nav = None
                self.status("waiting_for_synchronized_sensors")

        def lookup(self, frame, stamp):
            return rigid(self.tf.lookup_transform(self.world,frame,stamp).transform)

        def pair(self, scan, cloud):
            self.last_pair = time.monotonic()
            try:
                times = [Time.from_msg(m.header.stamp) for m in (scan,cloud)]
                ns = [t.nanoseconds for t in times]
                now = self.get_clock().now().nanoseconds
                if not fresh_pair(ns, now, self.max_age):
                    self.nav = None
                    self.status("invalid_or_stale_stamp")
                    return
                if self.last_stamp is not None and not 0 < (ns[1]-self.last_stamp)*1e-9 <= self.max_age:
                    self.nav = None
                self.last_stamp = ns[1]
                camera = self.lookup(cloud.header.frame_id,times[1])
                laser = self.lookup(scan.header.frame_id,times[0])
                body = self.lookup(self.body,times[1])
                points = depth_xyz(cloud,self.stride)
                hits = laser_xyz(scan)
                if len(points)<10 or not len(hits):
                    self.nav = None
                    self.status("insufficient_sensor_data",depth_points=len(points),laser_hits=len(hits))
                    return
                xyz,sensor,state,obstacles = prepare_inputs(points,hits,camera,laser,body)
                height = (camera[1]-body[1])[2]
                if not np.isfinite(height) or height <= 0:
                    raise ValueError("body_frame must have its origin at ground level")
                if self.nav is None:
                    self.nav = Navigator(self.goal,"adaptive",replace(self.config,sensor_height=height*ARENA_SCALE))
                u,record = self.nav.act(xyz,sensor,state,obstacle_xy=obstacles)
                callback_ms = 1000 * (time.monotonic() - self.last_pair)
                if not fresh_pair(ns, self.get_clock().now().nanoseconds, self.max_age):
                    self.nav = None
                    self.status("expired_during_planning", stamp_ns=ns[1], callback_ms=callback_ms)
                    return
                self.status(record["event"],stamp_ns=ns[1],depth_points=len(points),laser_hits=len(hits),
                            forward_mps=float(u[0]/ARENA_SCALE),lateral_mps=0.,
                            yaw_rad_s=float(u[0]*np.tan(u[1])/self.config.wheelbase),
                            callback_ms=callback_ms)
            except (TransformException,ValueError,TypeError,np.linalg.LinAlgError) as exc:
                self.nav = None
                self.status("unavailable",reason=str(exc))

    rclpy.init()
    node = ShadowNode()
    try:
        with threadpool_limits(limits=1):
            rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
