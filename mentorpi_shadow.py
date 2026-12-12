"""MentorPi ROS 2 sensor-only navigation diagnostics. No actuator publisher."""
import json
import time
from collections import deque
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation
from threadpoolctl import threadpool_limits

from iit_mandi_navigation import ARENA_KL, ARENA_SCALE, Config, Navigator, to_sensor
from mentorpi_profile import WIDTH_M, LENGTH_M, PLANNING_RADIUS_M, planning_radius
from mentorpi_flat import flat_proposal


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


def tilt_correct(sensor_tf, pivot_tf, imu_mount_r, imu_rpy):
    """Correct sensor TF using filtered IMU RPY in radians, retaining odom yaw.
    Assumes imu_link orientation in a Z-up reference; validate on hardware.
    """
    sensor_r, sensor_t = sensor_tf
    pivot_r, pivot_t = pivot_tf
    world_body = Rotation.from_euler("xyz", imu_rpy).as_matrix() @ imu_mount_r.T
    roll, pitch, _ = Rotation.from_matrix(world_body).as_euler("xyz")
    yaw = np.arctan2(pivot_r[1, 0], pivot_r[0, 0])
    desired = Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()
    delta = desired @ pivot_r.T
    return (delta @ sensor_r, pivot_t + delta @ (sensor_t-pivot_t)), (roll, pitch)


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
    from geometry_msgs.msg import Vector3Stamped
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from tf2_ros import Buffer, TransformListener, TransformException

    class ShadowNode(Node):
        def __init__(self):
            super().__init__("mentorpi_shadow")
            def param(k, default):
                return self.declare_parameter(k, default).value

            self.world = param("world_frame", "odom")
            self.body = param("body_frame", "base_footprint")
            self.pivot = param("attitude_body_frame", "base_link")
            self.imu_gap = param("imu_max_gap_s", .08)
            self.imu_samples = deque(maxlen=150)
            self.imu_sub = self.create_subscription(Vector3Stamped,
                param("imu_topic", "/imu/rpy/filtered"), self.imu_cb, qos_profile_sensor_data)
            if not np.isfinite(self.imu_gap) or self.imu_gap <= 0:
                raise ValueError("Invalid IMU timestamp tolerance")
            self.goal = np.array([param("goal_x_m", 1.), param("goal_y_m", 0.)])*ARENA_SCALE
            self.flat = param("flat_floor", False)
            self.level_calibrate = param("calibrate_level_floor", False)
            self.level_reference = None
            if self.level_calibrate and not self.flat:
                raise ValueError("Level reference requires surveyed flat-floor shadow mode")
            self.relative_goal = param("relative_goal_m", 0.)
            self.flat_bounds = np.asarray(param("surveyed_bounds_m", [0.,0.,0.,0.]))*ARENA_SCALE
            self.goal_initialized = False
            if self.flat and (self.flat_bounds.shape != (4,) or not np.isfinite(self.flat_bounds).all()
                              or np.any(self.flat_bounds[2:] <= self.flat_bounds[:2])):
                raise ValueError("Flat mode requires explicit surveyed odom rectangle xmin,ymin,xmax,ymax")
            if not np.isfinite(self.relative_goal) or self.relative_goal < 0:
                raise ValueError("Invalid relative goal")
            width = param("width_m", WIDTH_M)
            length = param("length_m", LENGTH_M)
            radius = planning_radius(width, length, param("planning_radius_m", PLANNING_RADIUS_M))
            self.stride = param("cloud_stride", 2)
            self.max_age = param("max_age_s", .5)
            slop = param("sync_slop_s", .08)
            if not (self.stride >= 1 and min(width,length,self.max_age,slop)>0 and
                    np.isfinite([width,length,self.max_age,slop,*self.goal]).all()):
                raise ValueError("Invalid geometry, goal or synchronization parameters")
            self.config = replace(Config(), width=width*ARENA_SCALE,length=length*ARENA_SCALE,
                                  minimum_body_radius=radius*ARENA_SCALE, recovery=False, schedule="paper", heading_aware=True, kl_threshold=ARENA_KL)
            self.tf = Buffer()
            self.listener = TransformListener(self.tf,self)
            self.publisher = self.create_publisher(String,"~/decision",10)
            self.nav = None
            self.last_stamp = None
            self.laser = Subscriber(self,LaserScan,param("scan_topic","/scan_raw"),qos_profile=qos_profile_sensor_data)
            self.depth = Subscriber(self,PointCloud2,param("cloud_topic","/ascamera/camera_publisher/depth0/points"),qos_profile=qos_profile_sensor_data)
            self.sync = ApproximateTimeSynchronizer([self.laser,self.depth],queue_size=6,slop=slop)
            self.pending = None
            self.sync.registerCallback(self.enqueue)
            self.process_timer = self.create_timer(.02, self.process_pending)
            self.started = time.monotonic()
            self.last_pair = self.started
            self.timer = self.create_timer(1.,self.watchdog)

        def imu_cb(self, msg):
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            rpy = np.array([msg.vector.x, msg.vector.y, msg.vector.z])
            if stamp > 0 and msg.header.frame_id and np.isfinite(rpy).all() and np.all(np.abs(rpy) <= np.pi + .01):
                self.imu_samples.append((stamp, msg.header.frame_id, rpy))

        def compensate(self, sensor_tf, stamp):
            candidates = [sample for sample in self.imu_samples
                          if abs(sample[0]-stamp.nanoseconds) <= self.imu_gap*1e9]
            if not candidates:
                raise ValueError("No timestamp-matched IMU orientation")
            imu_ns, frame, rpy = min(candidates, key=lambda sample: abs(sample[0]-stamp.nanoseconds))
            mount_r, _ = rigid(self.tf.lookup_transform(self.pivot, frame, stamp).transform)
            pivot = self.lookup(self.pivot, stamp)
            if self.level_calibrate:
                def gravity_body(angles):
                    return (Rotation.from_euler("xyz", angles).as_matrix() @ mount_r.T).T @ np.array([0.,0.,1.])
                if self.level_reference is None:
                    samples = [x for x in self.imu_samples if x[1] == frame]
                    if len(samples)<40 or samples[-1][0]-samples[0][0]<2e9:
                        raise ValueError("Level calibration collecting stationary samples")
                    g = np.array([gravity_body(x[2]) for x in samples])
                    mean = g.mean(axis=0)
                    mean /= np.linalg.norm(mean)
                    spread = np.max(np.arccos(np.clip(g @ mean,-1.,1.)))
                    tilt = np.arccos(np.clip(mean[2],-1.,1.))
                    if spread > np.deg2rad(.5) or tilt > np.deg2rad(10):
                        raise ValueError("Level calibration rejected: unstable or excessive initial tilt")
                    self.level_reference = Rotation.align_vectors([[0.,0.,1.]],[mean])[0]
                    self.get_logger().info("Stationary level-floor reference established; shadow only")
                g = self.level_reference.apply(gravity_body(rpy))
                roll = float(np.arctan2(g[1],g[2]))
                pitch = float(np.arctan2(-g[0],np.hypot(g[1],g[2])))
                pivot_r,pivot_t = pivot
                yaw = np.arctan2(pivot_r[1,0],pivot_r[0,0])
                desired = Rotation.from_euler("xyz",[roll,pitch,yaw]).as_matrix()
                delta = desired @ pivot_r.T
                sensor_r,sensor_t = sensor_tf
                corrected = (delta @ sensor_r,pivot_t+delta @ (sensor_t-pivot_t))
                attitude = (roll,pitch)
            else:
                corrected, attitude = tilt_correct(sensor_tf,pivot,mount_r,rpy)
            if abs(attitude[0]) > self.config.roll_max or abs(attitude[1]) > self.config.pitch_max:
                raise ValueError("Measured attitude exceeds nominal terrain limits")
            return corrected, attitude, imu_ns

        def status(self, event, **fields):
            self.publisher.publish(String(data=json.dumps(dict(event=event,**fields),allow_nan=False)))

        def watchdog(self):
            if time.monotonic()-self.last_pair > 1.:
                self.nav = None
                self.status("waiting_for_synchronized_sensors")

        def lookup(self, frame, stamp):
            return rigid(self.tf.lookup_transform(self.world,frame,stamp).transform)

        def enqueue(self, scan, cloud):
            self.last_pair = time.monotonic()
            # Keep one pair until TF catches up; do not block the executor.
            if self.pending is None:
                self.pending = (scan, cloud, self.last_pair)

        def process_pending(self):
            if self.pending is None:
                return
            scan, cloud, queued = self.pending
            st, ct = [Time.from_msg(m.header.stamp) for m in (scan, cloud)]
            ns = [st.nanoseconds, ct.nanoseconds]
            if not fresh_pair(ns, self.get_clock().now().nanoseconds, self.max_age) or time.monotonic()-queued > .20:
                self.pending = None
                self.nav = None
                self.status("pair_wait_expired")
                return
            required = [(scan.header.frame_id, st), (cloud.header.frame_id, ct),
                        (self.body, ct), (self.pivot, st), (self.pivot, ct)]
            if not all(self.tf.can_transform(self.world, frame, stamp) for frame, stamp in required):
                return
            self.pending = None
            self.pair(scan, cloud, queued)

        def pair(self, scan, cloud, queued):
            started = time.monotonic()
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
                camera_uncorrected = camera
                camera, attitude, imu_camera_ns = self.compensate(camera, times[1])
                laser, _, imu_laser_ns = self.compensate(laser, times[0])
                ns.extend([imu_camera_ns, imu_laser_ns])
                if not fresh_pair(ns, self.get_clock().now().nanoseconds, self.max_age):
                    self.nav = None
                    self.status("invalid_or_stale_imu")
                    return
                points = depth_xyz(cloud,self.stride)
                hits = laser_xyz(scan)
                if len(points)<10 or not len(hits):
                    self.nav = None
                    self.status("insufficient_sensor_data",depth_points=len(points),laser_hits=len(hits))
                    return
                xyz,sensor,state,obstacles = prepare_inputs(points,hits,camera,laser,body)
                if not self.goal_initialized:
                    if self.relative_goal > 0:
                        self.goal = state[:2]+self.relative_goal*ARENA_SCALE*np.array([np.cos(state[2]),np.sin(state[2])])
                    self.goal_initialized = True
                if self.flat:
                    if max(abs(attitude[0]),abs(attitude[1])) > np.deg2rad(5):
                        self.status("flat_tilt_rejected",attitude_rad=list(attitude))
                        return
                    world = points @ camera[0].T + camera[1]
                    # Above-floor returns and below-floor anomalies are vetoes.
                    depth_obstacles = world[np.abs(world[:,2]-body[1][2])>.025,:2]*ARENA_SCALE
                    def near_report(xy, z=None):
                        delta = (xy-state[:2])/ARENA_SCALE
                        cs,sn = np.cos(state[2]),np.sin(state[2])
                        forward = delta[:,0]*cs+delta[:,1]*sn
                        lateral = -delta[:,0]*sn+delta[:,1]*cs
                        ids = np.flatnonzero((forward>=0)&(forward<=.5)&(np.abs(lateral)<=.20))
                        if not len(ids):
                            return dict(count=0,nearest=None)
                        i = ids[np.argmin(np.linalg.norm(delta[ids],axis=1))]
                        return dict(count=int(len(ids)),nearest=[float(forward[i]),float(lateral[i])],
                                    height_m=float(z[i]) if z is not None else None)
                    zrel = world[:,2]-body[1][2]
                    near_depth = near_report(depth_obstacles,zrel[np.abs(zrel)>.025])
                    near_lidar = near_report(obstacles)
                    # Diagnostic only: test if the close patch is a horizontal surface.
                    delta = world[:,:2]-body[1][:2]
                    cs,sn = np.cos(state[2]),np.sin(state[2])
                    forward = delta[:,0]*cs+delta[:,1]*sn
                    lateral = -delta[:,0]*sn+delta[:,1]*cs
                    patch = np.column_stack((forward,lateral,zrel))
                    patch = patch[(forward>.22)&(forward<.50)&(np.abs(lateral)<.18)&(np.abs(zrel)<.15)]
                    plane = dict(count=len(patch))
                    if len(patch)>=30:
                        centroid = patch.mean(axis=0)
                        _,singular,vh = np.linalg.svd(patch-centroid,full_matrices=False)
                        normal = vh[-1]
                        if normal[2]<0:
                            normal=-normal
                        residual = (patch-centroid)@normal
                        plane.update(height_m=float(centroid[2]),
                                     tilt_deg=float(np.degrees(np.arccos(np.clip(normal[2],-1,1)))),
                                     rms_m=float(np.sqrt(np.mean(residual**2))),
                                     xy_span_m=np.ptp(patch[:,:2],axis=0).tolist(),
                                     height_quantiles_m=np.quantile(patch[:,2],[.05,.5,.95]).tolist())
                    raw_world = points @ camera_uncorrected[0].T + camera_uncorrected[1]
                    raw_z = raw_world[:,2]-body[1][2]
                    raw_mask = np.abs(raw_z)>.025
                    raw_near = near_report(raw_world[raw_mask,:2]*ARENA_SCALE,raw_z[raw_mask])
                    # Diagnostic comparison only; never suppress corrected depth returns.
                    combined = np.vstack((obstacles,depth_obstacles))
                    u,event,diag = flat_proposal(state,self.goal,combined,self.flat_bounds,self.config)
                    if not fresh_pair(ns,self.get_clock().now().nanoseconds,self.max_age):
                        self.status("expired_during_planning")
                        return
                    self.status(event,mode="surveyed_flat_shadow",stamp_ns=ns[1],
                                forward_mps=float(u[0]/ARENA_SCALE),lateral_mps=0.,
                                yaw_rad_s=float(diag.get('planned_yaw_rad_s',u[0]*np.tan(u[1])/self.config.wheelbase)),
                                pose_xy_m=(state[:2]/ARENA_SCALE).tolist(),
                                goal_xy_m=(self.goal/ARENA_SCALE).tolist(),
                                depth_obstacles=len(depth_obstacles),laser_hits=len(hits),
                                near_depth=near_depth,near_lidar=near_lidar,near_plane=plane,
                                near_depth_without_imu=raw_near,attitude_rad=list(attitude),
                                oldest_sensor_stamp_ns=min(ns),level_calibrated=self.level_reference is not None,
                                callback_ms=1000*(time.monotonic()-started),**diag)
                    return
                height = (camera[1]-body[1])[2]
                if not np.isfinite(height) or height <= 0:
                    raise ValueError("body_frame must have its origin at ground level")
                if self.nav is None:
                    self.nav = Navigator(self.goal,"adaptive",replace(self.config,sensor_height=height*ARENA_SCALE))
                self.nav.capture_terrain = True
                self.nav.last_terrain = None
                u,record = self.nav.act(xyz,sensor,state,obstacle_xy=obstacles)
                terrain = self.nav.last_terrain
                diagnostic = dict(candidate_count=record.get("candidate_count"), kl=record.get("kl"),
                                  gp_update=record.get("gp_update"), solver_calls=record.get("solve"),
                                  goal_bearing_error_deg=float(np.degrees(np.arctan2(
                                      np.sin(np.arctan2(*(self.goal-state[:2])[::-1])-state[2]),
                                      np.cos(np.arctan2(*(self.goal-state[:2])[::-1])-state[2])))))
                if terrain is not None:
                    center = tuple(np.array(terrain.shape)//2)
                    diagnostic.update(
                        center_supported=bool(terrain.support_mask[center]),
                        supported_cells=int(np.count_nonzero(terrain.support_mask)),
                        pose_margin_m=float(terrain.margins(state[:2],state[2])[0]/ARENA_SCALE),
                        direct_clear_m=float(record["direct_clear_m"]/ARENA_SCALE) if record.get("direct_clear_m") is not None else None,
                        nearest_depth_xy_m=float(np.min(np.linalg.norm(self.nav.last_world[:,:2]-state[:2],axis=1))/ARENA_SCALE),
                        nearest_lidar_xy_m=float(np.min(np.linalg.norm(obstacles-state[:2],axis=1))/ARENA_SCALE))
                callback_ms = 1000 * (time.monotonic() - started)
                if not fresh_pair(ns, self.get_clock().now().nanoseconds, self.max_age):
                    self.nav = None
                    self.status("expired_during_planning", stamp_ns=ns[1], callback_ms=callback_ms)
                    return
                self.status(record["event"],stamp_ns=ns[1],depth_points=len(points),laser_hits=len(hits),
                            forward_mps=float(u[0]/ARENA_SCALE),lateral_mps=0.,
                            yaw_rad_s=float(u[0]*np.tan(u[1])/self.config.wheelbase),
                            roll_rad=float(attitude[0]),pitch_rad=float(attitude[1]),
                            odom_yaw_rad=float(state[2]),imu_gap_ms=abs(imu_camera_ns-ns[1])/1e6,
                            callback_ms=callback_ms,queue_ms=1000*(started-queued),**diagnostic)
            except (TransformException,ValueError,TypeError,np.linalg.LinAlgError) as exc:
                self.nav = None
                self.status("unavailable",reason=str(exc))

    rclpy.init()
    node = ShadowNode()
    try:
        with threadpool_limits(limits=1):
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

