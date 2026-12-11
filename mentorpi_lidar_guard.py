"""Fail-closed, opt-in LiDAR-only candidate actuator for surveyed flat floors.

No Nav2. Default dry-run. Exclusive /cmd_vel writer required before arming.
Uses a fresh LaserScan-derived decision and a fresh Odometry message.
"""
import json
import math
import time


def check(d, now):
    """Pure command validator; a whole-scan dropout count is diagnostic, not a veto."""
    try:
        stamp = d["stamp_ns"]
        v = float(d["forward_mps"])
        w = float(d["yaw_rad_s"])
        if type(stamp) is not int or not 0 <= now - stamp <= 250_000_000:
            return 0., 0.
        if not math.isfinite(v) or not math.isfinite(w):
            return 0., 0.
        if d.get("reused_beams") != 0:
            return 0., 0.
        if d.get("coverage_model") != "isolated_gap_shadow_v3":
            return 0., 0.
        if type(d.get("invalid_beams")) is not int or not 0 <= d["invalid_beams"] <= 2000:
            return 0., 0.
        if d["event"] == "forward_candidate" and abs(v - .05) < 1e-9 and w == 0:
            return v, w
        if d["event"] == "turn_candidate" and v == 0 and 0 < abs(w) <= .15:
            return v, w
    except (KeyError, TypeError, ValueError, OverflowError):
        pass
    return 0., 0.


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist

    class Relay(Node):
        def __init__(self):
            super().__init__("mentorpi_lidar_guard")
            self.declare_parameter("enable_motion", False)
            self.enabled = bool(self.get_parameter("enable_motion").value)
            self.latest = None
            self.last_stamp = 0
            self.received = 0.
            self.odom_received = 0.
            self.clear_since = None
            self.pub = self.create_publisher(String, "~/decision", 10)
            self.motor = self.create_publisher(Twist, "/cmd_vel", 10) if self.enabled else None
            self.sub = self.create_subscription(
                String, "/mentorpi_lidar_shadow/decision", self.receive, 1)
            self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom, 10)
            self.timer = self.create_timer(.05, self.tick)
            self.get_logger().warning(
                "MOTION ENABLED: supervised flat-floor only" if self.enabled
                else "DRY RUN: no motor publisher")

        def odom(self, msg):
            # Fresh arrival is necessary, though not proof the odometry estimator is healthy.
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            ros_now = self.get_clock().now().nanoseconds
            if 0 <= ros_now - stamp_ns <= 250_000_000:
                self.odom_received = time.monotonic()

        def receive(self, msg):
            try:
                d = json.loads(msg.data)
                if (not isinstance(d, dict) or
                        type(d.get("stamp_ns")) is not int or
                        d["stamp_ns"] <= self.last_stamp):
                    raise ValueError("invalid stamp")
                self.last_stamp = d["stamp_ns"]
                self.latest = d
                self.received = time.monotonic()
                if not any(check(d, self.get_clock().now().nanoseconds)):
                    self.clear_since = None
            except (ValueError, TypeError):
                self.latest = None
                self.clear_since = None

        def tick(self):
            now = time.monotonic()
            recent_scan = now - self.received <= .25
            recent_odom = now - self.odom_received <= .25
            v, w = (check(self.latest or {}, self.get_clock().now().nanoseconds)
                    if recent_scan and recent_odom else (0., 0.))
            reason = "rejected_or_stale"
            if not (v or w):
                self.clear_since = None
            else:
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since < .5:
                    v, w = 0., 0.
                    reason = "clearance_hold"
                else:
                    reason = "accepted"
            active = self.enabled and recent_scan and recent_odom
            if self.motor is not None:
                cmd = Twist()
                cmd.linear.x = v if active else 0.
                cmd.angular.z = w if active else 0.
                self.motor.publish(cmd)
            self.pub.publish(String(data=json.dumps(dict(
                enabled=active, forward_mps=v, yaw_rad_s=w, reason=reason,
                scan_fresh=recent_scan, odom_fresh=recent_odom))))

        def stop(self):
            if self.motor is not None:
                self.motor.publish(Twist())

    rclpy.init()
    n = Relay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.stop()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
