"""Guarded MentorPi flat-floor decision relay. Dry-run by default.

Not a safety-rated controller. Requires a verified downstream motor watchdog,
physical emergency stop and exclusive command ownership before enabling output.
Run in a separate process from the planner.
"""
import json
import math
import time

from mentorpi_profile import FLAT_FORWARD_MPS, FLAT_YAW_RAD_S, FLAT_MODEL
MAX_AGE = .25

def safe_command(data, now_ns):
    """Return (forward, yaw) or zero; never trust missing/invalid fields."""
    try:
        if data["event"] != "flat_proposal" or data["mode"] != "surveyed_flat_shadow" or data.get("flat_speed_model") != FLAT_MODEL:
            return 0., 0.
        stamp = data["oldest_sensor_stamp_ns"]
        if type(stamp) is not int or not 0 <= now_ns-stamp <= int(MAX_AGE*1e9):
            return 0., 0.
        v,w,lat,margin,pose = (float(data[k]) for k in
            ("forward_mps","yaw_rad_s","lateral_mps","forward_guard_margin_m","flat_pose_margin_m"))
        if not all(map(math.isfinite,(v,w,lat,margin,pose))):
            return 0., 0.
        if not (0 <= v <= FLAT_FORWARD_MPS + 1e-9 and abs(w)<=FLAT_YAW_RAD_S and abs(lat)<1e-9 and margin>=.015 and pose>=.015):
            return 0., 0.
        return v,w
    except (KeyError,ValueError,TypeError,OverflowError):
        return 0.,0.

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String

    class Relay(Node):
        def __init__(self):
            super().__init__("mentorpi_guard")
            self.enabled = self.declare_parameter("enable_motion",False).value
            if self.enabled:
                raise ValueError("Experimental flat-floor proposals are shadow-only pending physical braking validation")
            self.output = self.declare_parameter("output_topic","/cmd_vel").value
            self.latest = None
            self.received = -math.inf
            self.last_stamp = 0
            self.received_count = 0
            self.receive_reason = 'no_message'
            self.clear_since = None
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.VOLATILE,
                           reliability=ReliabilityPolicy.RELIABLE)
            self.sub=self.create_subscription(String,"/mentorpi_shadow/decision",self.receive,qos)
            self.pub=self.create_publisher(Twist,self.output,qos) if self.enabled else None
            self.diag=self.create_publisher(String,"~/decision",qos)
            self.timer=self.create_timer(.05,self.tick)
        def receive(self,msg):
            self.received_count += 1
            try:
                d=json.loads(msg.data)
                if not isinstance(d,dict):
                    raise ValueError("not an object")
                stamp=d.get("stamp_ns",0)
                if type(stamp) is not int or stamp<=self.last_stamp:
                    self.latest=None
                    self.clear_since=None
                    self.receive_reason = 'missing_or_nonmonotonic_stamp:' + str(d.get('event'))
                    return
                self.last_stamp=stamp
                self.latest=d
                if not any(safe_command(d,self.get_clock().now().nanoseconds)):
                    self.clear_since=None
                self.received=time.monotonic()
                self.receive_reason = 'received'
            except (ValueError,TypeError):
                self.latest=None
                self.clear_since=None
                self.receive_reason = 'invalid_json'
        def command(self,v,w):
            if self.pub is not None:
                t=Twist()
                t.linear.x=v
                t.angular.z=w
                self.pub.publish(t)
        def tick(self):
            v,w=0.,0.
            age_ms = None
            receipt_ms = None
            reason = self.receive_reason
            event = None
            if self.latest is not None:
                event = self.latest.get("event")
                now_ns = self.get_clock().now().nanoseconds
                age_ms = (now_ns-self.latest["stamp_ns"])/1e6
                receipt_ms = (time.monotonic()-self.received)*1000
                if receipt_ms > MAX_AGE*1000:
                    reason = "receipt_timeout"
                else:
                    v,w=safe_command(self.latest,now_ns)
                    if v > 0 or abs(w)>1e-9:
                        reason = "accepted"
                    elif event != "flat_proposal":
                        reason = "planner_stop"
                    elif not 0 <= age_ms <= MAX_AGE*1000:
                        reason = "sensor_stamp_age"
                    else:
                        reason = "proposal_fields_rejected"
            if v <= 0 and abs(w)<=1e-9:
                self.clear_since = None
            elif self.clear_since is None:
                self.clear_since = time.monotonic()
                v,w=0.,0.
                reason="clearance_hold"
            elif time.monotonic()-self.clear_since < .5:
                v,w=0.,0.
                reason="clearance_hold"
            self.command(v,w)
            self.diag.publish(String(data=json.dumps(dict(enabled=self.enabled,
                forward_mps=v,yaw_rad_s=w,output_topic=self.output,
                reason=reason,source_event=event,sensor_age_ms=age_ms,
                receipt_age_ms=receipt_ms,received_count=self.received_count))))
        def stop(self):
            self.command(0.,0.)

    rclpy.init()
    node=Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=="__main__":
    main()

