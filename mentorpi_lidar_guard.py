"""Independent LiDAR candidate relay, deliberately dry-run only."""
import json
import math
import time

def check(d,now):
    try:
        stamp=d["stamp_ns"]
        v=float(d["forward_mps"]); w=float(d["yaw_rad_s"])
        if type(stamp) is not int or not 0<=now-stamp<=250_000_000:
            return 0.,0.
        if not math.isfinite(v) or not math.isfinite(w):
            return 0.,0.
        # Reused-beam proposals are diagnostic only.
        if d.get("reused_beams",1)!=0 or d.get("invalid_beams",1)!=0:
            return 0.,0.
        if d["event"]=="forward_candidate" and abs(v-.05)<1e-9 and w==0:
            return v,w
        if d["event"]=="turn_candidate" and v==0 and 0<abs(w)<=.15:
            return v,w
    except (KeyError,TypeError,ValueError,OverflowError):
        pass
    return 0.,0.

def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    class Relay(Node):
        def __init__(self):
            super().__init__("mentorpi_lidar_guard")
            self.latest=None
            self.last_stamp=0
            self.received=0.
            self.clear_since=None
            self.pub=self.create_publisher(String,"~/decision",10)
            self.sub=self.create_subscription(String,"/mentorpi_lidar_shadow/decision",self.receive,1)
            self.timer=self.create_timer(.05,self.tick)
        def receive(self,msg):
            try:
                d=json.loads(msg.data)
                if not isinstance(d,dict) or type(d.get("stamp_ns")) is not int or d["stamp_ns"]<=self.last_stamp:
                    raise ValueError("invalid stamp")
                self.last_stamp=d["stamp_ns"]
                self.latest=d
                self.received=time.monotonic()
                if not any(check(d,self.get_clock().now().nanoseconds)):
                    self.clear_since=None
            except (ValueError,TypeError):
                self.latest=None
                self.clear_since=None
        def tick(self):
            now=time.monotonic()
            v,w=check(self.latest or {},self.get_clock().now().nanoseconds) if now-self.received<=.25 else (0.,0.)
            reason="rejected_or_stale"
            if not (v or w):
                self.clear_since=None
            else:
                if self.clear_since is None:
                    self.clear_since=now
                if now-self.clear_since<.5:
                    v,w=0.,0.
                    reason="clearance_hold"
                else:
                    reason="accepted_dry_run"
            self.pub.publish(String(data=json.dumps(dict(enabled=False,forward_mps=v,yaw_rad_s=w,reason=reason))))
    rclpy.init()
    n=Relay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
if __name__=="__main__":
    main()
