"""LiDAR-only supervised flat-floor baseline. Shadow only; no actuator publisher.
Requires a surveyed enclosed floor without low obstacles or drop-offs.
Unknown scan sectors are not treated as free space.
"""
import json
import math
from mentorpi_profile import WIDTH_M, LENGTH_M, PLANNING_RADIUS_M, planning_radius
import numpy as np
from scipy.spatial.transform import Rotation

def propose(ranges, angles, rmin, rmax, rotation, translation, bearing, distance, radius=PLANNING_RADIUS_M, diagnostics=None):
    """Conservative local candidates in body frame, units metres/radians."""
    r=np.asarray(ranges,dtype=float)
    a=np.asarray(angles,dtype=float)
    valid=np.isfinite(r)&(r>=rmin)&(r<=rmax)&(r>0)
    if len(r)<30 or valid.sum()<30:
        return 0.,0.,"insufficient_scan"
    p=np.column_stack((r[valid]*np.cos(a[valid]),r[valid]*np.sin(a[valid]),np.zeros(valid.sum())))
    p=(p@rotation.T+translation)[:,:2]
    required=radius+.05+.015
    if np.min(np.linalg.norm(p,axis=1))<required:
        return 0.,0.,"pose_blocked"
    if distance<=.0333:
        return 0.,0.,"goal"
    # Check observed beam coverage of each swept disk in the lidar frame.
    # No-return/invalid beams veto translation rather than imply clearance.
    def clear(direction,length,detail=None):
        def reject(reason):
            if detail is not None:
                detail["forward_rejection"] = reason
            return False
        centers=np.linspace(0,length,41)[:,None]*np.array([math.cos(direction),math.sin(direction)])
        if np.min(np.linalg.norm(centers[:,None,:]-p[None,:,:],axis=2))<required+length/80:
            return reject("swept_obstacle")
        # Check coverage of disk at the forward endpoint, in scan coordinates.
        q=(np.r_[centers[-1],0.]-translation)@rotation
        # The scan plane is horizontal; use its planar coordinates only.
        d=np.hypot(q[0],q[1])
        if d<=required:
            return reject("endpoint_inside_envelope")
        da=np.arcsin(min(1.,required/d))
        diff=np.arctan2(np.sin(a-np.arctan2(q[1],q[0])),np.cos(a-np.arctan2(q[1],q[0])))
        mask=np.abs(diff)<=da
        if detail is not None:
            detail.update(forward_sector_beams=int(mask.sum()), forward_invalid_beams=int((mask & ~valid).sum()))
        if mask.sum()<3:
            return reject("insufficient_sector")
        # Experimental shadow-only gap test: at most one isolated missing
        # beam at a time, bracketed by fresh long returns. Never invent a range.
        missing=mask & ~valid
        bracket=np.roll(valid,1)&np.roll(valid,-1)
        far=valid & (r>d+required+.05)
        if np.any(missing & ~(bracket & np.roll(far,1)&np.roll(far,-1))):
            return reject("unbracketed_gap")
        if missing.sum()>max(1,int(.10*mask.sum())):
            return reject("too_many_gaps")
        if not np.all(r[mask & valid]>d+required):
            return reject("range_too_short")
        return True
    # Restrict direction selection to observed candidate corridors.
    forward_clear = clear(0., .25, diagnostics)
    if diagnostics is not None and forward_clear:
        diagnostics["forward_rejection"] = "clear"
    choices=[]
    for offset in np.deg2rad([0,15,-15,30,-30,45,-45,60,-60,90,-90]):
        direction=math.atan2(math.sin(bearing+offset),math.cos(bearing+offset))
        if (forward_clear if direction == 0. else clear(direction,.25)):
            choices.append((abs(offset)+.25*abs(direction),direction))
    if not choices:
        return 0.,0.,"blocked"
    direction=min(choices)[1]
    if abs(direction)>math.radians(10):
        return 0.,float(np.clip(direction,-.15,.15)),"turn_candidate"
    if not forward_clear:
        return 0.,0.,"blocked"
    return .05,0.,"forward_candidate"

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener
    class Planner(Node):
        def __init__(self):
            super().__init__("mentorpi_lidar_shadow")
            self.goal_distance=self.declare_parameter("relative_goal_m",.5).value
            if not math.isfinite(self.goal_distance) or not 0<self.goal_distance<=.5:
                raise ValueError("Initial shadow test limited to 0.5 m")
            self.radius = planning_radius(
                self.declare_parameter("width_m", WIDTH_M).value,
                self.declare_parameter("length_m", LENGTH_M).value,
                self.declare_parameter("planning_radius_m", PLANNING_RADIUS_M).value)
            self.goal=None
            self.tf=Buffer()
            self.listener=TransformListener(self.tf,self)
            self.pub=self.create_publisher(String,"~/decision",10)
            self.sub=self.create_subscription(LaserScan,"/scan_raw",self.scan,qos_profile_sensor_data)
            self.last=0
            self.previous=None
            self.timer=self.create_timer(.1,self.watch)
        def report(self,event,**kw):
            self.pub.publish(String(data=json.dumps(dict(event=event,enabled=False,**kw),allow_nan=False)))
        def watch(self):
            if self.get_clock().now().nanoseconds-self.last>250_000_000:
                self.report("scan_timeout",forward_mps=0.,yaw_rad_s=0.)
        def scan(self,msg):
            try:
                stamp=Time.from_msg(msg.header.stamp)
                now=self.get_clock().now().nanoseconds
                if not 0<=now-stamp.nanoseconds<=250_000_000:
                    raise ValueError("stale scan")
                self.last=stamp.nanoseconds
                t=self.tf.lookup_transform("base_footprint",msg.header.frame_id,stamp).transform
                b=self.tf.lookup_transform("odom","base_footprint",stamp).transform
                def rot(q):
                    return Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
                R=rot(t.rotation)
                T=np.array([t.translation.x,t.translation.y,t.translation.z])
                B=rot(b.rotation)
                xy=np.array([b.translation.x,b.translation.y])
                yaw=np.arctan2(B[1,0],B[0,0])
                if self.goal is None:
                    self.goal=xy+self.goal_distance*np.array([np.cos(yaw),np.sin(yaw)])
                delta=self.goal-xy
                distance=float(np.linalg.norm(delta))
                bearing=float(np.arctan2(np.sin(np.arctan2(delta[1],delta[0])-yaw),np.cos(np.arctan2(delta[1],delta[0])-yaw)))
                angles=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment
                current=np.asarray(msg.ranges,dtype=float)
                valid=np.isfinite(current)&(current>=msg.range_min)&(current<=msg.range_max)&(current>0)
                merged=current.copy()
                # Only bridge a single missing frame when the pose and beam geometry
                # remain nearly identical. Current valid readings always take priority.
                reused=0
                if self.previous is not None:
                    ps,px,pyaw,pa,pr=self.previous
                    dyaw=math.atan2(math.sin(yaw-pyaw),math.cos(yaw-pyaw))
                    if (0<stamp.nanoseconds-ps<=150_000_000 and
                        np.linalg.norm(xy-px)<=.002 and abs(dyaw)<=.002 and
                        pa.shape==angles.shape and np.allclose(pa,angles,atol=1e-6,rtol=0)):
                        prior_valid=np.isfinite(pr)&(pr>=msg.range_min)&(pr<=msg.range_max)&(pr>0)
                        use=(~valid)&prior_valid
                        merged[use]=np.maximum(msg.range_min,pr[use]-.02)
                        reused=int(use.sum())
                self.previous=(stamp.nanoseconds,xy.copy(),yaw,angles.copy(),current.copy())
                detail = {"planning_radius_m": self.radius}
                v,w,event=propose(current,angles,msg.range_min,msg.range_max,R,T,bearing,distance,self.radius,detail)
                self.report(event,forward_mps=v,yaw_rad_s=w,stamp_ns=stamp.nanoseconds,goal_error_m=distance,pose_xy_m=xy.tolist(),invalid_beams=int((~valid).sum()),reused_beams=0,diagnostic_reusable_beams=reused,coverage_model='isolated_gap_shadow_v3',**detail)
            except Exception as e:
                self.previous=None
                self.report("unavailable",forward_mps=0.,yaw_rad_s=0.,reason=str(e))
    rclpy.init()
    n=Planner()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
if __name__=="__main__":
    main()

