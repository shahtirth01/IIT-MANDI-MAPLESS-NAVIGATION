"""Passive supervisor for one operator-controlled short translation per recording."""
import math
import time
import json
import numpy as np
from robot import matrix
from planner import rotation


def summarize(poses,commands,end):
    if len(poses)<2 or not commands:
        return {'result':'incomplete','odom_samples':len(poses),'commands':len(commands)}
    t0,p0 = poses[0]
    t1,p1 = poses[-1]
    delta = (p1[:2]-p0[:2])@rotation(p0[2])
    samples = [(t,v) for t,v in commands if t0<=t<=min(t1,end)]
    if not samples:
        return {'result':'no overlapping commands'}
    total = np.zeros(3)
    for (t,v),(t_next,_) in zip(samples,samples[1:]+[(min(t1,end),None)]):
        total += v*min(.2,t_next-t)
    axis = int(np.argmax(abs(total[:2])))
    if abs(total[axis])<.025:
        return {'result':'insufficient commanded translation'}
    yaw = math.atan2(math.sin(p1[2]-p0[2]),math.cos(p1[2]-p0[2]))
    return dict(result='measurement only',approx_command_xy_m=total[:2].round(4).tolist(),
                odom_xy_m=delta.round(4).tolist(),yaw_change_deg=round(math.degrees(yaw),2),
                dominant_axis=['forward','left'][axis],same_sign=bool(delta[axis]*total[axis]>0),
                odom_to_command_ratio=round(float(delta[axis]/total[axis]),3),
                max_odom_gap_s=round(float(np.max(np.diff([t for t,p in poses]))),3))


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(args=[])
    node = rclpy.create_node('motion_audit',enable_rosout=False)
    poses,commands = [],[]

    def odom(msg):
        p = msg.pose.pose
        R = matrix(p.orientation)
        poses.append((time.monotonic(),np.array([p.position.x,p.position.y,
                                                  math.atan2(R[1,0],R[0,0])])))

    def command(msg):
        commands.append((time.monotonic(),np.array([msg.linear.x,msg.linear.y,msg.angular.z])))

    node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
    node.create_subscription(Twist,'/cmd_vel',command,qos_profile_sensor_data)
    start = time.monotonic()
    print('Passive 20 s measurement. No motor commands are sent.',flush=True)
    try:
        while time.monotonic()-start<20:
            rclpy.spin_once(node,timeout_sec=.05)
        print(json.dumps(summarize(poses,commands,time.monotonic())))
    finally:
        node.destroy_node()
        rclpy.shutdown()
