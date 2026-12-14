"""Publisher-free route preview for the MentorPi lab mounting."""
import argparse
import csv
import json
import time
import zipfile
from collections import Counter
from types import SimpleNamespace
import numpy as np
from corridor import CorridorPlanner
from planner import ZERO, LIMIT, norm
from replay_scans import OFFSET, TF, POSE, gaps
from robot import stamp, interlock, matrix, cloud


# Provisional diagnostic deadband. Never applied to actual commands or moving robots.
STILL_LINEAR = 1e-6
STILL_YAW = 2e-4


def stationary_twist(raw):
    if raw is None:
        return None
    v = np.asarray(raw,dtype=float).copy()
    if v.shape!=(3,) or not np.isfinite(v).all():
        raise ValueError('invalid_twist')
    if np.hypot(v[0],v[1])<=STILL_LINEAR and abs(v[2])<=STILL_YAW:
        v[:] = 0.
    return v


def preview(scan, distance, transform=TF, velocity=None, details=None):
    try:
        hits = cloud(scan,transform)
        measured = stationary_twist(velocity)
    except ValueError as exc:
        return ZERO, str(exc)
    mid,width = gaps(hits,OFFSET)
    if details is not None and measured is not None:
        details['would_block_raw'] = bool(len(mid) and abs(velocity[2])>1e-8
                                          and measured[2]==0.)
        if len(mid):
            # Upper bound across the local straight preview, not an obstacle estimate.
            angle = np.abs(np.arctan2(np.sin(mid),np.cos(mid)))
            mask = angle<=np.pi/2+width/2+np.arcsin((norm(OFFSET)+.002)/LIMIT)+np.deg2rad(5)
            if mask.any():
                j = np.argmax(width*mask)
                radius = min(distance,1.1)+LIMIT+norm(OFFSET)
                details['gap'] = [round(float(np.degrees(mid[j])%360+180)%360-180,2),
                                  round(float(np.degrees(width[j])),2),
                                  round(float(200*radius*np.sin(min(width[j],np.pi)/2)),1)]
    if measured is not None and np.any(measured!=0.):
        return ZERO,'motion_detected'
    # Each frame is a new launch. There is no motion feedback in a stationary test.
    return CorridorPlanner().step(POSE,np.array([distance,0.]),hits,measured=measured,diagnostics=details)


def replay(archive,wall,out):
    with zipfile.ZipFile(archive) as z:
        scenes = {name:json.loads(z.read(name)) for name in
                  ['clear_path.json','front_obstacle.json','side_obstacle.json']}
    with open(wall) as f:
        scenes['wall_test.json'] = json.load(f)
    with open(out,'w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow('scene goal_m frame state vx vy yaw'.split())
        for name,rows in scenes.items():
            for distance in ([.3] if name=='wall_test.json' else [7.,10.]):
                counts = Counter()
                for i,row in enumerate(rows,1):
                    scan = SimpleNamespace(**row)
                    scan.ranges = np.array(scan.ranges,float)
                    u,state = preview(scan,distance)
                    writer.writerow([name,distance,i,state,*u])
                    counts[state] += 1
                print(name,distance,counts)


def live(distance):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=[])
    node = rclpy.create_node('stationary_route_check',enable_rosout=False)
    buf = Buffer()
    listener = TransformListener(buf,node)
    latest = {}
    for kind,key in ((LaserScan,'/scan_raw'),(Odometry,'/odom'),(Imu,'/imu')):
        node.create_subscription(kind,key,lambda m,k=key: latest.update({k:(m,time.monotonic())}),
                                 qos_profile_sensor_data)
    last = None
    counts = Counter()
    longest = streak = 0
    elapsed = []
    skew = []
    first = None
    yaw_rates = []
    linear_speeds = []
    recovered = v2_recovered = 0
    worst = None
    blocked = Counter()
    widest = None
    deadline = time.monotonic()+15
    try:
        while time.monotonic()<deadline and sum(counts.values())<60:
            rclpy.spin_once(node,timeout_sec=.04)
            if len(latest)!=3:
                continue
            pairs = [latest[k] for k in ('/scan_raw','/odom','/imu')]
            scan,odom,imu = [p[0] for p in pairs]
            stamps = [stamp(m) for m in (scan,odom,imu)]
            if last==stamps[0]:
                continue
            if last is not None and not 0<stamps[0]-last<=.18:
                streak = 0
            last = stamps[0]
            skew.append(1000*(max(stamps)-min(stamps)))

            def check(u):
                return interlock(node.get_clock().now().nanoseconds*1e-9,time.monotonic(),
                                 stamps,[p[1] for p in pairs],u)

            state = check(ZERO)
            if state=='ok':
                try:
                    if (odom.child_frame_id!='base_footprint' or scan.header.frame_id!='lidar_frame'
                            or odom.header.frame_id!='odom'):
                        raise ValueError('frames')
                    tr = buf.lookup_transform('base_footprint','lidar_frame',
                                              Time.from_msg(scan.header.stamp)).transform
                    if not (np.allclose(matrix(tr.rotation),np.eye(3),atol=.001)
                            and np.allclose([tr.translation.x,tr.translation.y],OFFSET,atol=.001)):
                        raise ValueError('mount')
                    twist = odom.twist.twist
                    velocity = np.array([twist.linear.x,twist.linear.y,twist.angular.z])
                    started = time.monotonic()
                    details = {}
                    u,state = preview(scan,distance,tr,velocity,details)
                    if np.isfinite(velocity).all():
                        yaw_rates.append(abs(float(velocity[2])))
                        linear_speeds.append(float(norm(velocity[:2])))
                    if state=='leading_gap' and 'gap' in details:
                        gap = details['gap']
                        if worst is None or gap[1]>worst[1]:
                            worst = gap
                    elapsed.append((time.monotonic()-started)*1000)
                    if check(u)!='ok':
                        state='late_or_invalid'
                    if state=='leading_gap':
                        gap_info = details['blocking']
                        key = 'rotating' if abs(gap_info['yaw_rad_s'])>1e-8 else str(round(gap_info['bearing_deg']))
                        blocked[key] += 1
                        if widest is None or gap_info['width_deg']>widest['width_deg']:
                            widest = gap_info
                    if state=='tracking' and details.get('would_block_raw'):
                        recovered += 1
                    if state=='tracking' and (np.any(velocity[:2]!=0.) or abs(velocity[2])>1e-4):
                        v2_recovered += 1
                    if state=='tracking' and first is None:
                        first = u.round(4).tolist()
                except Exception as exc:
                    state = str(exc) if isinstance(exc,ValueError) else type(exc).__name__
            counts[state] += 1
            streak = streak+1 if state=='tracking' else 0
            longest = max(streak,longest)
        print(json.dumps(dict(stationary_only=True,goal_m=distance,frames=sum(counts.values()),
                              version=4,blocked_bearings_deg=dict(blocked),widest_blocking_gap=widest,
                              v2_motion_recoveries=v2_recovered,yaw_deadband_recoveries=recovered,
                              max_abs_yaw_rad_s=max(yaw_rates,default=None),
                              max_linear_mps=max(linear_speeds,default=None),
                              worst_front_gap_deg_width_deg_span_bound_cm=worst,
                              topics=list(latest),counts=dict(counts),longest_tracking=longest,
                              first_candidate=first,max_skew_ms=round(max(skew),1) if skew else None,
                              p95_compute_ms=round(float(np.percentile(elapsed,95)),2) if elapsed else None)))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--measure",action="store_true",help="Listen to odometry and operator commands for 20 seconds")
    parser.add_argument('--distance',type=float,default=.3)
    parser.add_argument('--replay',nargs=2,metavar=('ZIP','WALL_JSON'))
    parser.add_argument('--out',default='launches.csv')
    args = parser.parse_args()
    if args.measure:
        from motion_audit import main as measure
        return measure()
    if args.replay:
        replay(*args.replay,args.out)
    elif .1<=args.distance<=10.:
        live(args.distance)
    else:
        parser.error('Choose 0.1 to 10 metres')


if __name__=='__main__':
    main()
