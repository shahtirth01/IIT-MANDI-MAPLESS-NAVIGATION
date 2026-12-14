"""ROS 2 Humble adapter for supervised flat-floor testing. Dry by default."""
import json
import math
import threading
import time
import numpy as np
from scipy.spatial.transform import Rotation
from planner import Planner, rotation, unit, norm, SPEED, ZERO


def stamp(msg):
    t = msg.header.stamp
    return t.sec + 1e-9*t.nanosec


def matrix(q):
    v = np.array([q.x,q.y,q.z,q.w])
    if not np.isfinite(v).all() or abs(norm(v)-1)>.01:
        raise ValueError('quaternion')
    return Rotation.from_quat(v).as_matrix()


def cloud(scan, transform):
    r = np.asarray(scan.ranges)
    if not (120<=len(r)<=4000 and 0<abs(scan.angle_increment)<.055
            and 0<=scan.range_min<scan.range_max and scan.range_min<.21):
        raise ValueError('scan metadata')
    valid = np.isfinite(r) & (r>=scan.range_min) & (r<=scan.range_max) & (r>0)
    if valid.mean()<.9 or np.any(np.isfinite(r)&(r>0)&(r<scan.range_min)):
        raise ValueError('scan quality')
    a = scan.angle_min+scan.angle_increment*np.arange(len(r))
    R = matrix(transform.rotation)
    t = transform.translation
    if abs(R[2,2])<.998 or math.hypot(t.x,t.y)>.16:
        raise ValueError('laser alignment')
    return (unit(a[valid])*r[valid,None])@R[:2,:2].T+[t.x,t.y]


def interlock(now, mono, stamps, receipts, cmd, *, matched=False):
    if (len(stamps)!=3 or len(receipts)!=3
            or not all(0<=now-t<=.25 for t in stamps)
            or not all(0<=mono-t<=.25 for t in receipts)
            or (not matched and max(stamps)-min(stamps)>.15)):
        return 'stale_or_skew'
    if (not np.isfinite(cmd).all() or norm(cmd[:2])>SPEED+1e-8
            or abs(cmd[2])>.150001):
        return 'limits'
    return 'ok'


def main(trial=None):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    import signal
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    node = rclpy.create_node('mentorpi_lab')
    param = lambda k,v: node.declare_parameter(k,v).value
    enabled = param('enable_motors',False)
    inputs = getattr(trial,'inputs',None)
    avoid = inputs is not None
    confirm = 'confirm_detour' if avoid else 'confirm_straight_trial'
    if trial is not None and enabled and not param(confirm,False):
        raise ValueError('second confirmation required')
    lane = trial is not None and trial.clear_lane
    if lane and enabled:
        from start_gate import StartGate
        trial.gate = StartGate()
        print('WAIT | checking scans, no automatic start',flush=True)
    odom_topic = '/odom_raw' if trial is not None else '/odom'
    offset = np.array([param('forward_m',0.),param('left_m',0.)])
    base = param('base_frame','base_link')
    if trial is not None:
        base = 'base_footprint'
        offset = np.array([1. if avoid else .30,0.])
    tf = Buffer()
    listener = TransformListener(tf,node)
    planner = Planner() if trial is None else trial.planner
    pub = node.create_publisher(Twist,'/cmd_vel',1) if enabled else None
    report = node.create_publisher(String,'/lab/decision',5)
    data = {}
    lock = threading.RLock()
    shutdown = threading.Event()
    latched = None
    goal = None
    deadline = None
    last_scan = None
    yaw0 = 0.
    frames = None

    def send(u):
        if pub is not None:
            m = Twist()
            m.linear.x,m.linear.y,m.angular.z = map(float,u)
            pub.publish(m)

    def halt(reason):
        nonlocal latched
        with lock:
            if latched is None:
                latched = reason
                node.get_logger().warn(reason)
            send(ZERO)

    def watchdog():
        while not shutdown.wait(.02):
            if trial is not None and trial.started is not None and time.monotonic()-trial.started>=trial.timeout_s:
                halt('time_limit')
            if deadline is not None and time.monotonic()>deadline:
                halt('watchdog')

    def estop(req,res):
        halt('emergency_stop')
        res.success = True
        return res

    node.create_service(Trigger,'/lab/stop',estop)
    node.create_subscription(Bool,'/lab/estop',
                             lambda m: halt('estop') if m.data else None,1)
    def receive(key,msg):
        data[key] = (msg,time.monotonic())
        if avoid:
            inputs.record(key,data[key])

    for kind,key in [(LaserScan,'/scan_raw'),(Odometry,odom_topic),(Imu,'/imu')]:
        node.create_subscription(kind,key,
            lambda msg,k=key: receive(k,msg),qos)

    def wait_again(reason):
        if trial.gate is not None and trial.gate.ready_at is not None:
            print("WAIT | readiness revoked",reason,flush=True)
        nonlocal goal, planner
        if trial.good or trial.origin is not None:
            trial.reset()
            planner = trial.planner
            goal = None
        node.get_logger().warn('WAIT | '+reason,throttle_duration_sec=1.)

    def cycle():
        nonlocal goal, yaw0, deadline, last_scan, frames
        if latched is not None:
            return
        if len(data)!=3:
            if lane:
                missing = [k for k in ('/scan_raw',odom_topic,'/imu') if k not in data]
                node.get_logger().warn('WAIT | missing '+','.join(missing),throttle_duration_sec=2.)
            return
        pairs = [data[k] for k in ('/scan_raw',odom_topic,'/imu')]
        if avoid:
            if last_scan==stamp(pairs[0][0]):
                return
            pairs = inputs.match(pairs[0],node.get_clock().now().nanoseconds*1e-9,time.monotonic())
        scan,odom,imu = msgs = [v[0] for v in pairs]
        stamps = list(map(stamp,msgs))
        receipts = [v[1] for v in pairs]

        def check(u):
            now = node.get_clock().now().nanoseconds*1e-9
            mono = time.monotonic()
            if avoid:
                for name,t,r in zip(('/scan_raw',odom_topic,'/imu'),stamps,receipts):
                    if not (0<=now-t<=.25 and 0<=mono-r<=.25):
                        raise ValueError('stale '+name+' age_ms='+str(round((now-t)*1000)))
            why = interlock(now,mono,stamps,receipts,u,matched=avoid)
            if why!='ok':
                raise ValueError(why)
            if enabled and (node.count_publishers('/cmd_vel')!=1
                            or node.count_subscribers('/cmd_vel')<1):
                raise ValueError('velocity_topic')

        check(ZERO)
        if last_scan==stamps[0]:
            return
        if last_scan is not None and stamps[0]<last_scan:
            raise ValueError('clock_regression')
        last_scan = stamps[0]
        current = (odom.header.frame_id,odom.child_frame_id,scan.header.frame_id)
        if not all(current) or current[1]!=base or (frames and frames!=current):
            raise ValueError('frames')
        frames = current
        trans = tf.lookup_transform(base,current[2],Time.from_msg(scan.header.stamp))
        hits = cloud(scan,trans.transform)
        p = odom.pose.pose
        R = matrix(p.orientation)
        yaw = math.atan2(R[1,0],R[0,0])
        pose = np.array([p.position.x,p.position.y,yaw])
        if trial is not None and current[2]!='lidar_frame':
            raise ValueError('laser_frame')
        if goal is None:
            yaw0 = yaw
            goal = pose[:2]+rotation(yaw)@offset
        if trial is None:
            u,status = planner.step(pose,goal,hits,yaw0)
        else:
            u,status = trial.step(pose,hits,odom,imu,trans.transform,stamps[0])
            if lane and trial.started is None:
                check(ZERO)
                if status in ('leading_gap','motion_coverage','previous_coverage'):
                    wait_again(status)
                    return
            if status in ('confirming','ready'):
                return
            if avoid:
                pose = np.r_[trial.pos,0.]
                goal = np.array([1.,0.])
                print('motors',enabled,status,planner.escape.mode,'vx_vy',u[:2].round(3).tolist(),
                      'estimated_xy',trial.pos.round(3).tolist(),flush=True)
            else:
                print('motor_output',enabled,'state',status,'vx',round(float(u[0]),4),
                      'raw_remaining_m',round(float(norm(goal-pose[:2])),3),flush=True)
        check(u)
        if status!='tracking':
            halt(status)
        with lock:
            if latched is None:
                if trial is not None:
                    check(u)
                    if deadline is not None and time.monotonic()>=deadline:
                        halt('watchdog')
                        return
                deadline = min(time.monotonic()+.20,min(receipts)+.25,
                               time.monotonic()+min(stamps)+.25-
                               node.get_clock().now().nanoseconds*1e-9)
                send(u)
        report.publish(String(data=json.dumps(dict(enabled=enabled,
            state=latched or status, candidate=u.tolist(),goal=goal.tolist(),
            pose=pose.tolist(),kl=planner.gp.kl,solves=planner.solves))))

    def tick():
        try:
            if lane and enabled and trial.started is None:
                trial.gate.poll(time.monotonic())
            cycle()
        except Exception as e:
            if lane and trial.started is None:
                if str(e).startswith('stale ') or str(e) in ('stale_or_skew','scan_interval','scan quality','velocity_topic') or type(e).__name__ in ('LookupException','ConnectivityException','ExtrapolationException'):
                    wait_again(str(e))
                else:
                    halt(str(e))
            elif trial is not None and trial.started is None and not (enabled and
                    (trial.good or str(e) in ('corridor_obstacle','unexpected_motion','unexpected_pose','not_straight'))):
                trial.reset()
                node.get_logger().warn(str(e),throttle_duration_sec=2.)
            elif goal is not None:
                halt(str(e))
            else:
                node.get_logger().warn(str(e),throttle_duration_sec=2.)

    node.create_timer(.02 if trial is not None else .1,tick)
    worker = threading.Thread(target=watchdog,daemon=True)
    worker.start()
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            if trial is not None:
                if trial.started is None and time.monotonic()-trial.created>(60. if lane else 10.):
                    halt('startup_timeout')
                if latched is not None:
                    for _ in range(3):
                        send(ZERO)
                        time.sleep(.03)
                    break
    except KeyboardInterrupt:
        pass
    finally:
        shutdown.set()
        worker.join()
        if rclpy.ok():
            halt('shutdown')
            if trial is not None:
                elapsed = 0. if trial.started is None else time.monotonic()-trial.started
                print('STOP reason=',latched,'tracking_started=',trial.started is not None,
                      'seconds_since_first_proposal=',round(elapsed,2),flush=True)
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
