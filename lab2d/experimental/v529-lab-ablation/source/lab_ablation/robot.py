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
    if valid.mean()<.8 or np.any(np.isfinite(r)&(r>0)&(r<scan.range_min)):
        raise ValueError('scan quality')
    a = scan.angle_min+scan.angle_increment*np.arange(len(r))
    R = matrix(transform.rotation)
    t = transform.translation
    if abs(R[2,2])<.998 or math.hypot(t.x,t.y)>.16:
        raise ValueError('laser alignment')
    return (unit(a[valid])*r[valid,None])@R[:2,:2].T+[t.x,t.y]


def interlock(now, mono, stamps, receipts, cmd, *, matched=False,speed_limit=SPEED):
    if (len(stamps)!=3 or len(receipts)!=3
            or not all(0<=now-t<=.25 for t in stamps)
            or not all(0<=mono-t<=.25 for t in receipts)
            or (not matched and max(stamps)-min(stamps)>.15)):
        return 'stale_or_skew'
    if (not np.isfinite(cmd).all() or norm(cmd[:2])>speed_limit+1e-8
            or abs(cmd[2])>.150001):
        return 'limits'
    return 'ok'


# Commissioning timing budget: a scan must still pass the 250 ms
# admission checks. A validated command has a separate hard 300 ms
# source/receipt age limit and a 200 ms command lease. Never renew
# without a new validated scan. The 550 ms reaction allowance in the
# swept stopping tube is unchanged; physical braking remains unverified.
EXECUTION_SENSOR_AGE = .30


def execution_deadlines(now, mono, stamps, receipts):
    return {'command_lease': mono+.20,
            'sensor_receipt': min(receipts)+EXECUTION_SENSOR_AGE,
            'sensor_stamp': mono+min(stamps)+EXECUTION_SENSOR_AGE-now}


def motion_deadline(enabled, started, command, deadlines, mono):
    """A published zero cannot authorize future movement; require a fresh cycle."""
    if not started:
        return None
    if not enabled:
        return mono+.40
    return min(deadlines.values()) if np.any(np.asarray(command)!=0.) else None


def startup_waitable(error):
    return (str(error).startswith('stale ') or str(error) in
            ('stale_or_skew','scan_interval','scan quality','velocity_topic') or
            type(error).__name__ in ('LookupException','ConnectivityException','ExtrapolationException'))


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
    if hasattr(trial,'configure'):
        trial.configure(param)
    if getattr(trial,'coverage_advisory',False):
        if enabled and not param('confirm_clear_lane',False):
            raise ValueError('explicit clear-lane confirmation required for ablation')
        print('LAB ABLATION | angular gaps advisory only | no recovery | 0.10 m/s max | 0.40 m goal | supervised clear exclusion zone only',flush=True)
    if trial is not None:
        trial.planner.motors_enabled = enabled
        trial.motors_enabled = enabled
    inputs = getattr(trial,'inputs',None)
    avoid = inputs is not None
    automatic = avoid and getattr(trial,'automatic',False)
    confirm = 'confirm_detour' if avoid else 'confirm_straight_trial'
    if trial is not None and enabled and not automatic and not param(confirm,False):
        raise ValueError('second confirmation required')
    lane = trial is not None and trial.clear_lane
    if automatic and enabled:
        print('ARMED | moves after stationary calibration and 3 valid scans | Ctrl+C cancels',flush=True)
    elif lane and enabled:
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
    pub = node.create_publisher(String,'/lab/remote_cmd',1) if enabled else None
    import uuid
    session = uuid.uuid4().hex
    seq = 0
    report = node.create_publisher(String,'/lab/decision',5)
    data = {}
    missing_since = time.monotonic()
    awaiting = True
    lock = threading.RLock()
    shutdown = threading.Event()
    latched = None
    goal = None
    deadline = None
    last_scan = None
    bad_scan_since = None
    yaw0 = 0.
    frames = None
    lease_info = {}
    progress = {}
    hold_until = None
    hold_started = None
    hold_count = 0
    generation = 0

    def timing_hold(reason):
        nonlocal deadline, hold_until, hold_started, hold_count, generation
        with lock:
            if latched is not None:
                return
            if hold_started is None:
                hold_count += 1
                generation += 1
                hold_started = time.monotonic()
                hold_until = hold_started + .25
                print('TIMING_HOLD', hold_count, reason, flush=True)
            deadline = None
            send(ZERO)
            if hold_count > 5 or time.monotonic()-hold_started > 1.0:
                halt('timing_recovery_exhausted')

    def guard_status(msg):
        try:
            packet = json.loads(msg.data)
            if packet.get('session') != session:
                return
            if packet['state'] == 'STOP':
                halt('guard_stop: '+packet['reason'])
            elif packet['state'] == 'HOLD':
                timing_hold('guard: '+packet['reason'])
        except (ValueError, KeyError, TypeError):
            halt('invalid_guard_status')

    if enabled:
        node.create_subscription(String,'/lab/guard_status',guard_status,10)

    def watchdog_detail():
        # Snapshot only; never extend a lease or publish a nonzero command.
        mono = time.monotonic()
        now = node.get_clock().now().nanoseconds*1e-9
        latest = data.copy()
        return dict(lease=lease_info.copy(), stage=progress.copy(),
            overdue_ms=None if deadline is None else round(1000*(mono-deadline),2),
            latest_receipt_age_ms={k:round(1000*(mono-r),2) for k,(_,r) in latest.items()},
            latest_stamp_age_ms={k:round(1000*(now-stamp(m)),2) for k,(m,_) in latest.items()})

    def watchdog_halt():
        first = latched is None
        if first:
            print('WATCHDOG_DETAIL',json.dumps(watchdog_detail()),flush=True)
        if enabled and automatic and trial.started is not None:
            timing_hold('command_expiry')
        else:
            halt('watchdog' if enabled else 'dry_run_timeout')

    def send(u, source_stamp=None, expires=None):
        nonlocal seq
        if pub is not None:
            seq += 1
            issued = node.get_clock().now().nanoseconds*1e-9
            pub.publish(String(data=json.dumps(dict(session=session,seq=seq,
                cmd=list(map(float,u)),issued=issued,source_stamp=source_stamp,expires=expires))))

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
            with lock:
                if deadline is not None and time.monotonic()>deadline:
                    watchdog_halt()
                if hold_started is not None and time.monotonic()-hold_started>1.0:
                    halt('timing_recovery_timeout')

    def estop(req,res):
        halt('emergency_stop')
        res.success = True
        return res

    node.create_service(Trigger,'/lab/planner_stop',estop)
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
        nonlocal goal, planner, deadline
        # Startup waits must not leave a watchdog armed for a zero-only command.
        # Never clear a latched emergency or a watchdog after movement starts.
        with lock:
            if trial.started is None and latched is None:
                send(ZERO)
                deadline = None
        if trial.good or trial.origin is not None or getattr(trial,'cal_start',None) is not None:
            trial.reset()
            planner = trial.planner
            goal = None
        node.get_logger().warn('WAIT | '+reason,throttle_duration_sec=1.)

    def cycle():
        nonlocal goal, yaw0, deadline, last_scan, frames, awaiting, bad_scan_since, planner, hold_started, hold_until
        if latched is not None:
            return
        with lock:
            cycle_generation = generation
            recovering = hold_started is not None
        progress.update(stage="waiting_for_scan", cycle_start_mono=time.monotonic())
        log_line = None
        if len(data)!=3:
            if lane:
                missing = [k for k in ('/scan_raw',odom_topic,'/imu') if k not in data]
                if time.monotonic()-missing_since>=1.:
                    detail = ', '.join(k+' publishers='+str(node.count_publishers(k)) for k in missing)
                    node.get_logger().warn('WAIT | no first message yet | '+detail,throttle_duration_sec=1.)
            return
        if lane and awaiting:
            awaiting = False
            print('Received first messages from /scan_raw, '+odom_topic+' and /imu',flush=True)
        pairs = [data[k] for k in ('/scan_raw',odom_topic,'/imu')]
        if avoid:
            if last_scan==stamp(pairs[0][0]):
                return
            progress["stage"] = "sensor_match"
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
            why = interlock(now,mono,stamps,receipts,u,matched=avoid,
                            speed_limit=getattr(trial,'speed_limit',SPEED))
            if why!='ok':
                raise ValueError(why)
            if enabled and (node.count_publishers('/lab/remote_cmd')!=1
                            or node.count_subscribers('/lab/remote_cmd')!=1):
                raise ValueError('velocity_topic')

        check(ZERO)
        # Require sensor acquisition after the zero hold began, not merely a
        # packet that was queued before braking. No queued controls survive.
        if recovering:
            trial.planner.stop('timing_hold')
            trial.last_command = ZERO.copy()
        if last_scan==stamps[0]:
            return
        if last_scan is not None and stamps[0]<last_scan:
            raise ValueError('clock_regression')
        last_scan = stamps[0]
        current = (odom.header.frame_id,odom.child_frame_id,scan.header.frame_id)
        if not all(current) or current[1]!=base or (frames and frames!=current):
            raise ValueError('frames')
        frames = current
        progress["stage"] = "tf_and_cloud"
        trans = tf.lookup_transform(base,current[2],Time.from_msg(scan.header.stamp))
        hits = cloud(scan,trans.transform)
        bad_scan_since = None
        p = odom.pose.pose
        R = matrix(p.orientation)
        yaw = math.atan2(R[1,0],R[0,0])
        pose = np.array([p.position.x,p.position.y,yaw])
        if trial is not None and current[2]!='lidar_frame':
            raise ValueError('laser_frame')
        if goal is None:
            yaw0 = yaw
            goal = pose[:2]+rotation(yaw)@offset
        progress["stage"] = "planning"
        if trial is None:
            u,status = planner.step(pose,goal,hits,yaw0)
        else:
            u,status = trial.step(pose,hits,odom,imu,trans.transform,stamps[0])
            planner = trial.planner
            progress.update(stage="post_plan", plan_elapsed_ms=round(1000*(time.monotonic()-progress["cycle_start_mono"]),2))
            if lane and trial.started is None:
                check(ZERO)
                if status in ('leading_gap','motion_coverage','previous_coverage'):
                    wait_again(status)
                    return
            if status in ('confirming','ready'):
                status = 'hold_startup'
                u = ZERO.copy()
            if avoid:
                pose = np.r_[trial.pos,trial.heading]
                goal = trial.planner.goal.copy()
                log_line = ('motors',enabled,status,planner.escape.mode,'vx_vy',u[:2].round(3).tolist(),
                      'wz',round(float(u[2]),4),'heading',round(float(trial.heading),4),
                      'estimated_xy',trial.pos.round(3).tolist(),
                      'angular_gap_advisories',planner.diagnostics.get('angular_gap_advisories',0),
                      'margin_m',None if planner.diagnostics.get('selected_margin_m') is None else round(planner.diagnostics['selected_margin_m'],3))
            else:
                print('motor_output',enabled,'state',status,'vx',round(float(u[0]),4),
                      'raw_remaining_m',round(float(norm(goal-pose[:2])),3),flush=True)
        check(u)
        if status!='tracking' and status!='calibrating' and not status.startswith('hold_'):
            halt(status)
        with lock:
            if latched is None:
                if cycle_generation != generation:
                    send(ZERO)
                    return
                if trial is not None:
                    check(u)
                    if enabled and deadline is not None and time.monotonic()>=deadline:
                        watchdog_halt()
                        return
                # Separate fresh-input admission and bounded execution expiry.
                mono = time.monotonic()
                now = node.get_clock().now().nanoseconds*1e-9
                deadlines = execution_deadlines(now, mono, stamps, receipts)
                next_deadline = motion_deadline(enabled, trial is None or trial.started is not None, u, deadlines, mono)
                keys = ('/scan_raw',odom_topic,'/imu')
                lease_info.update(limiting_deadline=min(deadlines,key=deadlines.get),
                    remaining_ms={k:round(1000*(v-mono),2) for k,v in deadlines.items()},
                    matched_stamp_age_ms={k:round(1000*(now-v),2) for k,v in zip(keys,stamps)},
                    matched_receipt_age_ms={k:round(1000*(mono-v),2) for k,v in zip(keys,receipts)},
                    compute_ms=round(1000*(mono-progress['cycle_start_mono']),2),
                    last_state=status, last_command=u.tolist())
                if recovering:
                    # Keep consuming odometry and IMU during the hold. No
                    # movement until the dwell and post-hold sensor checks pass.
                    if (mono < hold_until or min(receipts) <= hold_started or
                            min(stamps) <= now-(mono-hold_started) or
                            norm(np.array([odom.twist.twist.linear.x,odom.twist.twist.linear.y])) > .025):
                        send(ZERO)
                        deadline = None
                        trial.planner.stop('timing_hold')
                        trial.last_command = ZERO.copy()
                        return
                    hold_started = hold_until = None
                    print('TIMING_RESUME | fresh validated scan',flush=True)
                send(u, min(stamps), None if next_deadline is None else now+next_deadline-mono)
                deadline = next_deadline
                progress["stage"] = "command_sent"
        if log_line is not None:
            print(*log_line,flush=True)
        report.publish(String(data=json.dumps(dict(enabled=enabled,
            state=latched or status, candidate=u.tolist(),goal=goal.tolist(),
            pose=pose.tolist(),kl=planner.gp.kl,solves=planner.solves,reused=planner.reused,diagnostics=planner.diagnostics,
            stamp_skew_ms=1000*(max(stamps)-min(stamps)),timing=lease_info.copy()))))

    def tick():
        nonlocal deadline, bad_scan_since
        try:
            if automatic and trial.started is None and time.monotonic()-trial.created>=30.:
                halt('startup_timeout')
                return
            if lane and enabled and not automatic and trial.started is None:
                trial.gate.poll(time.monotonic())
            cycle()
        except Exception as e:
            reason = str(e)
            if automatic and enabled and trial.started is not None and (reason.startswith('stale ') or reason=='stale_or_skew'):
                timing_hold(reason)
                return
            if automatic and trial.started is not None and reason in ('scan quality',):
                with lock:
                    if latched is None and (deadline is None or time.monotonic()<deadline):
                        send(ZERO)
                        if bad_scan_since is None:
                            bad_scan_since = time.monotonic()
                        if time.monotonic()-bad_scan_since >= .40:
                            halt('sustained_scan_quality')
                            return
                        deadline = None if enabled else time.monotonic()+.40
                        trial.planner.stop('scan_quality')
                        trial.planner.coverage_history.clear()
                        trial.last_command = ZERO.copy()
                        node.get_logger().warn('HOLD | '+reason,throttle_duration_sec=1.)
                        return
            if automatic and trial.started is None and not startup_waitable(e):
                halt(reason)
            elif lane and trial.started is None:
                if startup_waitable(e):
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
                if trial.started is None and time.monotonic()-trial.created>(30. if automatic else (60. if lane else 10.)):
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
                      'seconds_since_first_proposal=',round(elapsed,2),
                      'solves=',trial.planner.solves,'reused=',trial.planner.reused,
                      'subgoal_switches=',getattr(trial.planner,'subgoal_switches',0),
                      'hold_resets=',getattr(trial.planner,'hold_resets',0),flush=True)
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
