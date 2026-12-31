"""ROS 2 Humble adapter for supervised flat-floor testing. Dry by default."""
import json
import math
import threading
import time
import numpy as np
from scipy.spatial.transform import Rotation
import lab_limits
from lab_limits import MAX_FORWARD, MAX_TURN_RATE, MAX_REVERSE
from planner import rotation, unit, norm, SPEED, ZERO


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


def interlock(now, mono, stamps, receipts, cmd, *, matched=False,speed_limit=SPEED,retreat=False):
    if (len(stamps)!=3 or len(receipts)!=3
            or not all(0<=now-t<=.25 for t in stamps)
            or not all(0<=mono-t<=.25 for t in receipts)
            or (not matched and max(stamps)-min(stamps)>.15)):
        return 'stale_or_skew'
    if (not np.isfinite(cmd).all() or norm(cmd[:2])>min(MAX_FORWARD,speed_limit)
            or cmd[1]!=0 or abs(cmd[2])>MAX_TURN_RATE
            or (cmd[0]<0 and (not retreat or cmd[0]<-MAX_REVERSE or cmd[2]!=0))):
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
    return (str(error).startswith(('stale ','motor_topic:')) or str(error) in
            ('stale_or_skew','scan_interval','scan quality','velocity_topic','motor_topic') or
            type(error).__name__ in ('LookupException','ConnectivityException','ExtrapolationException'))


def main(trial):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    import signal
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT,interrupt)
    signal.signal(signal.SIGTERM,interrupt)
    node = rclpy.create_node('mentorpi_lab')
    param = lambda k,v: node.declare_parameter(k,v).value
    enabled = param('enable_motors',False)
    if hasattr(trial,'configure'):
        trial.configure(param)
        if enabled and trial.mode=='dry_route':raise ValueError('select explicit mode before enabling')
        if not enabled:trial.timeout_s=2.
        print('Stage2B | Trial limit (s)',trial.timeout_s,flush=True)
    if trial is not None:
        trial.planner.motors_enabled = enabled
        trial.motors_enabled = enabled
    inputs = getattr(trial,'inputs',None)
    avoid = inputs is not None
    automatic = avoid and getattr(trial,'automatic',False)
    if enabled and not automatic:
        raise ValueError('manual start mode unavailable in this package')
    lane = trial is not None and trial.clear_lane
    if automatic and enabled:
        print('ARMED | Stage2B | bounded automatic replanning and one fit/IMU pause | automatic after calibration and 3 scans | Ctrl+C stops',flush=True)
    odom_topic = '/odom_raw' if trial is not None else '/odom'
    offset = np.array([param('forward_m',0.),param('left_m',0.)])
    base = param('base_frame','base_link')
    if trial is not None:
        base = 'base_footprint'
        offset = np.array([1. if avoid else .30,0.])
    tf = Buffer()
    listener = TransformListener(tf,node)
    planner = trial.planner
    pub = node.create_publisher(String,'/lab/avsgp_yaw80',1) if enabled else None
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
    yaw0 = 0.
    frames = None
    lease_info = {}
    progress = {}

    def guard_status(msg):
        try:
            packet = json.loads(msg.data)
            if packet.get('session') != session:
                return
            if packet['state'] == 'STOP':
                halt('guard_stop: '+packet['reason'])
            elif packet['state'] == 'HOLD':
                halt('guard_hold: '+packet['reason'])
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
        halt('watchdog' if enabled else 'dry_run_timeout')

    def send(u, source_stamp=None, expires=None):
        nonlocal seq
        if pub is not None:
            seq += 1
            issued = node.get_clock().now().nanoseconds*1e-9
            pub.publish(String(data=json.dumps(dict(session=session,seq=seq,final_reason=latched,
                cmd=list(map(float,u)),issued=issued,source_stamp=source_stamp,expires=expires,
                recovery="retreat" if u[0]<0 else None))))
            if hasattr(trial,'issued_events') and trial.started is not None:
                trial.issued_events.append((issued,np.array(u[:2],dtype=float),expires))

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
                if (enabled and trial is not None and getattr(trial,'yaw_reg',None) is not None
                        and trial.yaw_reg.active and time.monotonic()-trial.yaw_reg.start>=1.):
                    halt('yaw_regulation_timeout')
                if deadline is not None and time.monotonic()>deadline:
                    watchdog_halt()

    def estop(req,res):
        halt('emergency_stop')
        res.success = True
        return res

    node.create_service(Trigger,'/lab/planner_stop',estop)
    node.create_subscription(Bool,'/lab/estop',
                             lambda m: halt('estop') if m.data else None,1)
    def receive(key,msg):
        nonlocal deadline
        data[key] = (msg,time.monotonic())
        if avoid:
            inputs.record(key,data[key])
        # Preempt on IMU reception, without waiting for the next 10 Hz scan.
        if (key=='/imu' and enabled and trial.started is not None
                and trial.mode=='route' and latched is None):
            with lock:
                if latched is not None:
                    return
                now=node.get_clock().now().nanoseconds*1e-9
                t=stamp(msg)
                rate=msg.angular_velocity.z-trial.bias
                if msg.header.frame_id!='imu_link' or not 0<=now-t<=.25:
                    halt('yaw_regulation_invalid_imu')
                    return
                action=trial.yaw_reg.observe(rate,t,time.monotonic())
                if action in ('hard','invalid') or (action=='exhausted' and not lab_limits.RELAXED):
                    halt('severe_motion IMU peak '+str(round(rate,5)) if action=='hard'
                         else 'yaw_regulation_'+action)
                    return
                if action=='brake':
                    if getattr(trial,'retreat',None) is not None and trial.retreat.active:
                        halt('retreat_yaw')
                        return
                    if deadline is not None and time.monotonic()>=deadline:
                        watchdog_halt()
                        return
                    trial.yaw_hold_anchor=(trial.heading,trial.pos.copy())
                    send(ZERO)
                    deadline=None
                    print('YAW_REG_BRAKE | zero command | measured',round(rate,4),
                          'next_cap',trial.yaw_reg.cap,flush=True)

    for kind,key in [(LaserScan,'/scan_raw'),(Odometry,odom_topic),(Imu,'/imu')]:
        node.create_subscription(kind,key,
            lambda msg,k=key: receive(k,msg),qos)

    def wait_again(reason):
        nonlocal deadline
        with lock:
            if trial.started is not None or latched is not None:
                return
            send(ZERO)
            deadline = None
            trial.good = 0
            trial.last_command = ZERO.copy()
            trial.planner.stop('startup_wait')
        node.get_logger().warn('WAIT | '+reason,throttle_duration_sec=1.)

    def cycle():
        nonlocal goal, yaw0, deadline, last_scan, frames, awaiting, planner
        if latched is not None:
            return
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
                            speed_limit=getattr(trial,'speed_limit',SPEED),
                            retreat=bool(getattr(trial,'enable_retreat',False) and
                                         trial.retreat.phase=='reverse'))
            if why!='ok':
                raise ValueError(why)
            if enabled and (node.count_publishers('/lab/avsgp_yaw80')!=1
                            or node.count_subscribers('/lab/avsgp_yaw80')!=1):
                raise ValueError('velocity_topic')
            if enabled and node.count_publishers('/ros_robot_controller/set_motor')!=1:
                raise ValueError('motor_topic: expected 1 direct motor publisher, found '+str(node.count_publishers('/ros_robot_controller/set_motor')))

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
        progress["stage"] = "tf_and_cloud"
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
        progress["stage"] = "planning"
        if trial is None:
            u,status = planner.step(pose,goal,hits,yaw0)
        else:
            u,status = trial.step(pose,hits,odom,imu,trans.transform,stamps[0])
            planner = trial.planner
            if planner.diagnostics.get('shooting') and (status != "tracking" or any(a["accepted"]==0 for a in planner.diagnostics["shooting"])):
                print('NMPC_AUDIT',planner.diagnostics['shooting'],flush=True)
            search=planner.diagnostics.get('sector_search')
            if status!='tracking' and planner.diagnostics.get('filter_counts'):
                print('FILTER_AUDIT',planner.diagnostics['filter_counts'],flush=True)
            if search:
                print('SECTOR_SEARCH total/visible/clear/lateral/heading/valid',search,flush=True)
            progress.update(stage="post_plan", plan_elapsed_ms=round(1000*(time.monotonic()-progress["cycle_start_mono"]),2))
            if lane and trial.started is None:
                check(ZERO)
                if status in ('leading_gap_stop','unobserved_footprint','turn_gap','previous_coverage'):
                    wait_again(status)
                    return
            if status in ('confirming','ready'):
                status = 'hold_startup'
                u = ZERO.copy()
            if avoid:
                pose = np.r_[trial.pos,trial.heading]
                goal = np.asarray(trial.legs[trial.leg_index].end) if getattr(trial,"legs",()) else trial.planner.goal.copy()
                log_line = ('motors',enabled,status,planner.escape.mode,'vx_vy',u[:2].round(3).tolist(),
                      'wz',round(float(u[2]),4),'heading',round(float(trial.heading),4),
                      'scan_xy',trial.pos.round(3).tolist(),
                      'front_m',planner.diagnostics.get('front_m'),'subgoal',planner.diagnostics.get('subgoal'),'KL',planner.gp.kl,'control',planner.diagnostics.get('control'),
                      'max_gap_deg',planner.diagnostics.get('largest_gap_deg'),'gap_bearing_deg',planner.diagnostics.get('gap_bearing_deg'),'compute_ms',progress.get('plan_elapsed_ms'),
                      'replan',planner.diagnostics.get('replan_reason'),'side',getattr(planner,'preferred_side',0),'dwell',planner.diagnostics.get('target_dwell',False),'local_KL',planner.diagnostics.get('local_kl'),
                      'margin_m',None if planner.diagnostics.get('selected_margin_m') is None else round(planner.diagnostics['selected_margin_m'],3))
                if getattr(trial,"legs",()):
                    log_line += ("waypoint",trial.leg_index+1,"tile_xy",np.round([-trial.pos[1]/trial.tile_size,trial.pos[0]/trial.tile_size],3).tolist())
            else:
                print('motor_output',enabled,'state',status,'vx',round(float(u[0]),4),
                      'raw_remaining_m',round(float(norm(goal-pose[:2])),3),flush=True)
        check(u)
        if status!='tracking' and status!='calibrating' and not status.startswith('hold_'):
            halt(status)
        with lock:
            if latched is None:
                if trial is not None:
                    if automatic and trial.started is not None and not trial.issued_events and time.monotonic()-trial.created>=30.:
                        halt('startup_timeout')
                        return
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
                send(u, min(stamps), None if next_deadline is None else now+next_deadline-mono)
                deadline = next_deadline
                progress["stage"] = "command_sent"
        if log_line is not None and status!="hold_key":
            print(*log_line,flush=True)
        report.publish(String(data=json.dumps(dict(enabled=enabled,
            state=latched or status, candidate=u.tolist(),goal=goal.tolist(),
            pose=pose.tolist(),kl=planner.gp.kl,solves=planner.solves,reused=planner.reused,diagnostics=planner.diagnostics,
            stamp_skew_ms=1000*(max(stamps)-min(stamps)),timing=lease_info.copy()))))

    def tick():
        try:
            if automatic and trial.started is None and time.monotonic()-trial.created>=30.:
                halt('startup_timeout')
                return
            cycle()
        except Exception as e:
            reason = str(e)
            if lane and trial.started is None and startup_waitable(e):
                wait_again(reason)
            else:
                halt(reason)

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
                    break
    except KeyboardInterrupt:
        pass
    finally:
        shutdown.set()
        worker.join()
        if rclpy.ok():
            # halt sends the first zero. Repeat with the same stop reason.
            halt('shutdown')
            for _ in range(2):
                time.sleep(.03)
                send(ZERO)
            time.sleep(.03)
            if trial is not None:
                elapsed = 0. if trial.started is None else time.monotonic()-trial.started
                print('STOP reason=',latched,'tracking_started=',trial.started is not None,
                      'seconds_since_first_proposal=',round(elapsed,2),
                      'solves=',trial.planner.solves,'reused=',trial.planner.reused,
                      'gp_updates=',trial.planner.gp.updates,'subgoal_switches=',getattr(trial.planner,'subgoal_switches',0),
                      'hold_resets=',getattr(trial.planner,'hold_resets',0),flush=True)
            node.destroy_node()
            rclpy.shutdown()


