"""Onboard fail-closed command relay for MentorPi laptop commissioning.
Requires an independent physical stop and supervised tests. No autonomous planning.
"""
import json
import math
import time

TOPIC = '/lab/remote_cmd'
ZERO = (0., 0., 0.)
EXECUTION_SENSOR_AGE = .30


def validate_packet(packet, now):
    """Return finite velocity and earliest absolute expiry, or raise ValueError."""
    u = tuple(float(v) for v in packet['cmd'])
    if len(u) != 3 or not all(math.isfinite(v) for v in u):
        raise ValueError('invalid command')
    if math.hypot(*u[:2]) > .20000001 or abs(u[2]) > .150001:
        raise ValueError('command limits')
    if not any(u):
        return ZERO, None
    issued, source, expires = (float(packet[k]) for k in ('issued','source_stamp','expires'))
    if not all(math.isfinite(v) for v in (issued,source,expires,now)):
        raise ValueError('invalid timestamps')
    if not -.03 <= now-issued < .20 or not 0 <= now-source < .25:
        raise ValueError('stale command or clock offset')
    if source > issued+.03:
        raise ValueError('source newer than issue')
    end = min(expires, issued+.20, source+EXECUTION_SENSOR_AGE, now+.20)
    if end <= now:
        raise ValueError('expired command')
    return u, end


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String, Bool
    from std_srvs.srv import Trigger
    from rclpy.signals import SignalHandlerOptions
    import signal
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = rclpy.create_node('mentorpi_remote_guard')
    pub = node.create_publisher(Twist,'/cmd_vel',1)
    session = None
    seq = -1
    deadline = None
    latched = False
    announced = False
    hold_since = None
    zero_seen = False
    hold_count = 0
    hold_wall = None
    status_pub = node.create_publisher(String,'/lab/guard_status',10)

    def status(state,reason):
        status_pub.publish(String(data=json.dumps(dict(session=session,state=state,reason=reason))))

    def send(u=ZERO):
        msg = Twist()
        msg.linear.x,msg.linear.y,msg.angular.z = u
        pub.publish(msg)

    def stop(reason):
        nonlocal latched, deadline
        if not latched:
            print('GUARD_STOP',reason,flush=True)
        latched = True
        deadline = None
        send()
        status('STOP',reason)

    def hold(reason):
        nonlocal deadline, hold_since, hold_count, zero_seen, hold_wall
        if hold_since is None:
            hold_count += 1
            hold_since = time.monotonic()
            hold_wall = node.get_clock().now().nanoseconds*1e-9
            zero_seen = False
            print('GUARD_HOLD',reason,flush=True)
        deadline = None
        send()
        status('HOLD',reason)
        if hold_count > 5:
            stop('timing recovery exhausted')

    def topology():
        return (node.count_publishers('/cmd_vel') == 1
                and node.count_subscribers('/cmd_vel') >= 1
                and node.count_publishers(TOPIC) == 1)

    def receive(msg):
        nonlocal session, seq, deadline, announced, hold_since, zero_seen
        mono = time.monotonic()
        if latched:
            send(); return
        if deadline is not None and mono >= deadline:
            hold('command lease expired before renewal')
            if latched: return
        try:
            p = json.loads(msg.data)
            sid, num = p['session'],p['seq']
            if not isinstance(sid,str) or not sid or type(num) is not int or num < 0:
                raise ValueError('session or sequence')
            now = node.get_clock().now().nanoseconds*1e-9
            if session is None:
                u, expires = validate_packet(p,now)
                if any(u):
                    raise ValueError('first packet must be zero')
                if not topology():
                    send(); return
                session = sid
            if sid != session or num <= seq:
                raise ValueError('changed session or nonmonotonic sequence')
            seq = num
            if not topology():
                raise ValueError('command topic topology')
            try:
                u, expires = validate_packet(p,now)
            except ValueError as exc:
                if str(exc) in ('stale command or clock offset','expired command'):
                    hold(str(exc)); return
                raise
            if not any(u):
                if hold_since is not None:
                    zero_seen = True
                deadline = None
                send(); return
            if hold_since is not None:
                if not zero_seen or mono-hold_since < .20 or float(p['source_stamp'])<=hold_wall:
                    send(); return
                hold_since = None
                print('GUARD_RESUME | fresh command after zero hold',flush=True)
            if deadline is not None and time.monotonic() >= deadline:
                hold('previous lease expired'); return
            # Convert absolute expiry to a local monotonic deadline; never extend it.
            deadline = mono + min(.20, expires-now)
            if time.monotonic() >= deadline:
                hold('packet expired in guard'); return
            send(u)
            if not announced:
                announced = True
                print('GUARD_ACTIVE | fresh planner commands accepted',flush=True)
        except Exception as exc:
            stop(str(exc))

    def tick():
        if deadline is not None:
            if time.monotonic() >= deadline:
                hold('command timeout')
            elif not topology():
                stop('command topic topology changed')
        else:
            send()
            if hold_since is not None and not latched:
                if time.monotonic()-hold_since >= 1.0:
                    stop('timing recovery timeout')
                elif not topology():
                    stop('command topic topology changed')

    def service(req,res):
        stop('local stop service')
        res.success = True
        return res

    node.create_subscription(String,TOPIC,receive,1)
    node.create_subscription(Bool,'/lab/estop',lambda m: stop('estop') if m.data else None,1)
    node.create_service(Trigger,'/lab/stop',service)
    node.create_timer(.02,tick)
    print('GUARD_READY | V5.2.7 local bounded timing recovery | restart for each trial',flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            stop('guard shutdown')
            for _ in range(3):
                send(); time.sleep(.03)
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
