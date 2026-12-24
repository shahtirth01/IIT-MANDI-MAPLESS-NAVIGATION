"""Onboard fail-closed command relay for MentorPi onboard research trials.
Requires an independent physical stop and supervised tests. No autonomous planning.
"""
import json
import math
from lab_limits import MAX_FORWARD, MAX_TURN_RATE
import time

TOPIC = '/lab/avsgp_yaw80'
MOTOR_TOPIC = '/ros_robot_controller/set_motor'
ZERO = (0., 0., 0.)
EXECUTION_SENSOR_AGE = .30


def validate_packet(packet, now):
    """Return finite velocity and earliest absolute expiry, or raise ValueError."""
    u = tuple(float(v) for v in packet['cmd'])
    if len(u) != 3 or not all(math.isfinite(v) for v in u):
        raise ValueError('invalid command')
    if not 0 <= u[0] <= MAX_FORWARD or u[1] != 0 or abs(u[2]) > MAX_TURN_RATE:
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
    node = rclpy.create_node('avsgp_guard')
    pub = node.create_publisher(Twist,'/cmd_vel',1)
    session = None
    seq = -1
    deadline = None
    latched = False
    announced = False
    status_pub = node.create_publisher(String,'/lab/guard_status',10)

    # Passive counters only. Never use a requested RPS as wheel feedback.
    stats=dict(relayed=0,motor_nonzero=0,motor_zero=0,other_twists=0,peak_rps=0.)
    graph=None
    def motor(m):
        if not announced or latched: return
        peak=max((abs(v.rps) for v in m.data),default=0.)
        stats['peak_rps']=max(stats['peak_rps'],round(peak,4))
        stats['motor_nonzero' if peak>1e-6 else 'motor_zero']+=1

    def other(m,topic):
        if latched: return
        stats['other_twists']+=1
        stop('alternate input '+topic+' vx/vy/wz='+str((m.linear.x,m.linear.y,m.angular.z)))

    def status(state,reason):
        status_pub.publish(String(data=json.dumps(dict(session=session,state=state,reason=reason))))

    def send(u=ZERO):
        msg = Twist()
        msg.linear.x,msg.linear.y,msg.angular.z = u
        pub.publish(msg)

    def stop(reason):
        nonlocal latched, deadline
        first=not latched
        latched = True
        deadline = None
        send()
        if first:
            status('STOP',reason)
            print('GUARD_STOP',reason,'t=',round(time.time(),6),flush=True)
            print('GUARD_SUMMARY',json.dumps(stats),'last_graph(cmd_pub,cmd_sub,planner_pub,motor_pub)=',graph,flush=True)

    def topology():
        nonlocal graph
        graph=(node.count_publishers('/cmd_vel'),node.count_subscribers('/cmd_vel'),
               node.count_publishers(TOPIC),node.count_publishers(MOTOR_TOPIC))
        return graph[0]==1 and graph[1]>=1 and graph[2]==1 and graph[3]==1

    def receive(msg):
        nonlocal session, seq, deadline, announced
        mono = time.monotonic()
        if latched:
            send(); return
        if deadline is not None and mono >= deadline:
            stop('command lease expired before renewal')
            return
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
            # A terminal zero can only latch the stop. A disappearing
            # publisher after shutdown must not obscure the planner reason.
            if p.get('final_reason') is not None:
                u,_=validate_packet(p,now)
                if any(u):
                    raise ValueError('nonzero terminal command')
                stop('planner_end '+str(p['final_reason'])[:140])
                return
            if not topology():
                raise ValueError('command topic topology '+str(graph))
            u, expires = validate_packet(p,now)
            if not any(u):
                deadline = None
                send(); return
            if deadline is not None and time.monotonic() >= deadline:
                stop('previous lease expired'); return
            # Convert absolute expiry to a local monotonic deadline; never extend it.
            deadline = mono + min(.20, expires-now)
            if time.monotonic() >= deadline:
                stop('packet expired in guard'); return
            send(u)
            stats["relayed"]+=1
            if not announced:
                announced = True
                print('GUARD_ACTIVE | fresh planner commands accepted',flush=True)
        except Exception as exc:
            stop(str(exc))

    def tick():
        if deadline is not None:
            if time.monotonic() >= deadline:
                stop('command timeout')
            elif not topology():
                stop('command topic topology changed')
        else:
            send()

    def service(req,res):
        stop('local stop service')
        res.success = True
        return res

    from ros_robot_controller_msgs.msg import MotorsState
    from rclpy.qos import qos_profile_sensor_data
    node.create_subscription(MotorsState,MOTOR_TOPIC,motor,qos_profile_sensor_data)
    def bind(topic):
        def callback(msg):
            other(msg,topic)
        return callback
    for topic in ('/controller/cmd_vel','/app/cmd_vel'):
        node.create_subscription(Twist,topic,bind(topic),qos_profile_sensor_data)
    node.create_subscription(String,TOPIC,receive,1)
    node.create_subscription(Bool,'/lab/estop',lambda m: stop('estop') if m.data else None,1)
    node.create_service(Trigger,'/lab/stop',service)
    node.create_timer(.02,tick)
    print('GUARD_READY | LabAudit | exactly one direct motor publisher required | restart for each trial',flush=True)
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
