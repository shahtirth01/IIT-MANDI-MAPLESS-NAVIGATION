"""Run guard.main against a fake ROS graph with deterministic clock."""
from types import SimpleNamespace as S
from unittest.mock import MagicMock,patch
import sys,json
sys.path.insert(0,"MentorPiAlign.pyz")
import route_guard as guard
class Twist:
    def __init__(self):
        self.linear=S()
        self.angular=S()
def exercise(node):
    def send(seq,x):
        packet=dict(cmd=[0,0,x],session='s',seq=seq,issued=clock[0],source_stamp=clock[0],expires=clock[0]+.2)
        subs[guard.TOPIC](S(data=json.dumps(packet)))
    send(0,0.)
    for i,x in enumerate([.05,.10,.35],1):
        clock[0]+=.1
        send(i,x)
    assert out==[0,.05,.10,.35]
    clock[0]+=.21
    node.tick()
    assert out[-1]==0
    send(4,.1)
    assert out[-1]==0
    send(5,0)
    clock[0]+=.25
    send(6,.1)
    assert out[-1]==0
    subs['/lab/estop'](S(data=True))
    send(7,.1)
    assert out[-2:]==[0,0]
clock=[10.]
out=[]
subs={}
node=MagicMock()
node.get_clock.return_value.now.side_effect=lambda:S(nanoseconds=round(clock[0]*1e9))
node.count_publishers.return_value=node.count_subscribers.return_value=1
node.create_publisher.side_effect=lambda typ,name,n:S(publish=lambda m:out.append(m.angular.z) if name=='/cmd_vel' else None)
node.create_subscription.side_effect=lambda typ,name,fn,n:subs.update({name:fn})
node.create_timer.side_effect=lambda dt,fn:setattr(node,'tick',fn)
ros=MagicMock()
ros.create_node.return_value=node
ros.spin.side_effect=exercise
ros.ok.return_value=False
modules={'rclpy.qos':MagicMock(),'ros_robot_controller_msgs.msg':MagicMock(),'rclpy':ros,'rclpy.signals':MagicMock(),'geometry_msgs.msg':S(Twist=Twist),'std_msgs.msg':S(String=S,Bool=S),'std_srvs.srv':S(Trigger=S)}
with patch.dict(sys.modules,modules),patch('signal.signal'),patch('time.monotonic',lambda:clock[0]):
    guard.main()
print('relay callbacks passed',out)
for u in [[-.01,0,0],[0,.01,0],[0,0,.36],[0,0,-.36]]:
    try: guard.validate_packet(dict(cmd=u,issued=10,source_stamp=10,expires=10.2),10.)
    except ValueError: pass
    else: raise AssertionError(u)
import io,contextlib,zipfile
def ending(n):
    def msg(i,cmd,reason=None):
        subs[guard.TOPIC](S(data=json.dumps(dict(session='s',seq=i,cmd=[0,0,cmd],
            issued=clock[0],source_stamp=clock[0],expires=clock[0]+.2,final_reason=reason))))
    node.count_publishers.side_effect=None
    msg(1,0);msg(2,.1)
    subs['/ros_robot_controller/set_motor'](S(data=[S(rps=-.345)]))
    if case=='alternate':
        t=Twist()
        t.linear.x=t.linear.y=t.angular.z=0.
        subs['/controller/cmd_vel'](t)
        msg(3,.1)
        assert out==[0,.1,0,0]
        return
    if case!='invalid':
        node.count_publishers.side_effect=lambda t: int(t!=guard.TOPIC)
    msg(3,0 if case=='end' else .2,None if case=='disconnect' else 'motion_mismatch')
    node.count_publishers.side_effect=None
    msg(4,.25)
    assert out==[0,.1,0,0],out
ros.spin.side_effect=ending
for case,expected in [('alternate','alternate input /controller/cmd_vel'),('end','planner_end motion_mismatch'),('disconnect','command topic topology'),('invalid','nonzero terminal command')]:
    out.clear()
    with contextlib.redirect_stdout(io.StringIO()) as buf,patch.dict(sys.modules,modules),patch('signal.signal'),patch('time.monotonic',lambda:clock[0]):
        guard.main()
    assert expected in buf.getvalue() and '"motor_nonzero": 1' in buf.getvalue() and (case!="alternate" or '"other_twists": 1' in buf.getvalue())
    print(case,'passed')
