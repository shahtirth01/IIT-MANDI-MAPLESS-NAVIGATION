"""Exercise the ROS adapter with a fake clock and messages, no DDS or hardware."""
from unittest.mock import MagicMock, patch
import bench as b
from types import SimpleNamespace as S
import sys,json
from robot import main

def test(enabled,case='normal'):
    clock=[100.]
    node=MagicMock()
    node.get_clock.return_value.now.side_effect=lambda:S(nanoseconds=round(clock[0]*1.e9))
    node.declare_parameter.side_effect=lambda k,v:S(value={'enable_motors':enabled,'mode':'route','goal_m':.30,'expected_time_s':4.}.get(k,v))
    node.count_subscribers.return_value=node.count_publishers.return_value=1
    reports={}
    subs={}
    def publisher(t,name,n):
        reports[name]=[]
        return S(publish=lambda m:reports[name].append(json.loads(m.data)))
    node.create_publisher.side_effect=publisher
    node.create_subscription.side_effect=lambda typ,name,fn,n:subs.update({name:fn})
    node.create_timer.side_effect=lambda dt,fn:setattr(node,'tick',fn)
    ros=MagicMock()
    ros.create_node.return_value=node
    ros.ok.side_effect=lambda:clock[0]<135.
    frame=b.frames[0].copy()
    frame.pop('header',None)
    from progress import Progress
    orig=Progress.estimate
    def inject(self,hits,heading):
        tick=round((clock[0]-100)*10)
        if (case in ('fit','both','repeat') and tick==56) or (case=='repeat' and tick==57):
            raise ValueError('scan_inconsistent')
        return orig(self,hits,heading)
    def spin(node,timeout_sec):
        clock[0]+=.1
        def header(name):
            return S(frame_id=name,stamp=S(sec=0,nanosec=round(clock[0]*1e9)-1000000))
        scan=S(header=header('lidar_frame'),**frame)
        tick=round((clock[0]-100)*10)
        if case=='interrupt' and tick==56:
            raise KeyboardInterrupt
        if (case=='quality' and tick==53) or (case=='live_quality' and tick==56) or case=='timeout':
            scan.ranges=[0.]*len(scan.ranges)
        if case in ('front','wide','live_wide') and tick==(56 if case=='live_wide' else 53):
            a=scan.angle_min+scan.angle_increment*b.np.arange(len(scan.ranges))
            scan.ranges=b.np.array(scan.ranges)
            scan.ranges[b.np.argsort(abs(b.np.angle(b.np.exp(1j*a))))[:31 if case=='front' else 40]]=0.
        if case=='stale' and tick==56:
            scan.header.stamp.nanosec-=350000000
        if case=='guard_hold' and tick==56:
            sid=reports['/lab/avsgp_yaw80'][-1]['session']
            subs['/lab/guard_status'](S(data=json.dumps(dict(session=sid,state='HOLD',reason='test'))))
        subs['/scan_raw'](scan)
        rate=.5824 if case in ('imu','both') and tick==56 else 0.
        if case=='repeated_yaw':
            # 50Hz IMU, nonzero only at the matched endpoints.
            for ms in (80,60,40,20):
                h=header('imu_link')
                h.stamp.nanosec-=ms*1000000
                subs['/imu'](S(header=h,angular_velocity=S(z=0.)))
        if case in ('repeated_yaw','stationary_conflict') and tick in (55,56,57):
            rate=.4480
        if case.startswith('peak') and tick in (56,57):
            if tick==56:
                trial.last_command[2]=.35
                rate=.6761 if case!='peak_inside' else .32
            if tick==56 or case!='peak_missing':
                for ms in (80,60,40,20):
                    h=header('imu_link')
                    h.stamp.nanosec-=ms*1000000
                    z=.33 if tick==56 else .0
                    if case=='peak_repeat' and tick==57 and ms==80:z=.6761
                    if case=='peak_inside' and tick==56 and ms==20:z=.6761
                    subs['/imu'](S(header=h,angular_velocity=S(z=z)))
        if case=='hard' and tick==56:
            rate=.66
        subs['/imu'](S(header=header('imu_link'),angular_velocity=S(z=rate)))
        subs['/odom_raw'](S(header=header('odom'),child_frame_id='base_footprint',
            pose=S(pose=S(orientation=b.tf.rotation,position=S(x=0.,y=0.))),
            twist=S(twist=S(linear=S(x=0.,y=0.),angular=S(z=0.)))))
        node.tick()
    ros.spin_once.side_effect=spin
    tf=MagicMock()
    tf.Buffer.return_value.lookup_transform.return_value=S(transform=b.tf)
    modules={k:MagicMock() for k in ['rclpy.time','rclpy.qos','rclpy.signals','nav_msgs.msg','sensor_msgs.msg','geometry_msgs.msg','std_srvs.srv']}
    modules.update({'rclpy':ros,'tf2_ros':tf,'std_msgs.msg':S(Bool=S,String=S)})
    with patch.object(Progress,'estimate',inject),patch.dict(sys.modules,modules),patch('time.monotonic',lambda:clock[0]),patch('signal.signal'):
        trial=b.AvoidTrial(automatic=True)
        main(trial)
    if case=='timeout':
        commands=reports['/lab/avsgp_yaw80']
        assert all(not any(c['cmd']) for c in commands)
        assert commands[-1]['final_reason']=='startup_timeout'
        print('timeout passed')
        return
    assert any(m['state']=='tracking' for m in reports['/lab/decision'])
    if enabled:
        commands=reports['/lab/avsgp_yaw80']
        assert any(m['cmd'][0]>.0 for m in commands)
        assert not any(commands[-1]['cmd'])
        expected={'peak_missing':'severe_motion','peak_repeat':'severe_motion','stationary_conflict':'scan_overlap','hard':'severe_motion','repeat':'scan_inconsistent','guard_hold':'guard_hold: test','stale':'stale','live_quality':'scan quality','live_wide':'unobserved_footprint','interrupt':'shutdown'}.get(case,'motion_mismatch')
        assert all(m["final_reason"].startswith(expected) and not any(m["cmd"]) for m in commands[-3:]),commands[-3:]
        if case in ('imu','repeated_yaw'):
            assert not any(m['state']=='hold_fit' for m in reports['/lab/decision'])
            assert len([m for m in commands if 105.49<m['issued']<105.79 and any(m['cmd'])])==3
        if case in ('fit','both','repeat','peak','peak_inside','peak_missing','peak_repeat'):
            pause=[c for c in commands if 105.59<c['issued']<105.89]
            assert pause and all(not any(c['cmd']) for c in pause)
            assert any(c['issued']>=105.89 and any(c['cmd']) for c in commands)==(case not in ('repeat','peak_repeat','peak_missing'))
        if case in ('quality','front','wide'):
            waits=str(node.get_logger.return_value.warn.call_args_list)
            if case=='front':
                assert any(m['state']=='hold_replan:no_feasible_subgoal' for m in reports['/lab/decision'])
            else:
                assert ('unobserved_footprint' if case=='wide' else 'scan quality') in waits,waits
            first=next(c for c in commands if any(c['cmd']))
            assert 105.59<first['issued']<105.8,first
        print('scenario passed',case,commands[-1]['final_reason'])
    else:
        assert set(reports)=={'/lab/decision'}
    print('Adapter test passed, enabled flag',enabled)
test(False)
test(True)

for scenario in ['peak','peak_inside','peak_missing','peak_repeat','repeated_yaw','stationary_conflict','hard','fit','both','imu','repeat','quality','front','wide','live_wide','timeout','live_quality','interrupt','stale','guard_hold']:
    test(True,scenario)
