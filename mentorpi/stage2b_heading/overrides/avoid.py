"""ROS sensor synchronization, motion verification and trial envelope."""
import time
from lab_limits import MAX_FORWARD, MAX_HEADING, HARD_HEADING
from progress import Progress
from nmpc import SAFE
from scipy.spatial import cKDTree
from visibility import Visibility
from collections import deque
import numpy as np
from planner import rotation, ZERO, norm, segment_clearance
from robot import matrix, stamp


YAW_STOP = .65

def check_peak(history, start, end, previous, current, bias, command, allow_pause):
    """Inspect the matched sample and every intermediate sample on one clock."""
    points=[(start,previous)]
    for m,_ in history:
        t=stamp(m)
        if start<t<end:
            g=m.angular_velocity.z-bias
            if m.header.frame_id!='imu_link' or not np.isfinite(g):
                raise ValueError('invalid IMU history')
            points.append((t,g))
    points.append((end,current))
    points.sort()
    peaks=[i for i,(t,g) in enumerate(points) if t>start and abs(g)>YAW_STOP]
    if not peaks:
        return False
    i=peaks[0]
    t,g=points[i]
    window=[(round(1000*(u-end),1),round(v,4)) for u,v in points]
    print('IMU_WINDOW ms_from_match,bias_corrected_rad_s',window,
          'bias',round(bias,5),'requested',round(command,4),flush=True)
    # Never continue driving through a peak. A single small excess may
    # enter a zero-command pause, subject to explicit post-peak verification.
    if (not allow_pause or len(peaks)!=1 or not .65<abs(g)<=.70
            or abs(command)<.25 or command*g<=0 or i<2
            or not all(0<points[j][0]-points[j-1][0]<=.030 for j in (i-1,i))
            or not all(0<v*np.sign(command)<=.50 for _,v in points[i-2:i])
            or any(abs(v)>.50 for _,v in points[i+1:])):
        raise ValueError('severe_motion IMU peak '+str(round(g,5)))
    return True


def integrate_yaw(history,bias,start,g0,end,g1,*,peak_pause=False):
    """Integrate unique interior samples, keeping the two matched endpoints."""
    inside={}
    for sample,_ in history:
        ts=stamp(sample)
        if start<ts<end:
            g=sample.angular_velocity.z-bias
            if sample.header.frame_id!='imu_link' or not np.isfinite(g) or abs(g)>(.70 if peak_pause else YAW_STOP):
                raise ValueError('severe_motion IMU history')
            inside[ts]=g
    total=0.
    for ts,g in sorted(inside.items()):
        total+=.5*(ts-start)*(g+g0)
        start,g0=ts,g
    return total+.5*(end-start)*(g1+g0),len(inside)


def issued_travel(events,start,end):
    """Integrate published planar requests over the scan interval."""
    total=np.zeros(2)
    for i,(t,v,expires) in enumerate(events):
        if i and t<events[i-1][0]:
            raise ValueError('command_clock_regression')
        if t>=end: break
        until=min(end,events[i+1][0]) if i+1<len(events) else end
        if expires is not None:
            until=min(until,expires,t+.20)
        elif np.any(v):
            raise ValueError('missing_command_expiry')
        total+=max(0.,until-max(start,t))*v
    return total


def classify_motion(dv, displacement, age, retry_available):
    """Distinguish low-positive measured motion from zero/opposed motion.
    The original 45 mm/25% stop trigger is unchanged. A marginal case may
    enter a *zero-command* hold exactly once, not continue driving.
    """
    requested=float(norm(dv))
    if requested<=.045:
        return 'ok',requested,0.
    along=float(displacement@dv/requested)
    if along>=.25*requested:
        return 'ok',requested,along
    # 8 mm is greater than ordinary 2 mm synthetic scan noise. Require
    # positive directional evidence and at least 10% of the request.
    if retry_available and age>=.25 and along>=max(.008,.10*requested):
        return 'verify',requested,along
    return 'stall',requested,along


class Inputs:
    """Match to the newest scan without extrapolating or fusing sources."""
    def __init__(self):
        self.history = {'/odom_raw':deque(maxlen=32), '/imu':deque(maxlen=128)}

    def record(self,key,pair):
        if key in self.history:
            self.history[key].append(pair)

    def match(self,scan,now,mono):
        target = stamp(scan[0])
        result = [scan]
        for key,rows in self.history.items():
            fresh = [p for p in rows if 0<=now-stamp(p[0])<=.25 and 0<=mono-p[1]<=.25]
            if not fresh:
                raise ValueError('stale '+key)
            nearest = min(fresh,key=lambda p:abs(stamp(p[0])-target))
            if abs(stamp(nearest[0])-target)>.15:
                raise ValueError('stale_or_skew')
            result.append(nearest)
        return result


from route import Route

class AvoidTrial:
    clear_lane = True
    timeout_s = 25.
    def __init__(self,*,automatic=False):
        self.automatic = automatic
        self.mode='route'
        self.cruise = MAX_FORWARD
        self.speed_limit = MAX_FORWARD
        self.started = None
        self.created = time.monotonic()
        self.inputs = Inputs()
        self.reset()

    def configure(self, param):
        self.mode=param('mode','dry_route')
        if self.mode not in ('route','dry_route','arc'):
            raise ValueError('use route, dry_route or arc')
        self.goal_m=param('goal_m',1.20)
        self.threshold=param('kl_threshold',0.)
        expected=param('expected_time_s',5. if self.mode=='arc' else 40.)
        if not (.1<=self.goal_m<=2. and 0<=self.threshold<np.inf and 0<expected<=300):
            raise ValueError('invalid lab goal, KL or expected time')
        self.timeout_s=2*expected
        self.max_travel=max(2.60,1.50*self.goal_m)
        self.max_lateral=.65
        self.reset()
        print('Research',self.mode,'vx <= 0.20 m/s | vy = 0 | heading +/-80 deg planned, +/-85 deg hard | yaw rate <= 0.35 rad/s',flush=True)

    def reset(self):
        self.good = 0
        self.last = self.origin = self.odom_time = None
        self.pos = np.zeros(2)
        self.path = 0.
        self.calibration = []
        self.cal_start = None
        self.bias = 0.
        self.imu_limit = .25
        self.heading = 0.
        self.gyro_time = None
        self.prev_gyro = 0.
        self.endpoint_heading = 0.
        self.violations = 0
        self.motion_pause = None
        self.mismatch_pause = None
        self.mismatch_used = False
        self.mismatch_stable = 0
        self.stable = 0
        self.fit_pause = None
        self.fit_retry_used = False
        self.convergence_hold = False
        self.peak_wait = False
        self.settled_frames = 0
        self.hold_since = None
        self.replan_pause=None
        self.replan_count=0
        self.replan_anchor=None
        self.replan_anchor_count=0
        self.last_measurement = None
        self.issued_events = deque(maxlen=128)
        self.last_command = ZERO.copy()
        self.reverse_until = 0.
        self.planner=Route('route' if self.mode=='dry_route' else self.mode)
        if self.mode=='arc':
            from arc import Arc
            self.planner.arc=Arc()
        self.planner.goal=np.array([getattr(self,'goal_m',1.20),0.])
        self.kl_samples=[]
        self.planner.gp.threshold=getattr(self,'threshold',0.) or np.inf
        self.planner.motors_enabled=getattr(self,'motors_enabled',True)

    def step(self,pose,hits,odom,imu,transform,scan_time):
        now = time.monotonic()
        if self.started is not None and now-self.started>=self.timeout_s:
            raise ValueError('time_limit')
        if self.last is not None and scan_time<=self.last:
            raise ValueError('scan_clock_regression')
        scan_dt=0. if self.last is None else scan_time-self.last
        jitter = scan_dt>.25
        if jitter and self.started is not None:
            raise ValueError(f'scan_gap_ms={scan_dt*1000:.1f}')
        # A short missing scan revokes readiness, not stationary calibration.
        # A prolonged outage requires a new calibration within the original deadline.
        if jitter and self.started is None:
            self.reset()
            jitter = False
        self.last = scan_time
        if (odom.header.frame_id!='odom' or imu.header.frame_id!='imu_link'
                or not np.allclose(matrix(transform.rotation),np.eye(3),atol=.001)
                or not np.allclose([transform.translation.x,transform.translation.y],[-.012,0],atol=.001)):
            raise ValueError('mount_or_frames')
        twist = odom.twist.twist
        v = np.array([twist.linear.x,twist.linear.y])
        gyro = imu.angular_velocity.z
        wz = twist.angular.z
        if not np.isfinite(np.r_[pose,v,wz,gyro]).all():
            raise ValueError('invalid_motion_numeric')
        route_live = self.started is not None and self.mode=='route' and self.planner.motors_enabled
        peak_pause=False
        if route_live:
            peak_pause=check_peak(self.inputs.history['/imu'],self.gyro_time,stamp(imu),
                self.prev_gyro,gyro-self.bias,self.bias,self.last_command[2],
                not self.fit_retry_used and self.fit_pause is None)
            if self.peak_wait:
                # The first following IMU must arrive promptly and show a return
                # below the normal range. No repeated peaks or blind restart.
                follow=sorted((stamp(m),m.angular_velocity.z-self.bias)
                    for m,_ in self.inputs.history['/imu'] if self.gyro_time<stamp(m)<=stamp(imu))
                if not follow or follow[0][0]-self.gyro_time>.030 or any(abs(g)>.50 for _,g in follow):
                    raise ValueError('severe_motion unconfirmed IMU recovery')
                self.peak_wait=False
        if norm(v)>.40 or abs(wz)>.500001 or (abs(gyro-self.bias)>YAW_STOP and not peak_pause):
            raise ValueError(f'severe_motion speed={norm(v):.4f} odom_yaw={wz:.4f} imu_yaw={gyro:.4f}')
        if self.started is None and (self.cal_start is None or now-self.cal_start<5.):
            if norm(v)>.025 or abs(wz)>.08 or abs(gyro)>.25:
                raise ValueError('not_stationary_during_calibration')
            if self.cal_start is None:
                self.cal_start = now
            if stamp(imu)!=self.last_measurement:
                self.calibration.append(gyro)
                gp=self.planner.gp
                if not getattr(self,'threshold',0.):
                    ranges=norm(hits,axis=1)
                    gp.observe(hits/np.maximum(ranges[:,None],1.e-9),ranges,scan_time)
                    if gp.kl is not None:
                        self.kl_samples.append(gp.kl)
                self.last_measurement = stamp(imu)
            return ZERO,'calibrating'
        if self.started is None:
            if len(self.calibration)<20:
                raise ValueError('insufficient_calibration_samples')
            if np.isinf(self.planner.gp.threshold):
                if len(self.kl_samples)<18:
                    raise ValueError('insufficient_KL_calibration')
                self.planner.gp.threshold=max(1.e-6,max(self.kl_samples))
                print('stationary_KL_limit',self.planner.gp.threshold,flush=True)
            self.bias = float(np.median(self.calibration))
            noise = float(np.std(self.calibration))
            if noise>.08:
                raise ValueError('imu_calibration_noisy')
            self.imu_limit = max(.25,3*noise)
        if self.last_command[0]<-.001:
            self.reverse_until = now+.4
        checks = [('odom_yaw',abs(wz),.500001 if self.started is not None else .08),
                  ('measured_speed',norm(v),.28),('reverse_speed',max(0.,-v[0]),.085),
                  ('unexpected_reverse',max(0.,-v[0]),.025 if now>self.reverse_until and self.planner.escape.mode not in ('reverse','choose_side') else .085)]
        # No command-relative gyro gate during route tracking.
        if self.started is None or self.mode=='arc':
            checks.append(('imu_yaw',abs(gyro-self.bias),max(self.imu_limit,abs(self.last_command[2])+.08)))
        if self.started is None:
            checks.append(('startup_speed',norm(v),.025))
        bad = [(k,x,t) for k,x,t in checks if x>t]
        measurement = (stamp(odom),stamp(imu))
        arc_live = self.mode=='arc' and self.started is not None
        fresh = arc_live and stamp(imu)>self.gyro_time and stamp(odom)>self.odom_time
        if arc_live and bad and self.motion_pause is None:
            self.motion_pause = now
        if (fresh if arc_live else measurement != self.last_measurement):
            self.violations = self.violations+1 if bad else 0
            self.last_measurement = measurement
        if bad:
            detail = ', '.join(f'{k}={x:.4f} limit={t:.4f}' for k,x,t in bad)
            print("MOTION_LIMIT" if self.started is not None and not arc_live else "MOTION_HOLD",detail,flush=True)
            if self.violations>=3:
                raise ValueError('unexpected_motion '+detail)
        if self.origin is None:
            self.origin = pose.copy()
        if self.started is not None:
            dt = stamp(odom)-self.odom_time
            if dt<0 or dt>.5:
                raise ValueError('odom_interval_unreliable')
            if dt>.25:
                raise ValueError(f'odom_gap_ms={dt*1000:.1f}')
            # Integrate bias-corrected gyro using unique sensor timestamps.
            # Raw odometry twist is still command-derived, not wheel feedback.
            gyro_dt = stamp(imu)-self.gyro_time
            if gyro_dt<0 or gyro_dt>.25:
                raise ValueError("imu_interval_unreliable")
            old_heading = self.heading
            # Integrate the actual IMU history between matched scan endpoints.
            delta_yaw,nmid=integrate_yaw(self.inputs.history['/imu'], self.bias,
                self.gyro_time,self.prev_gyro,stamp(imu),gyro-self.bias,peak_pause=peak_pause)
            self.heading += delta_yaw
            self.endpoint_heading += .5*gyro_dt*(self.prev_gyro+gyro-self.bias)
            # Position and local geometry are yaw-aware; allow modest drift
            # during commissioning, but bound the fixed-axis recovery model.
            if abs(self.heading)>HARD_HEADING:
                raise ValueError(f"heading_drift {self.heading:.4f} rad")
            if route_live and bad:
                raise ValueError('unexpected_motion '+detail)
            rejected = False
            convergence_rejected = False
            try:
                self.pos = self.progress.estimate(hits,self.heading)
            except ValueError as exc:
                convergence_rejected=(str(exc)=='scan_inconsistent'
                    and getattr(self.progress,'failed_gates',())==('update',))
                # Only update-only failures can keep an already-stopped convergence
                # hold alive. A second episode, lost overlap, residual/shift
                # rejection, motion violation or IMU peak still fails closed.
                continuing=(self.fit_pause is not None and self.convergence_hold
                            and convergence_rejected)
                if (str(exc) not in ('scan_inconsistent','scan_overlap') or not route_live or jitter
                        or (self.fit_retry_used and not continuing) or peak_pause or bad
                        or self.mismatch_pause is not None):
                    raise
                rejected = True
            finally:
                if abs(self.progress.fit_offset)>.015 or not hasattr(self,'yaw_report') or scan_time-self.yaw_report>=.5:
                    self.yaw_report=scan_time
                    print("YAW_CHECK intermediate",nmid,"heading_deg",round(np.degrees(self.heading),3),
                          "endpoint_deg",round(np.degrees(self.endpoint_heading),3),
                          "fit_offset_deg",round(np.degrees(self.progress.fit_offset),3),
                          "imu_minus_scan_ms",round(1000*(stamp(imu)-scan_time),1),flush=True)
            old_step=dt*self.last_command[:2]
            events=list(self.issued_events)
            step=issued_travel(events,self.integration_stamp,scan_time)
            self.integration_stamp=scan_time
            turn=rotation(.5*(old_heading+self.heading))
            self.command_pos += turn@step
            self.legacy_pos += turn@old_step
            if not rejected:
                self.window.append((scan_time,self.command_pos.copy(),self.pos.copy(),self.legacy_pos.copy()))
                while len(self.window)>1 and scan_time-self.window[0][0]>1.6:
                    self.window.popleft()
                _,c0,p0,l0 = self.window[0]
                dv = self.command_pos-c0
                legacy=self.legacy_pos-l0
                if self.planner.motors_enabled and max(norm(dv),norm(legacy))>.045 and scan_time-self.window[0][0]<.85:
                    print("START_CHECK issued_mm",round(1000*norm(dv),1),
                          "old_mm",round(1000*norm(legacy),1),
                          "scan_mm",round(1000*((self.pos-p0)@dv)/max(norm(dv),1.e-12),1),flush=True)
                if self.planner.motors_enabled and self.mismatch_pause is None:
                    age=scan_time-self.window[0][0]
                    verdict,requested,along=classify_motion(dv,self.pos-p0,age,
                        route_live and not self.mismatch_used and self.fit_pause is None and not peak_pause and not bad)
                    if verdict!='ok':
                        print("STALL_CHECK requested_mm",round(1000*requested,1),
                              "scan_along_mm",round(1000*along,1),
                              "window_s",round(age,3),"verdict",verdict,flush=True)
                        if verdict=='stall':
                            raise ValueError("motion_mismatch")
                        self.mismatch_pause=(now,self.heading,p0.copy(),dv/requested,self.pos.copy())
                        self.mismatch_used=True
                        self.mismatch_stable=0
                        self.mismatch_prev_pos=self.pos.copy()
                        self.mismatch_spin=self.planner.spin
                        print("MISMATCH_VERIFY zero | one bounded settled recheck",flush=True)
            self.path += dt*max(norm(v),norm(self.last_command[:2]))
            if self.path>getattr(self,'max_travel',4.) or abs(self.pos[1])>getattr(self,'max_lateral',1.):
                raise ValueError('travel_limit')
        if self.mismatch_pause is not None:
            # This is a zero-output verification, not a bypass. All earlier
            # motion, timestamp, pose, travel and heading checks still apply.
            since,h0,p0,direction,hold_pos=self.mismatch_pause
            if rejected or peak_pause or bad or self.fit_pause is not None:
                raise ValueError('motion_mismatch verification_sensor_failure')
            if len(hits)<120 or not np.isfinite(hits).all() or norm(hits,axis=1).min()<SAFE:
                raise ValueError('proximity_hard')
            if abs(v[1])>.015:
                raise ValueError('unexpected_strafe')
            if not Visibility(hits).check(np.zeros(2),0.):
                raise ValueError('unobserved_footprint')
            speed=max(float(self.last_command[0]),float(v[0]),0.)
            if speed>0:
                brake=speed*(.55+speed/.8)
                drift=brake*max(abs(self.last_command[2]),abs(gyro-self.bias))*(.55+speed/.4)
                if segment_clearance(cKDTree(hits),ZERO[:2],np.array([brake,0.]))<SAFE+drift:
                    raise ValueError('braking_intrusion')
            if self.mismatch_spin is not None:
                _,h,sign=self.mismatch_spin
                if sign*(self.heading-h)<-.025:
                    raise ValueError('opposite_yaw')
            if (now-since>=1. or abs(self.heading-h0)>.15
                    or (self.pos-p0)@direction<.006 or (self.pos-hold_pos)@direction<-.008):
                raise ValueError('motion_mismatch verification_failed')
            scan_settled=norm(self.pos-self.mismatch_prev_pos)<=.008
            self.mismatch_prev_pos=self.pos.copy()
            settled=(now>since and stamp(imu)>self.gyro_time and stamp(odom)>self.odom_time
                     and abs(gyro-self.bias)<=.08 and abs(wz)<=.08 and norm(v)<=.025 and scan_settled)
            self.mismatch_stable=self.mismatch_stable+1 if settled else 0
            self.odom_time,self.gyro_time,self.prev_gyro=stamp(odom),stamp(imu),gyro-self.bias
            self.last_command=ZERO.copy()
            self.planner.target=None
            self.planner.stop('hold_motion_mismatch')
            if self.mismatch_stable<3:
                return ZERO.copy(),'hold_motion_mismatch'
            self.mismatch_pause=None
            # Only reset the comparison window after a verified settled hold.
            # The fixed scan reference, pose, deadline and travel are unchanged.
            self.window.clear()
            self.window.append((scan_time,self.command_pos.copy(),self.pos.copy(),self.legacy_pos.copy()))
            print('MISMATCH_RESUME fresh solve | retry consumed',flush=True)
        if self.started is not None and route_live and (peak_pause or rejected or self.fit_pause is not None):
            if len(hits)<120 or not np.isfinite(hits).all() or norm(hits,axis=1).min()<SAFE:
                raise ValueError('proximity_hard')
            if abs(v[1])>.015:
                raise ValueError('unexpected_strafe')
            if not Visibility(hits).check(np.zeros(2),0.):
                raise ValueError('unobserved_footprint')
            speed=max(float(self.last_command[0]),float(v[0]),0.)
            if speed>0:
                brake=speed*(.55+speed/.8)
                drift=brake*max(abs(self.last_command[2]),abs(gyro-self.bias))*(.55+speed/.4)
                if segment_clearance(cKDTree(hits),ZERO[:2],np.array([brake,0.]))<SAFE+drift:
                    raise ValueError('braking_intrusion')
            if self.fit_pause is None:
                self.fit_retry_used=True
                self.convergence_hold=convergence_rejected and not peak_pause
                self.peak_wait=peak_pause
                self.fit_pause=now
                self.pause_heading=self.heading
                spin=self.planner.spin
                self.pause_spin=spin
                print('FIT_PAUSE zero | automatic retry after three settled scans',
                      'scan_rejected',rejected,'imu_peak',peak_pause,flush=True)
            if self.pause_spin is not None:
                _,h,sign=self.pause_spin
                if sign*(self.heading-h)<-.025:
                    raise ValueError('opposite_yaw')
            if now-self.fit_pause>=1. or abs(self.heading-self.pause_heading)>.15:
                raise ValueError('fit_pause_limit')
            settled=(not rejected and not bad and now>self.fit_pause
                     and stamp(imu)>self.gyro_time and stamp(odom)>self.odom_time
                     and abs(gyro-self.bias)<=.08 and abs(wz)<=.08 and norm(v)<=.025)
            self.settled_frames=self.settled_frames+1 if settled else 0
            self.odom_time,self.gyro_time,self.prev_gyro=stamp(odom),stamp(imu),gyro-self.bias
            if self.settled_frames<3:
                self.last_command=ZERO.copy()
                return self.planner.stop('hold_fit')
            self.fit_pause=None
            self.convergence_hold=False
            self.planner.target=None
            print('FIT_RESUME fresh solve',flush=True)
        self.odom_time = stamp(odom)
        self.gyro_time = stamp(imu)
        self.prev_gyro = gyro-self.bias
        if arc_live and self.motion_pause is not None:
            if now-self.motion_pause>1.:
                raise ValueError('motion_hold_timeout')
            settled = fresh and not bad and abs(gyro-self.bias)<=.08 and norm(v)<=.025 and abs(wz)<=.08
            self.stable = self.stable+1 if settled else 0
            if self.stable<3:
                self.last_command = ZERO.copy()
                self.planner.stop('hold_motion')
                return ZERO.copy(),'hold_motion'
            self.motion_pause=None
            self.stable=0
            self.planner.arc.ramping=True
            print('MOTION_RESUME fresh stable readings',flush=True)
        if bad or jitter:
            if self.started is not None:
                raise ValueError('unexpected_motion '+detail)
            if self.started is None:
                self.good = 0
            self.last_command = ZERO.copy()
            self.planner.stop('hold')
            return ZERO,'hold_motion' if bad else 'hold_jitter'
        # Replanning failures do not authorize movement while the robot is
        # coasting. Once stationary, re-run the complete planner on fresh data.
        if self.replan_pause is not None:
            pause=self.replan_pause
            if len(hits)<120 or not np.isfinite(hits).all() or norm(hits,axis=1).min()<SAFE:
                raise ValueError('proximity_hard')
            if abs(v[1])>.015:
                raise ValueError('unexpected_strafe')
            if not Visibility(hits).check(np.zeros(2),0.):
                raise ValueError('unobserved_footprint')
            speed=max(float(v[0]),float(self.last_command[0]),0.)
            if speed>0:
                brake=speed*(.55+speed/.8)
                drift=brake*max(abs(wz),abs(gyro-self.bias))*(.55+speed/.4)
                if segment_clearance(cKDTree(hits),ZERO[:2],np.array([brake,0.]))<SAFE+drift:
                    raise ValueError('braking_intrusion')
            if now-self.hold_since>=2.:
                return ZERO.copy(),'replan_exhausted:'+pause['reason']
            stationary=(norm(self.pos-pause['pos'])<=.008
                        and norm(v)<=.025 and abs(gyro-self.bias)<=.08 and abs(wz)<=.08)
            pause['pos']=self.pos.copy()
            pause['stable']=pause['stable']+1 if stationary else 0
            if pause['stable']<3:
                self.last_command=ZERO.copy()
                return self.planner.stop('hold_replan:'+pause['reason'])
            self.replan_pause=None
            self.planner.plan=None
            self.planner.recovery_solve=True
            print('REPLAN_RESUME | fresh settled scan | prior',pause['reason'],flush=True)
        u,state = self.planner.step(self.pos,hits,active=self.started is not None,measured=v,scan_time=scan_time,heading=self.heading,gyro_rate=gyro-self.bias)
        recoverable = ('no_feasible_control','no_feasible_subgoal','goal_clearance','turn_transition','no_progress','heading_settle')
        if state in recoverable:
            if self.started is None:
                self.good = 0
            if self.hold_since is None:
                self.hold_since = now
                if state!='turn_transition' and self.started is not None:
                    if self.replan_anchor is None or norm(self.pos-self.replan_anchor)>=.10:
                        self.replan_anchor=self.pos.copy()
                        self.replan_anchor_count=0
                    if self.replan_count>=8 or self.replan_anchor_count>=2:
                        return ZERO,'replan_exhausted:'+state
                    self.replan_count+=1
                    self.replan_anchor_count+=1
            self.last_command = ZERO.copy()
            if now-self.hold_since<2.:
                if state!='turn_transition' and self.started is not None:
                    self.replan_pause={'reason':state,'pos':self.pos.copy(),'stable':0}
                return ZERO,'hold_replan:'+state
            return ZERO,'replan_exhausted:'+state
        if state!='tracking':
            return ZERO,state
        self.hold_since = None
        if self.started is None:
            # Recovery may return tracking with a zero command. It is not a
            # valid startup movement proposal. Require three consecutive ones.
            if norm(u) < 1e-6:
                self.good = 0
                self.planner.stop('startup_zero_proposal')
                return ZERO,'hold_startup'
            self.good += 1
            if self.good<3:
                self.planner.stop('waiting')
                return ZERO,'confirming' if self.good<3 else 'ready'
            self.progress = Progress(hits,self.heading)
            self.progress.estimate(hits,self.heading)
            self.integration_stamp = scan_time
            self.command_pos = np.zeros(2)
            self.legacy_pos = np.zeros(2)
            self.window = deque([(scan_time,self.command_pos.copy(),self.pos.copy(),self.legacy_pos.copy())])
            self.started = now
        self.last_command = u.copy()
        return u,state
