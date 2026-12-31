"""ROS sensor synchronization, motion verification and trial envelope."""
import time
from lab_limits import MAX_FORWARD, MAX_HEADING, HARD_HEADING, RELAXED
from progress import Progress
from nmpc import SAFE
from scipy.spatial import cKDTree
from visibility import Visibility
from collections import deque
import numpy as np
from planner import rotation, ZERO, norm, segment_clearance
from robot import matrix, stamp
from yaw_reg import YawRegulator, direction_verdict
from retreat import Retreat


YAW_STOP = 1.5 if RELAXED else .65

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
    if RELAXED:
        return 'ok',requested,0.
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
    legs = ()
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
        goal_limit=2. if self.mode=='arc' else 10.
        self.enable_retreat=param('enable_retreat',bool(RELAXED and self.mode=='route'))
        if self.enable_retreat and self.mode!='route':
            raise ValueError('retreat requires route mode')
        # Optional fixed floor grid. Unset keeps the original straight route.
        spec=param('tile_waypoints','')
        self.legs=()
        if spec:
            from tile_route import tile_legs
            if self.mode=='arc' or not isinstance(spec,str):
                raise ValueError('tile_waypoints requires a route and x,y;x,y pairs')
            pairs=[pair.split(',') for pair in spec.split(';')]
            if any(len(pair)!=2 for pair in pairs):
                raise ValueError('expected x,y;x,y')
            self.tile_size=param('tile_size_m',.60)
            self.legs=tile_legs([float(x) for pair in pairs for x in pair],self.tile_size)
            if any(not .1<=leg.length<=goal_limit for leg in self.legs):
                raise ValueError('each tile leg must be 0.1 to 10 m')
            self.goal_m=self.legs[0].length
            print('TILE_ROUTE right,forward',spec,'tile_m',self.tile_size,flush=True)
        distance=sum(leg.length for leg in self.legs) if self.legs else self.goal_m
        expected=param('expected_time_s',5. if self.mode=='arc' else max(40.,20.*distance))
        if not (.1<=self.goal_m<=goal_limit and 0<=self.threshold<np.inf and 0<expected<=300):
            raise ValueError('invalid lab goal, KL or expected time')
        self.timeout_s=2*expected
        self.max_travel=max(2.60,(3.00 if RELAXED else 1.50)*distance)
        import lab_limits
        self.max_lateral=lab_limits.configure_corridor(param('wide_corridor',False))
        print('LATERAL_LIMIT_M', self.max_lateral,flush=True)
        self.reset()
        print('Research',self.mode,'vx <= 0.20 m/s | vy = 0 | heading recovery beyond +/-115 deg, +/-120 deg hard | yaw rate <= 0.35 rad/s',flush=True)

    def _route_pose(self):
        if not self.legs:
            return self.pos,self.heading
        xy,yaw=self.legs[self.leg_index].project(self.pos,self.heading)
        return np.asarray(xy),yaw

    def _arrival(self):
        k=self.leg_index
        print('TILE_REACHED',k+1,'estimated_xy',(-self.pos[1]/self.tile_size,
              self.pos[0]/self.tile_size),'path_m',self.path,flush=True)
        self.last_command=ZERO.copy()
        if k+1==len(self.legs):
            return ZERO.copy(),'scan_goal_estimate'
        old=self.planner
        self.leg_index+=1
        self.goal_m=self.legs[self.leg_index].length
        # Drop leg-local targets, plans and obstacle memory, retain perception,
        # motor state, pose, watchdog, retreat budget and mission counters.
        self.planner=Route('route')
        for attr in ('gp','motors_enabled','rng','solves','reused','subgoal_switches','hold_resets'):
            setattr(self.planner,attr,getattr(old,attr))
        self.planner.goal=np.array([self.goal_m,0.])
        self.retreat.samples.clear()
        if self.retreat.last_anchor is not None:
            a=self.legs[k]
            world=np.asarray(a.start)+rotation(a.yaw)@self.retreat.last_anchor
            self.retreat.last_anchor=np.asarray(self.legs[k+1].project(world,0.)[0])
        self.hold_since=None
        self.waypoint_pause=True
        return ZERO.copy(),'hold_waypoint'

    def reset(self):
        self.leg_index=0
        self.waypoint_pause=False
        if self.legs:
            self.goal_m=self.legs[0].length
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
        self.overlap_hold = False
        self.scan_fit_hold = False
        self.peak_wait = False
        self.yaw_reg=YawRegulator()
        self.yaw_hold_anchor=None
        self.direction_retry_used=False
        self.direction_hold=None
        self.settled_frames = 0
        self.gap_pause=None
        self.hold_since = None
        self.replan_pause=None
        self.replan_count=0
        self.replan_anchor=None
        self.replan_anchor_count=0
        self.last_measurement = None
        self.issued_events = deque(maxlen=128)
        self.last_command = ZERO.copy()
        self.reverse_until = 0.
        self.retreat=Retreat()
        self.retreat_force=False
        self.planner=Route('route' if self.mode=='dry_route' else self.mode)
        if self.mode=='arc':
            from arc import Arc
            self.planner.arc=Arc()
        self.planner.goal=np.array([getattr(self,'goal_m',1.20),0.])
        self.kl_samples=[]
        self.planner.gp.threshold=getattr(self,'threshold',0.) or np.inf
        self.planner.motors_enabled=getattr(self,'motors_enabled',True)

    def stuck(self,state):
        # No feasible path for 2 s: try a bounded retreat (max 3) and replan
        # instead of ending the run. After the retreats are used, halt as before.
        # Retreat only helps when the planner has no path. A blocked goal
        # (goal_clearance) or a settling turn is not fixed by reversing.
        if (RELAXED and getattr(self,'enable_retreat',False) and not self.retreat.active
                and state in ('no_feasible_control','no_feasible_subgoal')
                and self.retreat.attempts<3 and not self.retreat_force):
            self.retreat_force=True
            self.replan_pause=None
            self.hold_since=None
            self.replan_count=0
            self.replan_anchor_count=0
            self.last_command=ZERO.copy()
            print('STUCK',state,'| requesting bounded retreat',flush=True)
            return ZERO.copy(),'hold_stuck_retreat'
        return ZERO.copy(),'replan_exhausted:'+state

    @staticmethod
    def _turn_visible(hits,forward,yaw):
        from escape import BODY_HALF
        if (len(hits)<120 or not np.isfinite(hits).all() or
                not np.isfinite([forward,yaw]).all() or forward<0):
            return False
        vis=Visibility(hits)
        if vis.max_gap>np.deg2rad(20):
            return False
        # Enclose the curved stopping path by a straight segment plus
        # lateral drift. Bound corner displacement over the whole turn.
        duration=.55+forward/.8
        travel=forward*duration
        angle=abs(yaw)*duration
        if angle>=np.pi/2:
            return False
        return bool(vis.check(np.zeros(2),0.,extra=travel*np.sin(angle),
                    rotation_pad=norm(BODY_HALF)*angle,end=np.array([travel,0.])))

    def _gap_clear(self,pause,hits,stationary):
        if 'turn' in pause:
            visible=self._turn_visible(hits,*pause['turn'])
            pause['clear']=pause['clear']+1 if stationary and visible else 0
            if pause['stable']>=3 and pause['clear']>=2:
                return True
            if pause['scans']>=5:
                raise ValueError('turn_gap')
            return False
        from escape import coverage_gaps
        end=np.array([pause['distance'],0.])
        gaps=coverage_gaps(hits,0.,SAFE+norm(end),end=end)
        if gaps is None:
            raise ValueError('leading_gap_stop')
        pause['clear']=pause['clear']+1 if stationary and not gaps else 0
        if pause['stable']>=3 and pause['clear']>=2:
            return True
        if pause['scans']>=5:
            raise ValueError('leading_gap_stop')
        return False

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
        if self.gap_pause is not None:
            self.gap_pause['scans']+=1
            if self.gap_pause['scans']>5 or now-self.gap_pause['start']>=1.:
                raise ValueError('turn_gap' if 'turn' in self.gap_pause else 'leading_gap_stop')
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
            dead_reckon = False
            overlap_rejected = False
            try:
                self.pos = self.progress.estimate(hits,self.heading)
            except ValueError as exc:
                if RELAXED and str(exc) in ('scan_inconsistent','scan_overlap','scan_unobservable','scan_nonfinite'):
                    # Keep driving on commanded-motion dead reckoning; the fit
                    # is retried from that pose on the next scan.
                    dead_reckon=True
                    print('SCAN_FIT_SKIPPED',str(exc),'| dead reckoning',flush=True)
                else:
                    convergence_rejected=(str(exc)=='scan_inconsistent'
                        and getattr(self.progress,'failed_gates',())==('update',))
                    # The same bounded zero-command registration hold may
                    # contain more rejected scans. No motion until three
                    # consecutive fresh accepted settled scans.
                    continuing=(self.fit_pause is not None and self.scan_fit_hold
                                and str(exc) in ('scan_inconsistent','scan_overlap'))
                    if (str(exc) not in ('scan_inconsistent','scan_overlap') or not route_live or jitter
                            or (self.fit_retry_used and not continuing) or peak_pause or bad
                            or self.mismatch_pause is not None or self.retreat.active):
                        raise
                    overlap_rejected=(str(exc)=='scan_overlap')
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
            if dead_reckon:
                self.pos = self.pos + turn@step
                self.progress.pos = self.pos.copy()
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
                        route_live and not self.retreat.active and not self.mismatch_used and self.fit_pause is None and not peak_pause and not bad)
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
            if self.path>getattr(self,'max_travel',4.) or abs(self._route_pose()[0][1])>getattr(self,'max_lateral',1.):
                raise ValueError('travel_limit')
        if self.retreat.active and not RELAXED and (rejected or peak_pause or bad or self.yaw_reg.active
                or self.fit_pause is not None or self.mismatch_pause is not None):
            raise ValueError('retreat_sensor_or_motion_failure')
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
        if (route_live and not self.yaw_reg.active and self.fit_pause is None
                and self.mismatch_pause is None and not rejected and not peak_pause
                and not bad and self.planner.spin is not None):
            _,h,sign=self.planner.spin
            verdict=direction_verdict(sign*(self.heading-h),gyro-self.bias,
                                      self.direction_retry_used)
            if verdict=='stop':
                raise ValueError('opposite_yaw')
            if verdict=='verify':
                if not self.yaw_reg.begin_direction_verification(stamp(imu),now):
                    raise ValueError('opposite_yaw')
                self.direction_retry_used=True
                self.direction_hold=(sign,h)
                self.yaw_hold_anchor=(self.heading,self.pos.copy())
                print('YAW_DIRECTION_VERIFY | zero | one settled recheck',flush=True)
        if route_live and self.yaw_reg.active:
            # Emergency overspeed, stale data, mismatch and scan gates above
            # remain active. A preemptive zero never authorizes blind motion.
            if rejected or peak_pause or bad or self.fit_pause is not None:
                raise ValueError('yaw_regulation_sensor_failure')
            if len(hits)<120 or not np.isfinite(hits).all() or norm(hits,axis=1).min()<SAFE:
                raise ValueError('proximity_hard')
            if abs(v[1])>.015 or not Visibility(hits).check(np.zeros(2),0.):
                raise ValueError('yaw_regulation_footprint')
            speed=max(float(self.last_command[0]),float(v[0]),0.)
            if speed>0:
                brake=speed*(.55+speed/.8)
                drift=brake*max(abs(self.last_command[2]),abs(gyro-self.bias))*(.55+speed/.4)
                if segment_clearance(cKDTree(hits),ZERO[:2],np.array([brake,0.]))<SAFE+drift:
                    raise ValueError('braking_intrusion')
            h0,p0=self.yaw_hold_anchor
            if self.direction_hold is not None:
                sign,reference=self.direction_hold
                if (abs(self.heading-h0)>.015 or sign*(self.heading-reference)<-.035
                        or sign*(gyro-self.bias)<-.08):
                    raise ValueError('opposite_yaw')
            if abs(self.heading-h0)>.15 or norm(self.pos-p0)>.055:
                raise ValueError('yaw_regulation_motion_limit')
            stationary=(stamp(imu)>self.gyro_time and stamp(odom)>self.odom_time
                        and abs(gyro-self.bias)<=.08 and abs(wz)<=.08 and norm(v)<=.025)
            state=self.yaw_reg.settle(now,stamp(imu),stationary)
            self.odom_time,self.gyro_time,self.prev_gyro=stamp(odom),stamp(imu),gyro-self.bias
            self.last_command=ZERO.copy()
            self.planner.target=None
            self.planner.stop('hold_yaw_regulation')
            if state=='timeout':
                raise ValueError('yaw_regulation_timeout')
            if state!='resume':
                return ZERO.copy(),'hold_yaw_regulation'
            self.planner.yaw_cap=self.yaw_reg.cap
            self.yaw_hold_anchor=None
            self.direction_hold=None
            print('YAW_REG_RESUME | new NMPC cap',self.yaw_reg.cap,flush=True)
            # This cycle remains at zero. The next fresh scan replans.
            return ZERO.copy(),'hold_yaw_regulation'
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
                self.overlap_hold=overlap_rejected and not peak_pause
                self.scan_fit_hold=bool(rejected and not peak_pause)
                self.settled_frames=0
                self.peak_wait=peak_pause
                self.fit_pause=now
                self.pause_heading=self.heading
                spin=self.planner.spin
                self.pause_spin=spin
                print('FIT_PAUSE zero | automatic retry after three settled scans',
                      'scan_rejected',rejected,'imu_peak',peak_pause,flush=True)
            if self.pause_spin is not None and not RELAXED:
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
            self.overlap_hold=False
            self.scan_fit_hold=False
            self.planner.target=None
            print('FIT_RESUME fresh solve',flush=True)
        retreat_fresh=(self.started is not None and stamp(odom)>self.odom_time
                       and stamp(imu)>self.gyro_time)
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
        route_pos,route_heading=self._route_pose()
        if self.waypoint_pause:
            if len(hits)<120 or not np.isfinite(hits).all() or norm(hits,axis=1).min()<SAFE:
                raise ValueError('proximity_hard')
            if norm(v)>.015 or max(abs(wz),abs(gyro-self.bias))>.05:
                return ZERO.copy(),'hold_waypoint'
            self.waypoint_pause=False
        if self.gap_pause is None and route_live and getattr(self,'enable_retreat',False):
            triggered=self.retreat.observe(scan_time,route_pos,hits,self.last_command) if not self.retreat.active else False
            forced=self.retreat_force and not self.retreat.active
            self.retreat_force=False
            if not self.retreat.active and (triggered or forced):
                # Check the previous forward stopping tube before replacing its command.
                speed=max(0.,float(v[0]),float(self.last_command[0]))
                brake=speed*(.55+speed/.8)
                drift=brake*max(abs(wz),abs(gyro-self.bias),abs(self.last_command[2]))*(.55+speed/.4)
                if segment_clearance(cKDTree(hits),ZERO[:2],np.array([brake,0.]))<SAFE+drift:
                    raise ValueError('braking_intrusion')
                self.retreat.start(now,route_pos,route_heading)
                self.replan_pause=None
                self.hold_since=None
                self.planner.transition_since=None
                self.planner.stop('hold_retreat_brake')
                self.last_command=ZERO.copy()
                print('RETREAT_START | nearby obstacle and persistent lack of progress',flush=True)
                return ZERO.copy(),'hold_retreat_brake'
            if self.retreat.active:
                try:
                    u,state=self.retreat.step(now,route_pos,route_heading,hits,v,gyro-self.bias,wz,
                        fresh=retreat_fresh,lateral_limit=self.max_lateral)
                except ValueError as exc:
                    # A failed retreat is abandoned, never a halt: zero command,
                    # then a fresh forward replan. Collision stop is unchanged.
                    if not RELAXED or str(exc)=='proximity_hard':
                        raise
                    print('RETREAT_ABORT',str(exc),'| zero command, fresh forward replan',flush=True)
                    self.retreat.phase=None
                    self.retreat.samples.clear()
                    self.retreat.last_anchor=route_pos.copy()
                    self.planner.stop('hold_retreat_abort')
                    self.planner.side_anchor=None
                    self.planner.preferred_side=0
                    self.planner.target=None
                    self.planner.recovery_solve=True
                    self.planner.stagnation_pos=None
                    self.planner.stagnation_time=None
                    self.last_command=ZERO.copy()
                    self.window.clear()
                    self.window.append((scan_time,self.command_pos.copy(),self.pos.copy(),self.legacy_pos.copy()))
                    return ZERO.copy(),'hold_retreat_abort'
                self.planner.stop(state)
                self.planner.escape.mode='reverse' if state=='tracking' else 'retreat_hold'
                self.last_command=u.copy()
                if state in ('hold_retreat_ready','hold_retreat_complete'):
                    # New direction from verified stationary state; do not compare
                    # the old forward command integral to the reverse trajectory.
                    self.window.clear()
                    self.window.append((scan_time,self.command_pos.copy(),self.pos.copy(),self.legacy_pos.copy()))
                if state=='hold_retreat_complete':
                    self.planner.target=None
                    self.planner.recovery_solve=True
                    self.planner.stagnation_pos=None
                    self.planner.stagnation_time=None
                    if RELAXED:
                        # A stuck robot never travels, so the side latch could
                        # pin the wrong side forever: release it after a retreat.
                        self.planner.side_anchor=None
                        self.planner.preferred_side=0
                    print('RETREAT_COMPLETE | fresh forward replan',flush=True)
                return u,state
        # Replanning failures do not authorize movement while the robot is
        # coasting. Once stationary, re-run the complete planner on fresh data.
        retry_gap=self.gap_pause is not None
        if retry_gap or self.replan_pause is not None:
            pause=self.gap_pause if retry_gap else self.replan_pause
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
            if not retry_gap and now-self.hold_since>=2.:
                return self.stuck(pause['reason'])
            stationary=(norm(self.pos-pause['pos'])<=.008
                        and norm(v)<=.025 and abs(gyro-self.bias)<=.08 and abs(wz)<=.08)
            pause['pos']=self.pos.copy()
            pause['stable']=pause['stable']+1 if stationary else 0
            if retry_gap:
                if not self._gap_clear(pause,hits,stationary):
                    self.last_command=ZERO.copy()
                    return self.planner.stop('hold_turn_gap' if 'turn' in pause else 'hold_leading_gap')
                self.gap_pause=None
                self.planner.plan=None
                print('GAP_CLEAR | settled, checking fresh plan',flush=True)
            else:
                if pause['stable']<3:
                    self.last_command=ZERO.copy()
                    return self.planner.stop('hold_replan:'+pause['reason'])
                self.replan_pause=None
                self.planner.plan=None
                self.planner.recovery_solve=True
                print('REPLAN_RESUME | fresh settled scan | prior',pause['reason'],flush=True)
        u,state = self.planner.step(route_pos,hits,active=self.started is not None,measured=v,scan_time=scan_time,heading=route_heading,gyro_rate=gyro-self.bias)
        if self.legs and state=="scan_goal_estimate":
            return self._arrival()
        if state=='turn_gap' and route_live and not retry_gap:
            turn=self.planner.diagnostics.get('blocked_turn')
            if turn is not None and np.isfinite(turn).all():
                self.gap_pause=dict(turn=turn,pos=self.pos.copy(),stable=0,
                                    clear=0,scans=0,start=now)
                self.last_command=ZERO.copy()
                return ZERO.copy(),'hold_turn_gap'
        if retry_gap and 'turn' in pause and state=='tracking':
            if not self._turn_visible(hits,u[0],u[2]):
                self.last_command=ZERO.copy()
                return self.planner.stop('turn_gap')
            print('TURN_GAP_RESUME | fresh command checked',flush=True)
        if state=='leading_gap_stop' and route_live and not retry_gap:
            distance=self.planner.diagnostics.get('blocked_forward_m')
            if distance is not None and np.isfinite(distance) and distance>0:
                self.gap_pause=dict(distance=distance,pos=self.pos.copy(),stable=0,
                                    clear=0,scans=0,start=now)
                self.last_command=ZERO.copy()
                return ZERO.copy(),'hold_leading_gap'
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
                        return self.stuck(state)
                    self.replan_count+=1
                    self.replan_anchor_count+=1
            self.last_command = ZERO.copy()
            if now-self.hold_since<2.:
                if state!='turn_transition' and self.started is not None:
                    self.replan_pause={'reason':state,'pos':self.pos.copy(),'stable':0}
                return ZERO,'hold_replan:'+state
            return self.stuck(state)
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
