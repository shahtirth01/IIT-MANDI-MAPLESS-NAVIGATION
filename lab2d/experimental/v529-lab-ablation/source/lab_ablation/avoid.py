"""Supervised one-metre fixed-heading Mecanum trial. Command-based progress."""
import time
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
from escape import Escape, observed, coverage_gaps
from planner import rotation, Planner, ZERO, LIMIT, D_SAFE, N_C, ROBUST_EXTRA, norm, shoot, subgoal, segment_clearance, path_clearance, DT, MAX_BASE_RANGE
from robot import matrix, stamp, main as adapter


class Inputs:
    """Match to the newest scan without extrapolating or fusing sources."""
    def __init__(self):
        self.history = {k:deque(maxlen=32) for k in ('/odom_raw','/imu')}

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


REQUESTED_CRUISE = .30
# The installed /cmd_vel callback clips each linear axis at 0.20 m/s.
# Keep the optimizer consistent with the driver, including on diagonals.
DRIVER_LIMIT = .20
DETOUR_RESERVE = .30  # former hard selector reserve; now preference and commissioning speed zone


def corridor_near(points,target):
    direction = target / max(norm(target),1e-9)
    along = points @ direction
    lateral = norm(points-along[:,None]*direction,axis=1)
    return bool(np.any((along>=0)&(along<.55)&(lateral< DETOUR_RESERVE))
                or np.any(norm(points,axis=1)<LIMIT+.025))


def cruise_limit(request,goal,target,points):
    cap = min(request,DRIVER_LIMIT)
    # Approach the goal, detour and pass obstacles at the commissioning speed.
    if (abs(goal[1])>.15 or goal[0]<.35 or corridor_near(points,target)
            or abs(target[1])>.12):
        return min(.10,cap)
    return cap


class Detour(Planner):
    def __init__(self,cruise=.10):
        super().__init__()
        self.history = deque(maxlen=4)
        self.coverage_history = deque(maxlen=3)
        self.motors_enabled = True
        self.side = 0
        self.escape = Escape()
        self.cruise = cruise
        self.goal = np.array([1.,0.])
        self.hold_since = None
        self.axis_only = False
        self.heading = 0.
        self.axis_ref = None
        self.heading_rate = 0.
        self.hold_resets = 0
        self.subgoal_switches = 0
        self.coverage_advisory = False

    def stop(self, reason):
        if np.any(self.last) or self.queue:
            self.hold_resets += 1
        return super().stop(reason)

    def step(self,pos,hits,active=True,measured=None,scan_time=None,heading=0.,gyro_rate=0.):
        self.diagnostics = {'hold_resets':self.hold_resets,'subgoal_switches':self.subgoal_switches}
        hits = np.asarray(hits,float)
        valid = np.isfinite(hits).all(axis=1) & (norm(hits,axis=1)<=MAX_BASE_RANGE)
        self.diagnostics['invalid_hits'] = int((~valid).sum())
        hits = hits[valid]
        ranges = norm(hits,axis=1)
        if len(hits)<120 or not np.isfinite(ranges).all() or np.any(ranges<=0):
            return self.stop('invalid_scan')
        if ranges.min()<LIMIT:
            return self.stop('proximity_hard')
        # Acceptance tests must use the same current-scan coverage policy as
        # motor-enabled operation. Never turn historical returns into coverage.
        recent = hits
        self.coverage_history.clear()  # retained for adapter compatibility
        R = rotation(heading)
        if abs(heading-self.heading)> .02:
            self.queue = []
        self.heading = heading
        # Small correction only while translating; retain existing 0.08 rad/s odom bound.
        yaw_rate = float(np.clip(-1.2*heading-.20*gyro_rate,-.075,.075))
        if abs(heading)<.015 and abs(gyro_rate)<.04:
            yaw_rate = 0.
        if abs(yaw_rate-self.heading_rate)>.02:
            self.queue = []
        self.heading_rate = yaw_rate
        self.history.append(hits@R.T+pos)
        pts = (np.vstack(self.history)-pos)@R
        if norm(pts,axis=1).min()<LIMIT:
            return self.stop('history_proximity_hard')
        near = pts[norm(pts,axis=1)<1.5]
        if len(near):
            side = near.copy()
            side[:,1] -= np.clip(side[:,1],-.025,.025)
            pts = np.vstack((hits,near,side))
        g = (self.goal-pos)@R
        if norm(g)<=.05:
            return self.stop('estimated_goal')
        if (self.goal-pos)[0]<-.01:
            return self.stop('overshoot')
        tree = cKDTree(pts)
        changed = self.gp.observe(hits/ranges[:,None],ranges,scan_time=scan_time)
        old_mode = self.escape.mode
        self.escape.axis_only = self.axis_only
        if self.coverage_advisory and np.any((hits[:,0]>0)&(hits[:,0]<.45)&(np.abs(hits[:,1])<=.21)):
            return self.stop('lab_front_obstacle')
        recovery = None if self.coverage_advisory else self.escape.update(hits,pts,pos,time.monotonic(),active,measured,heading)
        if recovery is not None:
            self.queue = []
            self.target = None
            self.axis_ref = None
            self.last = recovery[0].copy() if recovery[1]=='tracking' else ZERO.copy()
            self.diagnostics['recovery'] = self.escape.mode
            return recovery
        if norm(pts,axis=1).min()<D_SAFE:
            return self.stop('buffer_proximity')
        prev = None if self.target is None else (self.target-pos)@R
        def bias(ends):
            return np.where(ends[:,:,0]<-.001,np.inf,
                            .65*np.maximum(0.,-self.side*ends[:,:,1]))
        replan = changed or not self.queue or prev is None or norm(prev)<.18 or old_mode!=self.escape.mode
        if replan:
            if self.escape.mode=='sidestep':
                self.side = self.escape.side
                target = np.array([0.,self.side*.18])
            else:
                target = subgoal(tree,self.gp,g,prev,bias,reserve=DETOUR_RESERVE,diagnostics=self.diagnostics)
            if target is None or target[0]<-.001:
                return self.stop('blocked')
            new_target = target@R.T+pos
            if self.target is not None and norm(new_target-self.target)>.10:
                self.subgoal_switches += 1
            self.target = new_target
            cross = (g[0]*target[1]-g[1]*target[0])/norm(g)
            if not self.side and abs(cross)>.055:
                self.side = int(np.sign(cross))
            if norm(target-g)<1e-6:
                self.side = 0
        else:
            target = prev
        # Choose one full-horizon translation reference. Never choose a forward
        # rollout merely because its first command is lateral braking.
        axis_ref = None
        if self.axis_only:
            if self.escape.mode=='sidestep':
                axis_ref = np.array([0.,float(self.escape.side)])
            elif target[0]>.10 and target[0]>=abs(target[1]):
                axis_ref = np.array([1.,0.])
            elif abs(target[1])>.025:
                axis_ref = np.array([0.,float(np.sign(target[1]))])
            else:
                axis_ref = np.array([1.,0.])
            if self.axis_ref is not None and not np.array_equal(axis_ref,self.axis_ref):
                self.queue = []
                replan = True
            self.axis_ref = axis_ref.copy()
        self.diagnostics.update(axis_ref=None if axis_ref is None else axis_ref.tolist(),
            heading_rad=float(heading), yaw_rate_ref=yaw_rate,
            hold_resets=self.hold_resets, subgoal_switches=self.subgoal_switches)
        cap = cruise_limit(self.cruise,g,target,pts)
        self.diagnostics.update(cruise_cap_mps=float(cap),
            local_target_m=target.tolist(), local_goal_m=g.tolist(),
            near_corridor=bool(corridor_near(pts,target)))
        # Keep the collision envelope; shorten only the coverage lookahead
        # to the stopping tube of each receding-horizon command. Include
        # measured and previous velocities, not just the new proposal.
        rejection = {'braking_clearance': 0, 'angular_coverage': 0}
        failed_coverage = []
        advisory_count = [0]
        def safe_velocity(vel):
            speed = norm(vel)
            if speed < 1e-6:
                return True
            end = vel*(.55+speed/.8)
            radius = LIMIT+.016+.012+norm(end)
            if segment_clearance(tree,np.zeros(2),end)<LIMIT+.016:
                rejection['braking_clearance'] += 1
                return False
            bearing = np.arctan2(vel[1],vel[0])
            gaps = coverage_gaps(recent,bearing,radius,end=end)
            if gaps is None or gaps:
                rejection['angular_coverage'] += 1
                failed_coverage.append(dict(velocity=vel.round(4).tolist(),
                    bearing_deg=float(np.degrees(bearing)),radius_m=float(radius),gaps_deg=gaps))
                # Invalid geometry is still a hard stop. Only the angular-gap
                # heuristic is advisory in the explicitly supervised lab run.
                if gaps is None or not self.coverage_advisory:
                    return False
                advisory_count[0] += 1
                self.diagnostics['angular_gap_advisories'] = advisory_count[0]
            return True
        for vel in (self.last[:2], np.zeros(2) if measured is None else measured):
            if not safe_velocity(vel):
                self.diagnostics['coverage_flag'] = 'previous_motion_unsafe'
                self.diagnostics.update(rejection, failed_coverage=failed_coverage[:3])
                print(f"PREVIOUS_MOTION_HOLD velocity={vel.round(3).tolist()} gaps={failed_coverage[:1]} braking={rejection['braking_clearance']}",flush=True)
                return self.stop('previous_coverage')
        # A lateral subgoal should not alternate between braking and forward
        # references merely because the next axis has a marginally lower cost.
        lateral_target = axis_ref is not None and abs(axis_ref[1])>0
        preferred_side = 0 if axis_ref is None else axis_ref[1]
        evaluated = [0]
        rejected_coverage = [0]
        def admissible(u):
            if self.axis_only and abs(u[0])>1e-8 and abs(u[1])>1e-8:
                return False
            if self.axis_only:
                if norm(u[:2])<1e-6:
                    return norm(self.last[:2])>1e-6
                # Direction preference is scored by the shooting solver;
                # do not reject otherwise safe fallback directions here.
                if self.escape.mode=='sidestep' and (abs(u[0])>1e-8 or self.escape.side*u[1]<=0):
                    return False
                if measured is not None and ((abs(measured[0])>.025 and abs(u[1])>1e-8) or
                        (abs(measured[1])>.025 and abs(u[0])>1e-8)):
                    return False
            if u[0]<0 or abs(u[1])>.055001 or abs(u[2])>.075001 or norm(u[:2])<1e-6:
                return False
            # A new lower speed cap must be respected, allowing only a rate-limited
            # reduction when the prior command already exceeded it.
            if norm(u[:2]) > max(cap,norm(self.last[:2])- .04)+1e-8:
                return False
            evaluated[0] += 1
            ok = safe_velocity(u[:2]) and safe_velocity(u[:2]*[1.,.7])
            if not ok:
                rejected_coverage[0] += 1
            return ok
        if not replan:
            queued = np.asarray(self.queue)
            angles = DT*(np.cumsum(queued[:,2])-queued[:,2])
            rotated = np.array([rotation(a)@v for a,v in zip(angles,queued[:,:2])])
            weak_rotated = np.array([rotation(a)@(v*[1.,.7]) for a,v in zip(angles,queued[:,:2])])
            nominal = DT*np.cumsum(rotated,axis=0)[None,:,:]
            weak = DT*np.cumsum(weak_rotated,axis=0)[None,:,:]
            clearance = min(path_clearance(tree,nominal).min(),path_clearance(tree,weak).min())
            if (clearance>=D_SAFE+ROBUST_EXTRA and admissible(queued[0])
                    and norm(queued[0,:2])<=cap+1e-8):
                self.reused += 1
                u = self.queue.pop(0)
                self.last = u.copy()
                self.diagnostics.update(reused=True,selected_margin_m=float(clearance-D_SAFE),coverage_flag='advisory' if advisory_count[0] else 'pass',braking_clearance=rejection['braking_clearance'],angular_coverage=rejection['angular_coverage'])
                return u.copy(),'tracking'
            # Do not execute invalidated queued controls. Solve on the current scan.
            self.queue = []
            self.diagnostics['queue_invalidated'] = True
        plan = shoot(tree,target,self.last,-heading,cautious=True,robust=True,speed_limit=cap,
                     admissible=admissible,diagnostics=self.diagnostics,axis_only=self.axis_only,
                     axis_ref=axis_ref,yaw_rate=yaw_rate,
                     direction_admissible=lambda v: safe_velocity(v) and safe_velocity(v*[1.,.7]))
        self.solves += 1
        self.diagnostics.update(rejection)
        self.diagnostics['coverage_rejected'] = rejected_coverage[0]
        self.diagnostics['failed_coverage'] = failed_coverage[:3]
        self.diagnostics['coverage_flag'] = 'rejected' if plan is None and rejection['angular_coverage'] else (('advisory' if advisory_count[0] else 'pass') if plan is not None else 'not_evaluated')
        if plan is None:
            print(f'COVERAGE_OR_INFEASIBLE target={target.round(3).tolist()} diagnostics={self.diagnostics}',flush=True)
            return self.stop('leading_gap' if rejection['angular_coverage'] else ('brake' if rejection['braking_clearance'] else 'infeasible'))
        self.queue = list(plan[:N_C])
        u = self.queue.pop(0)
        ref = np.asarray(self.diagnostics.get('selected_reference',u))[:2]
        if self.axis_only and (norm(u[:2])<1e-8 or abs(u[0]*ref[1]-u[1]*ref[0])>1e-8 or u[:2]@ref<0):
            self.queue = []  # recheck future axis on the next fresh scan
        self.diagnostics['selected_bearing_deg'] = float(np.degrees(np.arctan2(u[1],u[0])))
        self.diagnostics['selected_speed_mps'] = float(norm(u[:2]))
        self.last = u.copy()
        return u.copy(),'tracking'



class AvoidTrial:
    clear_lane = True
    timeout_s = 25.
    def __init__(self,*,automatic=False):
        self.automatic = automatic
        self.cruise = .10
        self.speed_limit = min(self.cruise,DRIVER_LIMIT)
        self.gate = self.started = None
        self.created = time.monotonic()
        self.inputs = Inputs()
        self.reset()

    def configure(self, param):
        self.coverage_advisory = param('lab_coverage_advisory',False)
        self.planner.coverage_advisory = self.coverage_advisory
        self.timeout_s = param('max_time_s',8.)
        self.max_travel = param('max_travel_m',.50)
        self.max_lateral = param('max_lateral_m',.15)
        self.goal_m = param('goal_m',.40)
        if self.timeout_s>8. or self.max_travel>.50 or self.max_lateral>.15 or self.goal_m>.40:
            raise ValueError('lab ablation trial bounds exceeded')
        self.max_attempts = param('max_recovery_attempts',3)
        self.axis_only = param('axis_only',True)
        self.planner.axis_only = self.axis_only
        if not all(np.isfinite(x) and x>0 for x in (self.timeout_s,self.max_travel,self.max_lateral,self.goal_m,self.max_attempts)):
            raise ValueError('invalid configuration')
        self.planner.goal = np.array([self.goal_m,0.])
        self.planner.escape.max_attempts = self.max_attempts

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
        self.violations = 0
        self.hold_since = None
        self.last_measurement = None
        self.last_command = ZERO.copy()
        self.reverse_until = 0.
        self.planner = Detour(self.cruise)
        self.planner.axis_only = getattr(self,"axis_only",True)
        self.planner.coverage_advisory = getattr(self,"coverage_advisory",False)
        self.planner.motors_enabled = getattr(self,'motors_enabled',True)
        self.planner.goal = np.array([getattr(self,'goal_m',1.),0.])
        self.planner.escape.max_attempts = getattr(self,'max_attempts',3)
        if self.gate:
            self.gate.clear()

    def step(self,pose,hits,odom,imu,transform,scan_time):
        now = time.monotonic()
        if self.started is not None and now-self.started>=self.timeout_s:
            raise ValueError('time_limit')
        if self.last is not None and scan_time<=self.last:
            raise ValueError('scan_clock_regression')
        jitter = self.last is not None and scan_time-self.last>.25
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
        if norm(v)>.40 or abs(wz)>.35 or abs(gyro-self.bias)> .65:
            raise ValueError(f'severe_motion speed={norm(v):.4f} odom_yaw={wz:.4f} imu_yaw={gyro:.4f}')
        if self.started is None and (self.cal_start is None or now-self.cal_start<5.):
            if norm(v)>.025 or abs(wz)>.08 or abs(gyro)>.25:
                raise ValueError('not_stationary_during_calibration')
            if self.cal_start is None:
                self.cal_start = now
            if stamp(imu)!=self.last_measurement:
                self.calibration.append(gyro)
                self.last_measurement = stamp(imu)
            return ZERO,'calibrating'
        if self.started is None:
            if len(self.calibration)<20:
                raise ValueError('insufficient_calibration_samples')
            self.bias = float(np.median(self.calibration))
            noise = float(np.std(self.calibration))
            if noise>.08:
                raise ValueError('imu_calibration_noisy')
            self.imu_limit = max(.25,3*noise)
        if self.last_command[0]<-.001:
            self.reverse_until = now+.4
        checks = [('odom_yaw',abs(wz),.08),('imu_yaw',abs(gyro-self.bias),self.imu_limit),
                  ('measured_speed',norm(v),.28),('reverse_speed',max(0.,-v[0]),.085),
                  ('unexpected_reverse',max(0.,-v[0]),.025 if now>self.reverse_until and self.planner.escape.mode not in ('reverse','choose_side') else .085)]
        if self.started is None:
            checks.append(('startup_speed',norm(v),.025))
        bad = [(k,x,t) for k,x,t in checks if x>t]
        measurement = (stamp(odom),stamp(imu))
        if measurement != self.last_measurement:
            self.violations = self.violations+1 if bad else 0
            self.last_measurement = measurement
        if bad:
            detail = ', '.join(f'{k}={x:.4f} limit={t:.4f}' for k,x,t in bad)
            print(f'MOTION_HOLD {self.violations}/3 {detail}',flush=True)
            if self.violations>=3:
                raise ValueError('unexpected_motion '+detail)
        if self.origin is None:
            self.origin = pose.copy()
        if self.started is not None:
            dt = stamp(odom)-self.odom_time
            if dt<0 or dt>.5:
                raise ValueError('odom_interval_unreliable')
            jitter = jitter or dt>.25
            # Integrate bias-corrected gyro using unique sensor timestamps.
            # Raw odometry twist is still command-derived, not wheel feedback.
            gyro_dt = stamp(imu)-self.gyro_time
            if gyro_dt<0 or gyro_dt>.25:
                raise ValueError("imu_interval_unreliable")
            old_heading = self.heading
            self.heading += .5*gyro_dt*(gyro-self.bias+self.prev_gyro)
            # Position and local geometry are yaw-aware; allow modest drift
            # during commissioning, but bound the fixed-axis recovery model.
            if abs(self.heading)>.30:
                raise ValueError(f"heading_drift {self.heading:.4f} rad")
            self.pos += dt*(rotation(.5*(old_heading+self.heading))@v)
            self.path += dt*norm(v)
            if self.path>getattr(self,'max_travel',4.) or abs(self.pos[1])>getattr(self,'max_lateral',1.):
                raise ValueError('travel_limit')
        self.odom_time = stamp(odom)
        self.gyro_time = stamp(imu)
        self.prev_gyro = gyro-self.bias
        if bad or jitter:
            if self.started is None:
                self.good = 0
            self.last_command = ZERO.copy()
            self.planner.stop('hold')
            return ZERO,'hold_motion' if bad else 'hold_jitter'
        u,state = self.planner.step(self.pos,hits,active=self.started is not None,measured=v,scan_time=scan_time,heading=self.heading,gyro_rate=gyro-self.bias)
        recoverable = ('blocked','infeasible','no_translation','brake','leading_gap','previous_coverage','rear_unverified','no_side_clear','side_blocked')
        if state in recoverable:
            if self.started is None:
                self.good = 0
            if self.hold_since is None:
                self.hold_since = now
            self.last_command = ZERO.copy()
            if now-self.hold_since<2.:
                return ZERO,'hold_replan:'+state
            return ZERO,'replan_exhausted:'+state
        if state!='tracking':
            return ZERO,state
        self.hold_since = None
        if self.started is None:
            # Recovery may return tracking with a zero command. It is not a
            # valid startup movement proposal. Require three consecutive ones.
            if norm(u[:2]) < 1e-6:
                self.good = 0
                self.planner.stop('startup_zero_proposal')
                return ZERO,'hold_startup'
            self.good += 1
            if self.good<3 or (self.gate and not self.gate.confirm(time.monotonic())):
                self.planner.stop('waiting')
                return ZERO,'confirming' if self.good<3 else 'ready'
            self.started = now
        self.last_command = u.copy()
        return u,state

def main():
    print('1 m supervised detour | estimated travel only | can reverse and strafe | 25 s maximum',flush=True)
    adapter(trial=AvoidTrial())


def automatic():
    print('Controlled lab angular-gap ablation | onboard relay required | 0.10 m/s cap | stationary calibration',flush=True)
    adapter(trial=AvoidTrial(automatic=True))
