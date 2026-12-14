"""Bounded straight commissioning trial. No turns, reverse or distance claims."""
import time
import numpy as np
from corridor import CorridorPlanner
from planner import ZERO, norm, rotation
from robot import matrix, main as adapter


class ClearLanePlanner(CorridorPlanner):
    """For an independently inspected, empty, supervised 30 cm lane only."""
    def coverage_gaps(self,hits):
        mid,width = super().coverage_gaps(hits)
        mask = width>np.deg2rad(7.)
        return mid[mask],width[mask]


class Trial:
    def __init__(self, *, clear_lane=False):
        self.gate = None
        self.clear_lane = clear_lane
        self.timeout_s = 10.0 if clear_lane else 4.0
        self.reset()
        self.created = time.monotonic()
        self.started = None

    lane_planner = ClearLanePlanner

    def reset(self):
        if self.gate is not None:
            self.gate.clear()
        self.good = 0
        self.last = None
        self.origin = None
        self.planner = self.lane_planner() if self.clear_lane else CorridorPlanner()

    def step(self, pose, hits, odom, imu, transform, stamp):
        now = time.monotonic()
        if self.started is not None and now-self.started>=self.timeout_s:
            raise ValueError('time_limit')
        if self.last is not None and not 0<stamp-self.last<=.18:
            raise ValueError('scan_interval')
        self.last = stamp
        if (odom.header.frame_id!='odom' or imu.header.frame_id!='imu_link'
                or not np.allclose(matrix(transform.rotation),np.eye(3),atol=.001)
                or not np.allclose([transform.translation.x,transform.translation.y],[-.012,0],atol=.001)):
            raise ValueError('mount_or_frames')
        t = odom.twist.twist
        v = np.array([t.linear.x,t.linear.y,t.angular.z])
        if (not np.isfinite(np.r_[pose,v,imu.angular_velocity.z]).all()
                or abs(imu.angular_velocity.z)>.12 or abs(v[1])>.000001
                or abs(v[2])>.000001 or not -.000001<=v[0]<=.100001
                or (self.started is None and norm(v)>.000001)):
            raise ValueError('unexpected_motion')
        if self.origin is None:
            self.origin = pose.copy()
        delta = (pose[:2]-self.origin[:2]) @ rotation(self.origin[2])
        if not -.005<=delta[0]<=.31 or abs(delta[1])>.005 or abs(pose[2]-self.origin[2])>.001:
            raise ValueError('unexpected_pose')
        # Require a clear tube beyond the complete remaining straight segment.
        end = .30-delta[0]+.08
        closest = np.clip(hits[:,0],0,end)
        if np.hypot(hits[:,0]-closest,hits[:,1]).min()<.27:
            raise ValueError('corridor_obstacle')
        goal = self.origin[:2]+rotation(self.origin[2])@np.array([.30,0.])
        details = {}
        u,status = self.planner.step(pose,goal,hits,self.origin[2],measured=v,diagnostics=details)
        if 'blocking' in details:
            b = details['blocking']
            print('BLOCKED | center_deg',b['center_deg'],'width_deg',b['width_deg'],
                  'proposal_deg',b['bearing_deg'],flush=True)
        if status!='tracking':
            return ZERO,status
        if u[0]<=0 or np.max(np.abs(u[1:]))>1e-7:
            raise ValueError('not_straight')
        self.good += 1
        if self.good<3:
            self.planner.stop('confirming')
            return ZERO,'confirming'
        if self.started is None:
            if self.gate is not None and not self.gate.confirm(time.monotonic()):
                # Waiting at rest is not movement or lack of progress.
                self.planner.stop('ready')
                self.planner.idle = 0
                return ZERO,'ready'
            self.started = now
        return np.array([u[0],0.,0.]),status


def main():
    adapter(trial=Trial())


def supervised_lane():
    print('Straight trial only | 7 deg | 0.30 m target | 0.10 m/s cap | 10 s timeout',flush=True)
    adapter(trial=Trial(clear_lane=True))


class EmptyLanePlanner(CorridorPlanner):
    """Operator-inspected straight lane only. Unknown sectors are unverified."""
    enforce_angular_coverage = False


class EmptyLaneTrial(Trial):
    lane_planner = EmptyLanePlanner

    def __init__(self):
        super().__init__(clear_lane=True)


def empty_lane():
    print('EMPTY LANE ONLY | angular gap check OFF | inspect entire lane before START',
          flush=True)
    adapter(trial=EmptyLaneTrial())
