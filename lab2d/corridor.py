"""Conservative directional coverage for planar translation with fixed mounting."""
import numpy as np
from planner import Planner, norm, LIMIT, ZERO
from replay_scans import OFFSET, gaps


def blocking_gaps(mid, widths, velocity):
    # For a translating disk the newly swept area is on its leading side.
    # Include parallax and an additional five degrees for heading uncertainty.
    if not len(mid):
        return np.zeros(len(mid),dtype=bool)
    if abs(velocity[2])>1e-8:
        return np.ones(len(mid),dtype=bool)
    if norm(velocity[:2])<1e-8:
        return np.zeros(len(mid),dtype=bool)
    bearing = np.arctan2(velocity[1],velocity[0])
    separation = np.abs(np.arctan2(np.sin(mid-bearing),np.cos(mid-bearing)))
    margin = np.arcsin((norm(OFFSET)+.002)/LIMIT)+np.deg2rad(5)
    return ~(separation>np.pi/2+widths/2+margin)


def covered(mid, widths, velocity):
    return not blocking_gaps(mid,widths,velocity).any()


class CorridorPlanner(Planner):
    """Every proposal, including stored controls, is checked before release."""
    enforce_angular_coverage = True

    def coverage_gaps(self,hits):
        return gaps(hits,OFFSET)

    def step(self, pose, goal, hits, yaw_ref=0., measured=None, diagnostics=None):
        if (len(hits)<120 or not np.isfinite(hits).all()
                or not np.isfinite(np.r_[pose,goal,yaw_ref]).all()):
            return self.stop('invalid')
        if norm(hits,axis=1).min()<LIMIT:
            return self.stop('proximity')
        if self.enforce_angular_coverage:
            mid,widths = self.coverage_gaps(hits)
        if measured is not None and not np.isfinite(measured).all():
            return self.stop('invalid_twist')
        if self.enforce_angular_coverage and len(mid):
            if not covered(mid,widths,self.last):
                return self.stop('previous_coverage')
            if measured is not None and not covered(mid,widths,measured):
                return self.stop('motion_coverage')
            # Do not initiate a turn when any sector is unobserved.
            yaw_ref = pose[2]
        cmd,state = self._propose(pose,goal,hits,yaw_ref)
        if state=='tracking':
            if cmd[0]<-1e-8:
                return self.stop('reverse_disabled')
            if not self.enforce_angular_coverage:
                return cmd,state
            blocked = blocking_gaps(mid,widths,cmd)
            if blocked.any():
                if diagnostics is not None:
                    j = np.argmax(widths*blocked)
                    diagnostics['blocking'] = dict(
                        bearing_deg=round(float(np.degrees(np.arctan2(cmd[1],cmd[0]))),1),
                        yaw_rad_s=float(cmd[2]),
                        center_deg=round(float((np.degrees(mid[j])+180)%360-180),1),
                        width_deg=round(float(np.degrees(widths[j])),2))
                return self.stop('leading_gap')
        return cmd,state
