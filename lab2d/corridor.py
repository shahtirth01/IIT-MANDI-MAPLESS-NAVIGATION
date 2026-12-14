"""Conservative directional coverage for planar translation with fixed mounting."""
import numpy as np
from planner import Planner, norm, LIMIT, ZERO
from replay_scans import OFFSET, gaps


def covered(mid, widths, velocity):
    # For a translating disk the newly swept area is on its leading side.
    # Include parallax and an additional five degrees for heading uncertainty.
    if not len(mid):
        return True
    if abs(velocity[2])>1e-8:
        return False
    if norm(velocity[:2])<1e-8:
        return True
    bearing = np.arctan2(velocity[1],velocity[0])
    separation = np.abs(np.arctan2(np.sin(mid-bearing),np.cos(mid-bearing)))
    margin = np.arcsin((norm(OFFSET)+.002)/LIMIT)+np.deg2rad(5)
    return bool(np.all(separation>np.pi/2+widths/2+margin))


class CorridorPlanner(Planner):
    """Every proposal, including stored controls, is checked before release."""
    def step(self, pose, goal, hits, yaw_ref=0., measured=None):
        if (len(hits)<120 or not np.isfinite(hits).all()
                or not np.isfinite(np.r_[pose,goal,yaw_ref]).all()):
            return self.stop('invalid')
        if norm(hits,axis=1).min()<LIMIT:
            return self.stop('proximity')
        mid,widths = gaps(hits,OFFSET)
        if measured is not None and not np.isfinite(measured).all():
            return self.stop('invalid_twist')
        if len(mid):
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
            if not covered(mid,widths,cmd):
                return self.stop('leading_gap')
        return cmd,state
