"""Conservative projections of unobserved wedges against a moving rectangle."""
import numpy as np
from planner import unit
from escape import LIDAR_ORIGIN, BODY_HALF, MIN_FEATURE


class Visibility:
    def __init__(self,hits):
        rays=hits-LIDAR_ORIGIN
        angles=np.sort(np.arctan2(rays[:,1],rays[:,0]))
        widths=np.diff(np.r_[angles,angles[0]+2*np.pi])
        self.max_gap=float(widths.max())
        mid=angles[widths.argmax()]+.5*self.max_gap
        self.gap_bearing=float(np.degrees(np.arctan2(np.sin(mid),np.cos(mid))))
        # A circle hidden between adjacent rays has a centre beyond
        # this bisector projection. Also test separation across the wedge.
        idx=widths>MIN_FEATURE/2.5
        self.axes=unit(angles[idx]+.5*widths[idx])
        self.edge=.5*MIN_FEATURE/np.sin(.5*np.minimum(np.pi,widths[idx]))
        self.edge+=self.axes@LIDAR_ORIGIN

        half=.5*widths[idx]
        cutoff=np.deg2rad(60.)
        self.slope=np.where(half<cutoff,np.tan(np.minimum(half,cutoff)),np.inf)
        self.perp=np.stack((-self.axes[:,1],self.axes[:,0]),axis=1)
        self.lateral_origin=self.perp@LIDAR_ORIGIN
        self.origin=self.axes@LIDAR_ORIGIN

    def check(self,xy,yaw,extra=0.,rotation_pad=0.,end=None):
        # Leading rectangular support along each gap bisector. Bound
        # inter-sample motion, plus feature radius and 25 mm uncertainty.
        if not len(self.axes):
            return np.ones(xy.shape[:-1],bool)
        angles=np.arctan2(self.axes[:,1],self.axes[:,0])-np.asarray(yaw)[...,None]
        c,s=abs(np.cos(angles)),abs(np.sin(angles))
        radius=np.hypot(*BODY_HALF)
        rot=np.asarray(rotation_pad)[...,None]
        extent=np.minimum(radius,BODY_HALF[0]*c+BODY_HALF[1]*s+rot)
        side=np.minimum(radius,BODY_HALF[0]*s+BODY_HALF[1]*c+rot)
        pad=.025+MIN_FEATURE/2+np.asarray(extra)[...,None]
        along=xy@self.axes.T+extent+pad
        lateral=xy@self.perp.T-self.lateral_origin
        distance=abs(lateral)
        if end is not None:
            # Enclose the whole braking translation, including interior
            # crossings where the endpoints clear opposite wedge faces.
            along=np.maximum(along,end@self.axes.T+extent+pad)
            other=end@self.perp.T-self.lateral_origin
            distance=np.where(lateral*other<=0.,0.,np.minimum(distance,abs(other)))
        across=distance-side-pad
        with np.errstate(invalid='ignore'):
            reach=np.maximum(along-self.origin,0.)*self.slope
        return np.all((along<self.edge)|(across>reach),axis=-1)

    def segment(self,points):
        # Endpoint filter for candidate targets only. NMPC checks actual motion.
        # Straight connections use the exact support at fixed heading.
        theta=np.arctan2(points[:,1],points[:,0])
        pad=np.where(abs(theta)>.01,.051,.002)
        return self.check(points,0.,pad)&self.check(np.zeros_like(points),0.,pad)
