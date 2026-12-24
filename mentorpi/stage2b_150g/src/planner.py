"""Stage 2 shared controller. SI, body x forward, y left. No world geometry."""
import numpy as np
from scipy.linalg import cho_solve, solve_triangular
from threadpoolctl import threadpool_limits

from lab_limits import MAX_FORWARD

# Measured 21.2 x 17.1 cm chassis, enclosing circle for arbitrary yaw.
# Keep a 15 mm additional shape allowance and the inherited uncertainty padding.
DT, RADIUS, BUFFER, SPEED = .1, float(np.hypot(.212,.171)/2), .015, MAX_FORWARD
# Additional space for range noise, swept sampling and tracking lag.
D_SAFE = RADIUS + BUFFER + .026
LIMIT = D_SAFE  # compatibility for adapter and recovery
R_OC, N_P, N_C = 2., 15, 3
ROBUST_EXTRA = .010  # retained pending stopping/slip measurements
# Base-frame range may include the mounting offset; raw scan bounds are checked in robot.cloud.
MAX_BASE_RANGE = 12.16
ZERO = np.zeros(3)
norm = np.linalg.norm


def unit(a):
    return np.stack((np.cos(a), np.sin(a)), axis=-1)


def rotation(yaw):
    c, s = unit(yaw)
    return np.array([[c, -s], [s, c]])


def kernel(x, z):
    return np.exp(-np.maximum(0., 1 - x @ z.T) / .15**2)


class AVSGP:
    """Whitened inducing variables, Gaussian likelihood, discounted data terms."""
    def __init__(self):
        self.z = unit(np.arange(48)*np.pi/24)
        self.eye = np.eye(len(self.z))
        self.L = np.linalg.cholesky(kernel(self.z, self.z)+1e-6*self.eye)
        self.A = np.zeros_like(self.eye)
        self.b = np.zeros(len(self.z))
        self.updates = self.age = 0
        self.threshold = 1.5
        self.replacements = 0
        self.kl = None  # No KL measurement before the first GP update.
        self.noise = .045**2
        self.last_update_time = None
        self.last_observation_time = None

    def features(self, x):
        return solve_triangular(self.L, kernel(x, self.z).T, lower=True).T

    def predict(self, H):
        var = 1 + np.sum((H @ self.cov-H)*H, axis=1)
        return H @ self.mean, np.maximum(var, 0.)

    def relocate(self, beams, residual):
        """Move one redundant inducing ray to a novel bearing.
        Transport q via the GP conditional before adding the new likelihood.
        """
        angles = np.arctan2(self.z[:,1], self.z[:,0])
        order = np.argsort(angles)
        arcs = np.diff(np.r_[angles[order], angles[order[0]]+2*np.pi])
        j = order[np.argmin(arcs+np.roll(arcs,1))]
        separation = 1-(beams @ self.z.T).max(axis=1)
        i = np.argmax(separation * np.minimum(abs(residual),1.))
        if separation[i]<.0008 or abs(residual[i])<.10:
            return False
        new = self.z.copy()
        new[j] = beams[i]
        L = np.linalg.cholesky(kernel(new,new)+1e-6*self.eye)
        T = solve_triangular(L,self.features(new),lower=True)
        cov = self.eye + T@(self.cov-self.eye)@T.T
        precision = cho_solve((np.linalg.cholesky(cov),True),self.eye)
        self.A = precision-self.eye
        self.b = precision@(T@self.mean)
        self.z,self.L = new,L
        self.replacements += 1
        return True

    def observe(self, beams, ranges, scan_time=None, *, force=False):
        beams, ranges = np.asarray(beams, float), np.asarray(ranges, float)
        valid = (np.isfinite(beams).all(axis=1) & np.isfinite(ranges)
                 & (ranges > 0) & (ranges <= MAX_BASE_RANGE)
                 & (norm(beams, axis=1) > 1e-12))
        self.invalid_count = int((~valid).sum())
        self.kl = None
        if not valid.any():
            return False
        beams, ranges = beams[valid], ranges[valid]
        beams = beams / norm(beams, axis=1)[:,None]
        H = self.features(beams)
        y = R_OC - np.minimum(ranges, R_OC)
        if scan_time is not None:
            scan_time = float(scan_time)
            if not np.isfinite(scan_time) or (self.last_observation_time is not None and scan_time <= self.last_observation_time):
                raise ValueError("GP scan time regression")
            self.last_observation_time = scan_time
        self.age += 1
        self.kl = None
        self.local_kl = None
        self.update_reason = "initial"
        if self.updates:
            mu, var = self.predict(H)
            v = var+self.noise
            beam_kl = .5*(np.log(v/self.noise)+(self.noise+(y-mu)**2)/v-1)
            self.kl = float(np.mean(beam_kl))
            # An independently verified geometry event may force a refresh.
            # A coherent 12-degree residual catches local changes diluted by
            # the scan mean. Disabled during stationary (infinite threshold)
            # calibration to preserve the frozen calibration procedure.
            order = np.argsort(np.arctan2(beams[:,1],beams[:,0]))
            theta = np.arctan2(beams[order,1],beams[order,0])
            sector = np.floor((theta+np.pi)/np.deg2rad(12.)).astype(int)%30
            counts = np.bincount(sector,minlength=30)
            sums = np.bincount(sector,weights=beam_kl[order],minlength=30)
            residual = np.bincount(sector,weights=(y-mu)[order],minlength=30)
            avg = sums/np.maximum(counts,1)
            coherent = abs(residual)/np.maximum(counts,1) >= .20
            qualified=(counts>=8)&coherent
            self.local_kl=float(np.max(avg[qualified])) if qualified.any() else 0.
            local=bool(np.isfinite(self.threshold) and self.local_kl>max(3.,self.threshold))
            self.update_reason = ('geometry' if force else 'global_kl' if self.kl>self.threshold
                                  else 'local_kl' if local else 'unchanged')
            if not force and self.kl <= self.threshold and not local:
                return False
            if self.relocate(beams,y-mu):
                H = self.features(beams)
        elapsed_ticks = self.age if scan_time is None or self.last_update_time is None else (scan_time-self.last_update_time)/DT
        decay = .35**elapsed_ticks
        self.A = decay*self.A + H.T @ H/self.noise
        self.b = decay*self.b + H.T @ y/self.noise
        L = np.linalg.cholesky(self.eye+self.A)
        self.cov = cho_solve((L, True), self.eye)
        self.mean = self.cov @ self.b
        self.age = 0
        self.last_update_time = scan_time
        self.updates += 1
        return True


def segment_clearance(tree, starts, ends, cap=1.4):
    """Exact point-to-segment clearance, batched; includes segment start."""
    starts, ends = np.broadcast_arrays(np.asarray(starts,float),np.asarray(ends,float))
    shape = starts.shape[:-1]
    starts, ends = starts.reshape(-1,2), ends.reshape(-1,2)
    # Keep all points that might beat a 1.4 m lower bound. Values above 1.4 m
    # are irrelevant to hard safety and are conservatively capped for scoring.
    reach = max(norm(starts,axis=1).max(), norm(ends,axis=1).max())
    cloud = tree.data[norm(tree.data,axis=1)<=reach+cap]
    if len(cloud)>1000:
        cloud = np.unique(cloud,axis=0)
    result = np.full(len(starts),cap)
    if len(cloud):
        for lo in range(0,len(starts),128):
            st, en = starts[lo:lo+128], ends[lo:lo+128]
            delta = en-st
            # Squared distance using dot products, without a large 3-D tensor.
            delta2 = np.sum(delta*delta,axis=1)[:,None]
            radial2 = np.sum(cloud*cloud,axis=1)[None,:]+np.sum(st*st,axis=1)[:,None]-2*(st@cloud.T)
            proj = delta@cloud.T-np.sum(st*delta,axis=1)[:,None]
            t = np.clip(proj/np.maximum(delta2,1e-24),0.,1.)
            dist2 = (radial2+t*(t*delta2-2*proj)).min(axis=1)
            result[lo:lo+len(st)] = np.minimum(cap,np.sqrt(np.maximum(0.,dist2)))
    return result.reshape(shape)
