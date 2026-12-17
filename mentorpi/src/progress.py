"""Short trial only. Translation against a fixed starting scan, gyro for yaw."""
import numpy as np
from scipy.spatial import cKDTree
from planner import rotation, norm

class Progress:
    def __init__(self, hits, heading):
        p = hits @ rotation(heading).T
        a,b = np.roll(p,1,0),np.roll(p,-1,0)
        d = b-a
        length = norm(d,axis=1)
        good = (length>.008)&(length<.45)&(norm(a+b-2*p,axis=1)<.06)
        self.points = p[good]
        self.normals = d[good][:,::-1]*[-1,1]/length[good,None]
        self.tree = cKDTree(self.points)
        self.pos = np.zeros(2)
        self.last_offset = None
        self.fit_offset = 0.

    def estimate(self,hits,heading):
        # Only a successful match to the original reference can seed a retry.
        seed=self.last_offset
        self.last_offset=None
        try:
            result=self._fit(hits,heading,0.)
        except ValueError as exc:
            if str(exc)!='scan_overlap':
                raise
            print('OVERLAP initial',self.inliers,'required',self.required,
                  'prior_deg',None if seed is None else round(float(np.degrees(seed)),3),flush=True)
            if seed is None or not .0002<abs(seed)<=np.deg2rad(3.):
                raise
            result=self._fit(hits,heading,seed)
            print('OVERLAP recovered',self.inliers,'required',self.required,flush=True)
        self.last_offset=self.fit_offset
        return result

    def _fit(self,hits,heading,seed):
        self.fit_offset=seed
        if len(self.points)<80:
            raise ValueError('scan_unobservable')
        offset = seed
        pos = self.pos.copy()
        for iteration in range(10):
            q = hits @ rotation(heading+offset).T
            dist,i = self.tree.query(q+pos)
            n = self.normals[i]
            residual = np.sum(n*(self.points[i]-q-pos),axis=1)
            ok = (dist<.12)&(abs(residual)<.065)
            self.inliers=int(ok.sum())
            self.required=max(80,int(np.ceil(len(q)*.35)))
            if self.inliers<self.required:
                raise ValueError('scan_overlap')
            A,r = n[ok],residual[ok]
            w = np.minimum(1.,.012/np.maximum(abs(r),1e-9))
            H = A.T@(w[:,None]*A)
            if np.linalg.eigvalsh(H)[0]<.07*len(A):
                raise ValueError('scan_unobservable')
            # Estimate a diagnostic scan/gyro offset for this fit only.
            # The IMU still supplies the heading, turn target and all yaw stops.
            jac=q[ok,0]*A[:,1]-q[ok,1]*A[:,0]
            B=np.column_stack((A,jac))
            D=B.T@(w[:,None]*B)
            D[2,2]+=1.
            rhs=B.T@(w*r)
            rhs[2]-=offset
            delta=np.linalg.solve(D,rhs)
            offset+=delta[2]
            self.fit_offset=offset
            pos += delta[:2]
            if not np.isfinite(delta).all():
                raise ValueError('scan_nonfinite')
            if norm(delta)<.0002 or (iteration>=5 and norm(delta)<=.003):
                break
        update,shift,median=norm(delta),norm(pos-self.pos),np.median(abs(r))
        if not np.isfinite([update,shift,median]).all():
            raise ValueError('scan_nonfinite')
        failed=[name for name,x,limit in (('update',update,.003),('shift',shift,.055),
                                          ('residual',median,.020))
                if not np.isfinite(x) or x>limit]
        if failed or update>.002 or median>.015 or shift>.04:
            print('SCAN_FIT',','.join(failed) or 'near_limit','iterations',iteration+1,
                  'update',round(float(update),6),'shift_mm',round(float(1000*shift),2),
                  'median_mm',round(float(1000*median),2),'inliers',int(ok.sum()),flush=True)
        if failed:
            raise ValueError('scan_inconsistent')
        self.pos = pos
        return pos.copy()
