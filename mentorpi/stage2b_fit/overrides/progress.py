"""Short trial only. Translation against a fixed starting scan, gyro for yaw."""
import numpy as np
from scipy.spatial import cKDTree
from planner import rotation, norm

class Progress:
    @staticmethod
    def reference(p, stable=None):
        a,b = np.roll(p,1,0),np.roll(p,-1,0)
        d = b-a
        length = norm(d,axis=1)
        good = (length>.008)&(length<.45)&(norm(a+b-2*p,axis=1)<.06)
        if stable is not None:
            good &= stable
        points = p[good]
        normals = d[good][:,::-1]*[-1,1]/length[good,None]
        return points,normals,cKDTree(points)

    def __init__(self, hits, heading):
        p=hits@rotation(heading).T
        self.points,self.normals,self.tree=self.reference(p)
        self.pos=np.zeros(2)
        self.last_offset=None
        self.fit_offset=0.
        self.failed_gates=()
        self.keyframe=None
        self.keyframe_age=0
        self.keyframe_pos=None
        self.prior_anchored_cloud=None
        self.keyframe_uses=0
        self.reference_mode='initial'

    def _original(self,hits,heading,seed):
        try:
            return self._fit(hits,heading,0.)
        except ValueError as exc:
            overlap=str(exc)=='scan_overlap'
            convergence=str(exc)=='scan_inconsistent' and self.failed_gates==('update',)
            if not (overlap or convergence):
                raise
            if overlap:
                print('OVERLAP initial',self.inliers,'required',self.required,
                      'prior_deg',None if seed is None else round(float(np.degrees(seed)),3),flush=True)
            if seed is None or not .0002<abs(seed)<=np.deg2rad(3.):
                raise
            result=self._fit(hits,heading,seed)
            print('OVERLAP recovered' if overlap else 'SCAN_FIT warm recovered',
                  self.inliers,'required',self.required,flush=True)
            return result

    def estimate(self,hits,heading):
        # A recent keyframe can bridge an occluded original reference, but
        # it is never renewed from its own estimates. No rolling dead reckoning.
        seed=self.last_offset
        self.last_offset=None
        self.failed_gates=()
        self.keyframe_age+=1
        before=self.pos.copy()
        try:
            result=self._original(hits,heading,seed)
        except ValueError as exc:
            if (str(exc) not in ('scan_overlap','scan_unobservable') or self.keyframe is None
                    or self.keyframe_age>80 or norm(before-self.keyframe_pos)>.24):
                raise
            original=self.points,self.normals,self.tree
            self.points,self.normals,self.tree=self.keyframe
            try:
                result=self._fit(hits,heading,0. if seed is None else float(np.clip(seed,-.05236,.05236)))
                if norm(result-self.keyframe_pos)>.24 or (seed is not None and abs(self.fit_offset-seed)>.035):
                    raise ValueError('scan_anchor_limit')
            except ValueError:
                self.pos=before
                raise exc
            finally:
                self.points,self.normals,self.tree=original
            self.reference_mode='anchored_keyframe'
            self.keyframe_uses+=1
            print('SCAN_ANCHORED_KEYFRAME age_frames',self.keyframe_age,'distance_mm',
                  round(1000*norm(result-self.keyframe_pos),1),flush=True)
        else:
            # Use points persistent across consecutive original-reference
            # matches or consistent with original fixed structure. A recent
            # observation alone cannot establish free-space or localization.
            self.reference_mode='initial'
            world=hits@rotation(heading+self.fit_offset).T+result
            if self.prior_anchored_cloud is not None and (self.keyframe is None
                    or self.keyframe_age>=4 or norm(result-self.keyframe_pos)>.06):
                stable=(self.prior_anchored_cloud.query(world)[0]<=.06)|(self.tree.query(world)[0]<=.06)
                candidate=self.reference(world,stable)
                if len(candidate[0])>=80:
                    self.keyframe=candidate
                    self.keyframe_age=0
                    self.keyframe_pos=result.copy()
            self.prior_anchored_cloud=cKDTree(world)
        self.last_offset=self.fit_offset
        return result

    def _fit(self,hits,heading,seed):
        self.failed_gates=()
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
        self.failed_gates=tuple(failed)
        if failed or update>.002 or median>.015 or shift>.04:
            print('SCAN_FIT',','.join(failed) or 'near_limit','iterations',iteration+1,
                  'update',round(float(update),6),'shift_mm',round(float(1000*shift),2),
                  'median_mm',round(float(1000*median),2),'inliers',int(ok.sum()),flush=True)
        if failed:
            raise ValueError('scan_inconsistent')
        self.pos = pos
        return pos.copy()
