"""One supervised open-floor motor diagnostic. No route planning."""
import numpy as np

from nmpc import feasible
from lab_limits import MAX_TURN_RATE

class Arc:
    def __init__(self):
        pulse = [min(MAX_TURN_RATE,.05*i) for i in range(1,11)] + [min(MAX_TURN_RATE,.05*i) for i in range(9,-1,-1)]
        self.sequence = [(v,0.) for v in (.04,.08,.10,.10,.10,.08)]
        self.sequence += [(.05,s*w) for s in (-1,1) for w in pulse]
        self.sequence += [(v,0.) for v in (.08,.10,.06,.02)]
        self.i=0
        self.right=None
        self.ramping=False

    def command(self,p,pos,heading,tree,vis,t,active):
        i=self.i
        if p.motors_enabled:
            if abs(heading)>.79 or np.linalg.norm(pos)>.65:
                return p.stop('arc_envelope')
            if i==26:
                self.right=heading
                if heading>-.12 or pos[0]<.07:
                    return p.stop('right_unverified')
            if i==46 and (heading-self.right<.12 or abs(heading)>.20):
                return p.stop('left_unverified')
        if i>=len(self.sequence):
            if p.motors_enabled and (pos[0]<.20 or abs(heading)>.20):
                return p.stop('arc_unverified')
            return p.stop('arc_complete' if p.motors_enabled else 'dry_complete')
        v,w=self.sequence[i]
        if self.ramping:
            v1=min(v,p.last[0]+.04)
            w1=float(np.clip(w,p.last[2]-.05,p.last[2]+.05))
            self.ramping=abs(v1-v)>1e-8 or abs(w1-w)>1e-8
            v,w=v1,w1
        if tree.query([0.,0.])[0]<.50:
            return p.stop('arc_clearance')
        if not feasible(tree,vis,np.array([[[v,w]]]),heading,pos[1],np.array([.5,0.]))[0][0]:
            return p.stop('arc_sweep')
        if active and not self.ramping:
            self.i+=1
        p.diagnostics['control']='arc_'+str(i)
        return p.dispatch(v,w,vis.max_gap,tree.data,t,heading,tree,p.diagnostics)
