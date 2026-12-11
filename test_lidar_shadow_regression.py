"""Synthetic regression cases for the LiDAR shadow planner; not hardware certification."""
import numpy as np
from mentorpi_lidar_shadow import propose

def test_cases():
    a=np.linspace(0,2*np.pi,503,endpoint=False)
    def run(r,d):
        return propose(r,a,.05,12.,np.eye(3),np.array([-.012,0.,.163]),0.,d)
    r=np.full(503,3.)
    cases=[('clear',r.copy(),.5,'forward_candidate')]
    r[0]=0.; cases.append(('isolated gap',r.copy(),.5,'forward_candidate'))
    r[0]=.3; cases.append(('sudden obstacle',r.copy(),.5,None))
    r[0]=.15; cases.append(('near obstacle',r.copy(),.5,'pose_blocked'))
    r[:]=3.; r[:20]=0.; r[-20:]=0.; cases.append(('blind sector',r.copy(),.5,None))
    r[:]=0.; cases.append(('sensor failure',r.copy(),.5,'insufficient_scan'))
    r[:]=3.; cases.append(('goal',r.copy(),.02,'goal'))
    for name,scan,d,expected in cases:
        v,w,event=run(scan,d)
        assert event==expected if expected else v==0, (name,v,w,event)
        print(name, v,w,event)
if __name__=='__main__': test_cases()
