import sys,numpy as np
sys.path.insert(0,'MentorPiAlign.pyz')
from progress import Progress
from planner import rotation, unit
def run(seed,offset):
    rng=np.random.default_rng(seed)
    def scan(x,y,h):
        a=np.arange(502)*2*np.pi/502+h
        rays=unit(a)
        origin=np.array([x,y])+rotation(h)@[-.012,0.]
        with np.errstate(divide='ignore'):
            d=np.min((np.where(rays>=0,[7.,6.],[-5.,-5.])-origin)/rays,axis=1)
            lo=([.55,-.1]-origin)/rays
            hi=([.75,.1]-origin)/rays
        entry=np.minimum(lo,hi).max(1)
        end=np.maximum(lo,hi).min(1)
        d=np.where((entry<=end)&(entry>0),np.minimum(entry,d),d)
        d+=rng.normal(0,.002,len(d))
        return (unit(a-h)*d[:,None]+[-.012,0.])[rng.random(len(a))>.05]
    p=Progress(scan(0,0,0),0)
    for i in range(1,51):
        t=i/50
        h=.613*t
        try:pos=p.estimate(scan(.408*t,.37*t,h),h+np.deg2rad(offset*t))
        except ValueError as e:return str(e),i
    return 'ok',round(np.linalg.norm(pos-[.408,.37])*1000,2)
if __name__=='__main__':
 for offset in [0,1.,1.5,2.,2.5]:
    results=[run(i,offset) for i in range(3)]
    assert all(status=="ok" and error<10 for status,error in results),results
    print(offset,results,flush=True)
