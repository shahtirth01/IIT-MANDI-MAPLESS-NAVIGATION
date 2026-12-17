"""Digitize the supplied atlas in its original 2048 x 901 pixel coordinates."""
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.interpolate import LinearNDInterpolator
from scipy.ndimage import binary_dilation, gaussian_filter
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
NAMES = ["Meandering river","Escarpment plateau","Winding valley","Narrow canyon","Braided delta",
         "Caldera sinkhole","Eroded badlands","Boulder scree","Terraced ledges","Ridge & gorge"]
# Pixel centres of the cyan circles and yellow stars, in panel order.
MARKERS = [(112,369,319,185),(693,372,566,236),(861,336,1078,202),(1235,182,1456,236),
           (1627,162,1827,377),(117,782,325,632),(705,638,482,735),(855,791,1072,578),
           (1461,798,1248,578),(1616,650,1779,791)]
if __name__ == "__main__":
    img=np.asarray(Image.open(ROOT/"source.webp").convert("RGB"),float)
    assert img.shape==(901,2048,3)
    bar=np.median(img[127:811,1911:1935],axis=1)
    # Median colour per each contiguous plateau in the stepped reference bar.
    changes=np.flatnonzero(np.linalg.norm(np.diff(bar,axis=0),axis=1)>8)+1
    edges=np.r_[0,changes,len(bar)]
    bands=[(np.median(bar[i:j],axis=0), (811-(127+(i+j-1)/2))*.25/659-.1)
           for i,j in zip(edges,edges[1:]) if j-i>=7]
    palette=cKDTree([col for col,_ in bands]); levels=np.array([z for _,z in bands])
    maps=[]; endpoints=[]
    for k,(sx,sy,gx,gy) in enumerate(MARKERS):
        l,r=[(65,367),(442,744),(819,1121),(1195,1497),(1572,1874)][k%5]
        t,b=(119,420) if k<5 else (535,837)
        # Exclude black frame, sampling remaining pixels on a regular 2 m grid.
        xx=np.linspace(l+2,r-2,201); yy=np.linspace(b-2,t+2,201)
        x,y=np.meshgrid(xx,yy); rgb=img[np.rint(y).astype(int),np.rint(x).astype(int)]
        _,ix=palette.query(rgb); z=levels[ix]
        hole=((x-sx)**2+(y-sy)**2<10**2)|((x-gx)**2+(y-gy)**2<14**2)
        rim=binary_dilation(hole,iterations=2)&~hole
        z[hole]=LinearNDInterpolator(np.c_[x[rim],y[rim]],z[rim])(x[hole],y[hole])
        z=gaussian_filter(z,1.,mode="nearest")
        assert np.isfinite(z).all()
        maps.append(z);endpoints.append([[(sx-l)*2/(r-l),(b-sy)*2/(b-t)],[(gx-l)*2/(r-l),(b-gy)*2/(b-t)]])
    np.savez_compressed(ROOT/"terrain.npz",z=maps,endpoints=endpoints,names=NAMES)
    print(len(bands),"height bands;",np.min(maps),np.max(maps))
