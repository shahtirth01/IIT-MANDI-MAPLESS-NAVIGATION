"""Replay the supplied image-derived height fields with the frozen navigation loop."""
import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.ndimage import map_coordinates,distance_transform_edt
from threadpoolctl import threadpool_limits
from iit_mandi_navigation import Config, MiniArena, ARENA_SCALE, ARENA_KL, simulate

class ImageTerrain(MiniArena):
    def __init__(self, number, config):
        self.number=number
        with np.load(Path(__file__).with_name("image_suite")/"terrain.npz") as data:
            self.z=data["z"][number-11]
            self.start,self.goal=data["endpoints"][number-11]
            self.name=str(data["names"][number-11])
        self.dx=2/(len(self.z)-1)
        dy,dx=np.gradient(self.z,self.dx)
        supported=np.hypot(dx,dy)<=np.tan(min(config.pitch_max,config.roll_max))
        supported[[0,-1],:]=False
        supported[:,[0,-1]]=False
        self.distance=distance_transform_edt(supported)*self.dx

    def sample(self,values,x,y,outside):
        x,y=np.broadcast_arrays(x,y)
        coords=np.array([y.ravel(),x.ravel()])/self.dx
        return map_coordinates(values,coords,order=1,mode="constant",cval=outside).reshape(x.shape)

    def height(self,x,y):
        return self.sample(self.z,x,y,-np.inf)

    def clearance(self,xy):
        # Offline geometric proxy: half-cell diagonal reserve around steep grid nodes.
        return self.sample(self.distance,xy[:,0],xy[:,1],0.)-np.sqrt(2)*self.dx

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--map",type=int,choices=range(11,21),required=True)
    p.add_argument("--seed",type=int,required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--heading-aware", action="store_true")
    p.add_argument("--scan-sectors",type=int,choices=(1,4),default=1)
    a=p.parse_args()
    c=replace(Config(),recovery=True,kl_threshold=ARENA_KL,heading_aware=a.heading_aware,scan_sectors=a.scan_sectors)
    arena=ImageTerrain(a.map,c)
    heading=np.arctan2(*(arena.goal-arena.start)[::-1])
    with threadpool_limits(limits=1):
        summary,rows=simulate(arena,"adaptive",a.seed,500,arena.goal*ARENA_SCALE,c,np.r_[arena.start*ARENA_SCALE,heading])
    summary.update(heading_aware=c.heading_aware,scan_sectors=c.scan_sectors,name=arena.name,scene=f"image-{a.map}",sensor_seed=a.seed,start=arena.start.tolist(),goal=arena.goal.tolist())
    summary["slope_mask_clearance_proxy_m"]=summary.pop("footprint_clearance_lower_bound_m")
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/"summary.json").write_text(json.dumps(summary,indent=2))
    with (a.output/"trace.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    print(a.map,a.seed,summary["status"],flush=True)
