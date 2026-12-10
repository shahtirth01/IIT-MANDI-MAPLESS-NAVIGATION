"""Summarize a completed 30-run image suite and render the trajectories."""
import csv
import json
import sys
import zipfile
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import gaussian_filter, label, distance_transform_edt
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from image_terrain import Config,ImageTerrain,ARENA_SCALE

out=Path(__file__).resolve().parent
src=Path(sys.argv[1])
rows=[]
fig,axes=plt.subplots(2,5,figsize=(16,7.4),layout="constrained")
c=Config()
report=['# Challenge atlas: frozen adaptive replay','','Source: supplied colour atlas, panels 11–20. The existing numbered arena suite is separate. The adaptive controller matches revision `64021da73518e5b50416ba07b65ea500ab620d9c`. All 30 runs used KL 375, recovery enabled, a 5 cm footprint clearance requirement, the default ideal sensor model with nominal range jitter and a 500-tick cap. Each panel has fixed start and goal positions and an initial heading toward its goal. Only sensor noise varies across seeds 7, 8 and 9.','','## Results','','| Panel | Terrain | Seed 7 | Seed 8 | Seed 9 | Driven distance range |','|---:|---|---|---|---|---:|']
connected={s:[] for s in (0,2,4)}
for m,ax in zip(range(11,21),axes.flat):
    a=ImageTerrain(m,c)
    im=ax.imshow(a.z,origin="lower",extent=(0,2,0,2),cmap="terrain",vmin=-.10,vmax=.16)
    statuses=[];distances=[]
    for sigma in connected:
        dy,dx=np.gradient(gaussian_filter(a.z,sigma),a.dx)
        ok=np.hypot(dx,dy)<=np.tan(min(c.pitch_max,c.roll_max))
        ok[[0,-1],:]=False;ok[:,[0,-1]]=False
        radius=.5*np.hypot(c.length,c.width)/ARENA_SCALE
        ids,_=label(distance_transform_edt(ok)*a.dx>=radius+c.clearance/ARENA_SCALE+np.sqrt(2)*a.dx)
        u,v=[ids[tuple(np.rint(p[::-1]/a.dx).astype(int))] for p in (a.start,a.goal)]
        if u and u==v:connected[sigma].append(m)
    for seed,color in zip((7,8,9),('#191919','#c83700','#6c239c')):
        folder=src/f'm{m}-s{seed}'
        d=json.loads((folder/'summary.json').read_text())
        trace=list(csv.DictReader((folder/'trace.csv').open()))
        assert d['sensor_seed']==seed and d['kl_threshold']==375 and len(trace)==d['ticks']
        pts=np.vstack(([[float(r['x']),float(r['y'])] for r in trace],d['final_xy']))
        ax.plot(*pts.T,color=color,lw=1.3,label=f'Seed {seed}')
        rows.append(dict(panel=m,name=a.name,seed=seed,**{k:d[k] for k in ('status','ticks','path_m','goal_error_m','slope_mask_clearance_proxy_m')}))
        statuses.append(d['status']);distances.append(d['path_m'])
    ax.scatter(*a.start,c='cyan',edgecolors='black',s=27,zorder=5);ax.scatter(*a.goal,c='gold',edgecolors='black',marker='*',s=83,zorder=5)
    ax.set(title=f'{m}. {a.name}',xticks=[0,1,2],yticks=[0,1,2])
    report.append(f"| {m} | {a.name} | "+' | '.join(statuses)+f' | {min(distances):.3f}–{max(distances):.3f} m |')
fig.colorbar(im,ax=axes,shrink=.7,label="Reconstructed height (m)")
fig.legend(*axes.flat[0].get_legend_handles_labels(),loc="outside lower center",ncol=3)
fig.suptitle("Image-derived terrain · adaptive trajectories\nCyan circle = start, gold star = goal")
fig.savefig(out/"trajectories.png",dpi=125)
with (out/'results.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
with zipfile.ZipFile(out/'raw-runs.zip','w',zipfile.ZIP_DEFLATED) as z:
    for p in sorted(src.glob('*/*')):z.write(p,p.relative_to(src))
report+=['','![Reconstructed terrain and three recorded trajectories per map](trajectories.png)','','## Reconstruction and feasibility','','The 2 × 2 m extent and color bar were digitized from the image. The extractor assigns the nearest reference RGB band (31 resolved bands), fills the marker disks by linear interpolation from their surroundings, and applies a Gaussian with 1 cm standard deviation on a 201 × 201 grid. The simulator samples the result bilinearly. Absolute elevation, gradients and passability near markers or colour transitions are approximate. Water, friction, and material properties cannot be inferred from elevation colour.','','A separate four-neighbour grid check excluded slopes above 28.65°, boundaries and cells too close to either under the circumscribed vehicle footprint plus 5 cm and a conservative grid reserve. Connected endpoint pairs by additional Gaussian smoothing: '+', '.join(f'{s} cm: {v or "none"}' for s,v in connected.items())+'. Only the primary reconstruction fed the planner. This geometric check can reject traversable routes and does not model steering. Its clearance metric is a raster proxy. These results alone cannot establish original terrain feasibility or safety.','','## Replay','','From the repository root run `python image_suite/reconstruct.py` once. Then run `python image_terrain.py --map 13 --seed 7 --output runs/image13-s7`. The marked endpoints are fixed. [All 30 outcomes](results.csv) · [Raw traces and summaries](raw-runs.zip).']
report += ['', '## Repeatability note', '', 'An earlier execution reported no_feasible_subgoal on Braided delta, seed 8. The archived execution reported retreat_blocked. Both missed the goal. The earlier tick trace was unavailable after the execution environment restarted, so the cause of the difference is unresolved. Counts above describe one complete archived sweep.']
report += ['', '[Paired heading-aware pitch and roll experiment](heading-test/README.md)']
(out/'README.md').write_text('\n'.join(report)+'\n')
