#!/usr/bin/env python3
"""Plot actual sampled Test 12 console observations, not full-rate traces."""
import argparse, ast, csv, re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

PAT = re.compile(r'\[INFO\] \[([\d.]+), ([\d.]+)\]: d=([\d.-]+) sub=(None|\[[^\]]+\]) cmd=(\[[^\]]+\]) reason=(.*?)\s+KL=(\S+) solve_ms=([\d.]+)')
START = re.compile(r'Husky start=(\([^)]*\)) goal=(\([^)]*\))')
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('console', type=Path)
    ap.add_argument('--out', type=Path, default=Path('plots'))
    ap.add_argument('--csv', type=Path, default=Path('test12_console_samples.csv'))
    a=ap.parse_args()
    raw=a.console.read_text()
    xy,goal=map(ast.literal_eval, START.search(raw).groups())
    rows=[]
    for wall,sim,d,sub,cmd,reason,kl,ms in PAT.findall(raw):
        v,w=ast.literal_eval(cmd)
        sx,sy=ast.literal_eval(sub) if sub!='None' else (float('nan'),)*2
        rows.append([float(sim),float(wall),float(d) if float(d)>=0 else float('nan'),sx,sy,v,w,reason or 'tracking',float(kl) if kl!='None' else float('nan'),float(ms)])
    assert rows
    cols=['sim_s','wall_s','estimated_goal_distance_m','subgoal_x_odom_m','subgoal_y_odom_m','cmd_linear_mps','cmd_angular_radps','reason','kl','solve_ms']
    with a.csv.open('w', newline='') as f:
        wr=csv.writer(f); wr.writerow(cols); wr.writerows(rows)
    v=np.array([r[:7]+r[8:] for r in rows])
    t=v[:,0]-v[0,0]
    stopping=np.array([r[7] not in ('tracking','goal_reached') for r in rows])
    reached=np.array([r[7]=='goal_reached' for r in rows])
    a.out.mkdir(parents=True,exist_ok=True)
    plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    def fig(title,ylabel):
        f,ax=plt.subplots(figsize=(7.5,4.2),dpi=130)
        ax.set_title(title,loc='left',weight='bold');ax.set_xlabel('Elapsed simulation time (s)');ax.set_ylabel(ylabel)
        ax.grid(alpha=.2); return f,ax
    def save(f,name, note='Test 12 • sampled console observations, not full-rate telemetry'):
        f.text(.02,.015,note,fontsize=8,color='#475569');f.tight_layout(rect=[0,.055,1,1]);f.savefig(a.out/(name+'.png'),dpi=130);plt.close(f)
    def series(i,name,title,ylabel,mask=None):
        f,ax=fig(title,ylabel);mask=np.ones(len(t),bool) if mask is None else mask
        y=np.where(mask,v[:,i],np.nan)
        ax.plot(t,y,'.-',color='#17647b',linewidth=1.2,markersize=4)
        for tt in t[stopping]:ax.axvline(tt,color='#d97706',alpha=.4,linewidth=.8)
        if reached.any():ax.axvline(t[reached][0],color='#15803d',linestyle='--',linewidth=1,label='Controller goal_reached');ax.legend(fontsize=8)
        save(f,name)
    series(5,'01_linear_velocity','Commanded linear velocity','Commanded v (m/s)')
    series(6,'02_angular_velocity','Commanded angular velocity','Commanded ω (rad/s)')
    series(2,'03_goal_distance','Estimated remaining goal distance','Estimated distance (m)')
    series(8,'04_planning_latency','Controller-reported planning time','solve_ms (ms)',v[:,8]>0)
    series(7,'05_global_kl','Recorded KL divergence','KL divergence')
    f,ax=fig('Selected subgoals (not robot trajectory)','Start-frame left (m)')
    ax.set_xlabel('Start-frame forward (m)')
    dx=v[:,3]-xy[0];dy=v[:,4]-xy[1];c,s=np.cos(xy[2]),np.sin(xy[2]);xx=c*dx+s*dy;yy=-s*dx+c*dy
    keep=np.isfinite(xx)&np.isfinite(yy)
    im=ax.scatter(xx[keep],yy[keep],c=t[keep],cmap='viridis',s=25);f.colorbar(im,ax=ax,label='Elapsed sim time (s)')
    ax.scatter([0,15],[0,5],marker='*',s=125,c=['#2563eb','#dc2626'],zorder=4);ax.annotate('Start',(0,0),xytext=(7,4),textcoords='offset points');ax.annotate('Goal',(15,5),xytext=(7,-14),textcoords='offset points')
    ax.set_aspect('equal',adjustable='datalim');save(f,'06_selected_subgoals','Test 12 • selected targets transformed from odometry frame; not actual path')
if __name__=='__main__':main()
