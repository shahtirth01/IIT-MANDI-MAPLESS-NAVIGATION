#!/usr/bin/env python3
"""Separate, post-run research plots for Husky V2.5/V2.6.
No ROS node; no Gazebo feedback; no control-loop overhead.
Requires NumPy and Matplotlib. Compatible with Python 3.8.
"""
import argparse
import copy
import csv
import gzip
import json
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RESEARCH_PLOTS = {"01_linear_velocity", "02_angular_velocity", "04_nmpc_cost", "07_subgoal_selection_xy", "11_planning_latency", "21_position_error", "23_lidar_scan_history"}

COLORS = ("#175ca8", "#e07a22", "#078064", "#8b5fbf", "#be3942")
plt.rcParams.update({"font.size": 11, "axes.titlesize": 14,
                     "axes.labelsize": 11, "figure.dpi": 130,
                     "axes.spines.top": False, "axes.spines.right": False})


def finite(value):
    try:
        value = float(value)
        return value if math.isfinite(value) else np.nan
    except (ValueError, TypeError):
        return np.nan


def get(row, key):
    for field in key.split("."):
        if not isinstance(row, dict): return None
        row = row.get(field)
    return row


def vec(row, key, n):
    val = get(row, key)
    if not isinstance(val, (tuple, list)) or len(val) < n:
        return [np.nan] * n
    return [finite(x) for x in val[:n]]


def unpack(path):
    op = gzip.open if str(path).endswith(".gz") else open
    with op(path, "rt", encoding="utf-8") as f:
        for line, text in enumerate(f, 1):
            if text.strip():
                try: yield json.loads(text)
                except (ValueError, TypeError) as exc:
                    raise ValueError("{} line {}: {}".format(path, line, exc))


def relative_xy(xy, origin):
    c, s = np.cos(origin[2]), np.sin(origin[2])
    d = np.asarray(xy, dtype=float) - origin[:2]
    return np.column_stack((c*d[:,0]+s*d[:,1], -s*d[:,0]+c*d[:,1]))


def wrap(a):
    return (a + np.pi) % (2*np.pi) - np.pi


class Plotter:
    def __init__(self, args):
        self.a = args
        self.out = Path(args.out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.made = []
        self.skipped = []
        rows = {}
        for r in unpack(args.nav):
            t = finite(r.get("t", r.get("stamp")))
            if np.isfinite(t): rows[t] = r
        self.scans = []
        self.finalized=set()
        if args.scan:
            for r in unpack(args.scan):
                t = finite(r.get("stamp"))
                if not np.isfinite(t): continue
                # V2.6 capture contains the finalized published-command
                # decision; ordinary navigation log is written earlier.
                if isinstance(r.get("decision"), dict):
                    d = dict(rows.get(t, {}))
                    d.update(r["decision"])
                    d["t"] = t
                    rows[t] = d
                    self.finalized.add(t)
                if isinstance(r.get("ranges"), list):
                    self.scans.append(r)
        if not rows: raise ValueError("No valid navigation decisions")
        self.rows = [rows[t] for t in sorted(rows)]
        self.ts = np.array(sorted(rows))
        self.t0 = self.ts[0]
        self.t = self.ts-self.t0
        self.gt = None
        if args.truth:
            fields = ["receipt_sim_t", "x_start", "y_start", "yaw_start",
                      "goal_err", "linear_speed", "angular_speed"]
            with open(args.truth, newline="") as f:
                g = np.asarray([[finite(r.get(k)) for k in fields] for r in csv.DictReader(f)])
            if len(g):
                g = g[np.isfinite(g[:,0])]
                g = g[np.argsort(g[:,0],kind="stable")]
                _, inds = np.unique(g[:,0],return_index=True)
                g = g[inds]
                if len(g)>1: self.gt = g
        self.pose = self.matrix("pose",3)
        self.raw = self.matrix("raw_ekf_pose",3)
        inds = np.flatnonzero(np.isfinite(self.pose).all(axis=1))
        if not len(inds): raise ValueError("No valid corrected pose")
        self.origin = self.pose[inds[0]]
        # The evaluator defines each start frame from its own first pose.
        self.fused_xy = relative_xy(self.pose[:,:2], self.origin)
        inds = np.flatnonzero(np.isfinite(self.raw).all(axis=1))
        self.raw_origin = self.raw[inds[0]] if len(inds) else self.origin
        self.raw_xy = relative_xy(self.raw[:,:2], self.raw_origin)
        self.gt_match = None
        if self.gt is not None:
            g=self.gt
            k=np.clip(np.searchsorted(g[:,0],self.ts),1,len(g)-1)
            skew=np.minimum(abs(self.ts-g[k-1,0]),abs(self.ts-g[k,0]))
            valid=(self.ts>=g[0,0])&(self.ts<=g[-1,0])&(skew<=args.max_skew)
            gm=np.column_stack([np.interp(self.ts,g[:,0],np.unwrap(g[:,j]) if j==3 else g[:,j])
                                for j in range(1,7)])
            gm[~valid]=np.nan
            self.gt_match=gm
            # Ignore post-run idle evaluator recording in time-series plots.
            self.gt=g[(g[:,0]>=self.ts[0]) & (g[:,0]<=self.ts[-1])]

    def series(self,key):
        return np.array([finite(get(r,key)) for r in self.rows])
    def matrix(self,key,n=2):
        return np.asarray([vec(r,key,n) for r in self.rows],dtype=float)
    def figure(self,title,ylabel,xlabel="Elapsed simulation time (s)",equal=False):
        fig,ax=plt.subplots(figsize=(9,4.9) if not equal else (7.8,6.2))
        ax.set_title(title,loc="left",fontweight="semibold",pad=12)
        ax.set_xlabel(xlabel); ax.set_ylabel(ylabel)
        ax.grid(True,color="#d8dee6",linewidth=.65,alpha=.7)
        ax.set_axisbelow(True)
        if equal: ax.set_aspect("equal",adjustable="datalim")
        return fig,ax
    def save(self,fig,name):
        if getattr(self.a,"research_only",False) and name not in RESEARCH_PLOTS:
            plt.close(fig); return
        path=self.out/(name+".png")
        fig.tight_layout()
        fig.savefig(path,dpi=180,bbox_inches="tight",facecolor="white")
        plt.close(fig)
        self.made.append(path.name)
    def line(self,name,title,unit,lines):
        valid=[]
        for label,x,y in lines:
            if np.isfinite(y).any(): valid.append((label,x,y))
        if not valid:
            self.skipped.append(name+": unavailable in supplied logs");return
        fig,ax=self.figure(title,unit)
        for i,(label,x,y) in enumerate(valid):
            sparse=np.isfinite(y).sum()<.8*len(y)
            ax.plot(x,y,label=label,color=COLORS[i%len(COLORS)],linewidth=1.65,
                    marker="." if sparse else None,markersize=4,alpha=.88 if i else 1)
        if len(valid)>1: ax.legend(loc="best",frameon=False,fontsize=9)
        self.save(fig,name)

    def motion(self):
        cmd=self.matrix("cmd");ap=self.matrix("applied")
        raw_tw=self.matrix("raw_ekf_twist");meas=self.matrix("measured_twist")
        request_label="Published request" if len(self.finalized)==len(self.rows) else "Controller request (may be pre-publication)"
        lv=[(request_label,self.t,cmd[:,0]),("Applied command",self.t,ap[:,0]),
            ("Raw EKF forward",self.t,raw_tw[:,0]),("Corrected forward",self.t,meas[:,0])]
        av=[(request_label,self.t,cmd[:,1]),("Applied command",self.t,ap[:,1]),
            ("EKF angular",self.t,raw_tw[:,1]),("Measured angular",self.t,meas[:,1])]
        if self.gt is not None:
            g=self.gt
            # Evaluator stores magnitudes, not signed body velocities.
            lv.append(("Gazebo speed magnitude",g[:,0]-self.t0,g[:,5]))
            av.append(("Gazebo angular magnitude",g[:,0]-self.t0,g[:,6]))
        self.line("01_linear_velocity","Linear velocity","Velocity (m/s)",lv)
        self.line("02_angular_velocity","Angular velocity","Angular velocity (rad/s)",av)
        self.line("03_lateral_velocity","LiDAR-estimated lateral velocity","Velocity (m/s)",
                  [("Pairwise lateral estimate",self.t,self.series("localization.lateral_pair_velocity_mps"))])
        self.line("04_nmpc_cost","NMPC objective of selected certified sequence","Objective J (model units)",
                  [("NMPC J",self.t,self.series("cost"))])
        self.line("05_nmpc_feasible","Certified NMPC candidates","Count",
                  [("Certified candidates",self.t,self.series("nmpc_feasible"))])
        self.line("06_goal_distance","Distance to final goal","Distance (m)",
                  [("Estimated",self.t,self.series("goal_dist"))]+
                  ([("Gazebo true distance",self.gt[:,0]-self.t0,self.gt[:,4])] if self.gt is not None else []))

    def subgoals(self):
        sub=self.matrix("subgoal"); subxy=relative_xy(sub,self.origin)
        retreat=relative_xy(self.matrix("recovery_target"),self.origin)
        fig,ax=self.figure("Subgoal selection and trajectory","Start-frame Y (m)","Start-frame X (m)",equal=True)
        if self.gt is not None:
            ax.plot(self.gt[:,1],self.gt[:,2],color="#078064",linewidth=2,label="Gazebo trajectory")
        ax.plot(self.fused_xy[:,0],self.fused_xy[:,1],color="#175ca8",linewidth=1.6,label="Corrected trajectory")
        # Show only reselection decisions, not duplicating a retained target.
        sel=np.array([r.get("select") in ("subgoal","direct_goal") for r in self.rows])
        sel &= np.isfinite(subxy).all(axis=1)
        if not sel.any():
            available=np.isfinite(subxy).all(axis=1)
            sel=available & np.r_[True,np.any(np.diff(subxy,axis=0)!=0,axis=1)]
        if sel.any():
            z=ax.scatter(subxy[sel,0],subxy[sel,1],c=self.t[sel],cmap="plasma",s=25,
                         edgecolors="none",alpha=.8,label="Selected subgoal")
            fig.colorbar(z,ax=ax,label="Selection time (s)",shrink=.8)
        ok=np.isfinite(retreat).all(axis=1)
        if ok.any(): ax.scatter(retreat[ok,0],retreat[ok,1],marker="x",color="#be3942",s=44,label="Retreat target")
        ax.scatter(0,0,marker="o",color="#111827",s=44,label="Start")
        if self.a.goal: ax.scatter(*self.a.goal,marker="*",s=130,color="#e07a22",label="Final goal",zorder=5)
        ax.legend(loc="best",frameon=True,fontsize=9)
        self.save(fig,"07_subgoal_selection_xy")
        dist=np.linalg.norm(subxy-self.fused_xy,axis=1)
        self.line("08_subgoal_distance","Distance to selected navigation subgoal","Distance (m)",
                  [("Subgoal distance",self.t,dist)])
        self.line("09_subgoal_cost","Selected subgoal cost at reselection","Planner J (model units)",
                  [("Subgoal J",self.t,self.series("cand.best_J"))])
        self.line("10_subgoal_candidates","Subgoal candidates at reselection","Count",
                  [("Generated",self.t,self.series("cand.n_cand")),("Rejected by planner",self.t,self.series("cand.n_rej"))])

    def latency(self):
        if getattr(self.a,"research_only",False):
            self.line("11_planning_latency","Planning runtime and sensor sample age","Duration (ms)",
                      [("Planning step (wall time)",self.t,np.where(self.series("solve_ms")>0,self.series("solve_ms"),np.nan)),
                       ("Before publication (wall time)",self.t,1000*self.series("wall_s")),
                       ("LiDAR age (sim time)",self.t,1000*self.series("scan_age")),
                       ("Odometry age (sim time)",self.t,1000*self.series("odom_age")),
                       ("IMU age (sim time)",self.t,1000*self.series("imu_age"))])
        else:
            self.line("11_planning_latency","Controller planning elapsed time","Wall time (ms)",
                      [("solve_ms (controller step)",self.t,self.series("solve_ms"))])
        self.line("12_control_latency","Control computation before publication","Wall time (ms)",
                  [("wall_s",self.t,1000*self.series("wall_s"))])
        for i,sensor in enumerate(("scan","odom","imu"),13):
            pretty={"scan":"LiDAR","odom":"Odometry","imu":"IMU"}[sensor]
            self.line("{:02d}_{}_delay".format(i,sensor),pretty+" sample age at planning",
                      "Simulation-time age (ms)",[(pretty,self.t,1000*self.series(sensor+"_age"))])
        self.line("16_decision_interval","Time between navigation decisions","Simulation time (ms)",
                  [("Timestamp interval",self.t[1:],1000*np.diff(self.ts))])

    def localization(self):
        self.line("17_global_kl","Global KL divergence","KL divergence",
                  [("Global KL",self.t,self.series("kl"))])
        self.line("18_local_kl","Local KL divergence","KL divergence",
                  [("Local KL",self.t,self.series("local_kl"))])
        self.line("19_scan_observability","Localization observability rank","Reported rank",
                  [("Rank",self.t,self.series("localization.rank"))])
        self.line("20_lidar_hits","LiDAR obstacle/unknown points passed to planner","Count",
                  [("Obstacle points",self.t,self.series("n_obs"))])
        if self.gt_match is None:
            self.skipped.append("21_position_error, 22_yaw_error: no aligned ground truth");return
        true=self.gt_match
        self.line("21_position_error","Position estimation error","Euclidean error (m)",
                  [("Raw EKF",self.t,np.linalg.norm(self.raw_xy-true[:,:2],axis=1)),
                   ("Corrected",self.t,np.linalg.norm(self.fused_xy-true[:,:2],axis=1))])
        self.line("22_yaw_error","Yaw estimation error","Signed yaw error (deg)",
                  [("Raw EKF",self.t,np.degrees(wrap(self.raw[:,2]-self.raw_origin[2]-true[:,2]))),
                   ("Corrected",self.t,np.degrees(wrap(self.pose[:,2]-self.origin[2]-true[:,2])))])

    def lidar(self):
        if not self.scans:
            self.skipped.append("23_lidar_scan_history, 24–26 lidar snapshots: no raw scan capture supplied");return
        sc=sorted(self.scans,key=lambda r:r["stamp"])
        first=sc[0];count=len(first["ranges"])
        # Only compare frames on the same angular lattice. Do not silently
        # remap a sensor model that changed mid-run.
        regular=[r for r in sc if len(r["ranges"])==count and
                 np.isclose(r["angle_min"],first["angle_min"]) and np.isclose(r["angle_inc"],first["angle_inc"])]
        a=first["angle_min"]+np.arange(count)*first["angle_inc"]
        cap=self.a.lidar_cap
        q=[]
        for r in regular:
            rr=np.asarray(r["ranges"],dtype=float); rmin=float(r["rmin"]);rmax=float(r["rmax"])
            hit=np.isfinite(rr)&(rr>=rmin)&(rr<rmax)
            clear=np.isposinf(rr)|(rr==rmax)
            q.append(np.where(hit,np.minimum(rr,cap),np.where(clear,min(rmax,cap),np.nan)))
        if len(regular)>=2:
            fig,ax=self.figure("LiDAR range history","LiDAR bearing (deg)")
            cm=copy.copy(plt.get_cmap("viridis"));cm.set_bad("#c8cbd0")
            x=np.array([r["stamp"]-self.t0 for r in regular])
            # Explicit cell edges also work with Matplotlib 3.1 (Ubuntu 20.04).
            def edges(v):
                mid=(v[1:]+v[:-1])/2
                return np.r_[v[0]-(mid[0]-v[0]),mid,v[-1]+(v[-1]-mid[-1])]
            z=ax.pcolormesh(edges(x),edges(np.degrees(a)),np.ma.masked_invalid(np.array(q).T),
                            shading="flat",cmap=cm,vmin=0,vmax=cap)
            fig.colorbar(z,ax=ax,label="Range (m), display capped at {:g} m".format(cap))
            ax.text(.01,-.20,"{} • Gray: unknown; no-return capped • retained scans {}/{}".format(self.a.scan_label,len(regular),len(sc)),
                    transform=ax.transAxes,fontsize=9,color="#555")
            self.save(fig,"23_lidar_scan_history")
        else: self.skipped.append("23_lidar_scan_history: fewer than 2 matching scans")
        for k,(idx,label) in enumerate(((0,"start"),(len(sc)//2,"middle"),(len(sc)-1,"end")),24):
            r=sc[idx];rr=np.asarray(r["ranges"],float);a=r["angle_min"]+np.arange(len(rr))*r["angle_inc"]
            hit=np.isfinite(rr)&(rr>=r["rmin"])&(rr<r["rmax"]);visible=hit&(rr<=cap)
            mx,my,yaw=r.get("mount",(0.,0.,0.))
            x=mx+rr[visible]*np.cos(a[visible]+yaw);y=my+rr[visible]*np.sin(a[visible]+yaw)
            fig,ax=self.figure("LiDAR snapshot — "+label,"Base-frame Y (m)","Base-frame X (m)",equal=True)
            ax.scatter(x,y,s=9,color="#175ca8",label="Actual returns" if "reconstruct" not in self.a.scan_label.lower() else "Reconstructed returns")
            ax.scatter(mx,my,marker="x",s=45,color="#e07a22",label="LiDAR origin")
            ax.scatter(0,0,s=24,color="#111827",label="Robot base")
            ax.set_aspect("equal",adjustable="box")
            ax.set_xlim(-cap,cap);ax.set_ylim(-cap,cap)
            ax.text(.01,-.17,"{} • t = {:.3f} s • {} hits ({} shown within {:g} m)".format(self.a.scan_label,r["stamp"]-self.t0,int(hit.sum()),int(visible.sum()),cap),
                    transform=ax.transAxes,fontsize=9,color="#555")
            ax.legend(loc="upper right",fontsize=9,frameon=False)
            self.save(fig,"{:02d}_lidar_snapshot_{}".format(k,label))

    def run(self):
        self.motion();self.subgoals();self.latency();self.localization();self.lidar()
        report={"decisions":len(self.rows),"plot_time_origin_sim_s":float(self.t0),"plots":self.made,
                "skipped":self.skipped,"scan_label":self.a.scan_label,"raw_scans":len(self.scans),
                "ground_truth_match_count":int(np.isfinite(self.gt_match[:,0]).sum()) if self.gt_match is not None else 0,
                "notes":["Each plot is an independent PNG.",
                         "All timing is from recorded fields: solve_ms is controller-step planning time, wall_s is measured wall time before decision publication, sensor ages and intervals are simulation time.",
                         "Gazebo evaluator speed and angular-speed fields are magnitudes; requests/estimates are signed.",
                         "Nonfinite costs are gaps, never zeros. Missing data are skipped.",
                         "LiDAR display cap changes plots only, never the control algorithm."]}
        (self.out/"plot_manifest.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
        print("Created {} separate figures in {}".format(len(self.made),self.out))
        for s in self.skipped: print("Skipped:",s)
        return report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--nav",required=True,help="Navigation decision JSONL")
    p.add_argument("--truth",help="Independent evaluator CSV")
    p.add_argument("--scan",help="V2.6 captured LiDAR JSONL.gz (optional)")
    p.add_argument("--goal",type=float,nargs=2,help="Final goal in start-frame metres")
    p.add_argument("--out",default="husky_plots")
    p.add_argument("--research-only",action="store_true",help="Seven independent research plots only")
    p.add_argument("--lidar-cap",type=float,default=8.,help="Range display limit only (metres)")
    p.add_argument("--max-skew",type=float,default=.05,help="Maximum nearest truth receipt skew (seconds)")
    p.add_argument("--scan-label",default="Recorded LiDAR",help="Use an explicit different label for reconstructed scans")
    a=p.parse_args()
    if a.lidar_cap<=0: p.error("--lidar-cap must be positive")
    Plotter(a).run()
if __name__=="__main__":
    main()
