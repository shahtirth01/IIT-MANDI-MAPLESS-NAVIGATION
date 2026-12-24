"""Synthetic layout sweep around the reported 0.678 m front range."""
import sys,json,contextlib
from pathlib import Path
import argparse
# Run with the reversal archive on sys.path before the Stage2B harness.
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'stage2b_reversal'/'MentorPiStage2BReversal.pyz'))
import avoid,route,robot,planner,nmpc,route_guard  # pin the experimental implementation before importing the test harness
sys.path.insert(0,str(ROOT/'stage2b'/'tests'))
from scenarios import run,SCENARIOS
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=Path('lab_layout_results.json'));args=parser.parse_args()
    results=[]
    for width in (.20,.40,.60):
        for center in (-.08,0.,.08):
            name=f'lab_like_w{width:.2f}_y{center:+.2f}'
            SCENARIOS[name]=(1.4,[(.678,center-width/2,.878,center+width/2)],None)
            with contextlib.redirect_stdout(sys.stderr):d=run(name,seed=0,noise=.002,gap=10)
            results.append(d);print(name,d['stop'],d['goal_error_m'],d['min_center_m'],d['replan_reasons'],flush=True)
    args.output.write_text(json.dumps(results,indent=2)+'\n')
