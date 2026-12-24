"""Approximate two-box layout sweep, not raw hardware replay."""
from pathlib import Path
import sys,json,argparse,contextlib,os
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,os.environ.get('MENTORPI_TEST_ARCHIVE',str(ROOT/'stage2b_reversal_v2'/'MentorPiStage2BReversalV2.pyz')))
import avoid,route,robot,planner,nmpc,route_guard
sys.path.insert(0,str(ROOT/'stage2b'/'tests'))
from scenarios import run,SCENARIOS
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=Path('two_box_results.json'));args=parser.parse_args();results=[]
 for x,y in [(1.05,.30),(1.20,.40),(1.20,-.40)]:
  for seed in (0,1):
   n=f'two_lab_x{x:.2f}_y{y:+.2f}'; SCENARIOS[n]=(2.0,[(.64,-.10,.84,.10),(x,y-.10,x+.20,y+.10)],None)
   with contextlib.redirect_stdout(sys.stderr):d=run(n,seed,noise=.002,gap=12)
   results.append(d);print(n,seed,d['stop'],d['goal_error_m'],d['min_center_m'],d['replan_reasons'],flush=True)
 args.output.write_text(json.dumps(results,indent=2)+'\n')
