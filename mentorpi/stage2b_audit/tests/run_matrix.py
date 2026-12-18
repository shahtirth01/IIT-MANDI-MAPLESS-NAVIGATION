"""Reproducible acceptance matrix; fails on unexpected stops or clearance."""
import argparse,contextlib,sys,json
from pathlib import Path
from scenarios import run
from nmpc import SAFE, RESERVE
GOAL_CASES=['clear_140','single_140','clear_170','clear_200','two_200','two_staggered_200','two_same_side_200','two_dynamic_200','two_dynamic_cycle_200','insert_170','insert_remove_170','remove_170','goal_block_remove']
STOP_CASES={'hard_stop_140':'proximity_hard','brake_stop_140':'braking_intrusion','goal_block_persistent':'replan_exhausted:goal_clearance','wall':('no_progress','replan_exhausted:no_progress','replan_exhausted:no_feasible_subgoal','replan_exhausted:no_feasible_control')}

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--seeds',type=int,nargs='+',default=[0,1,2]);parser.add_argument('--output',type=Path,default=Path('results.json'));parser.add_argument('--baseline',action='store_true');args=parser.parse_args()
    results=[]; failures=[]
    for name in GOAL_CASES+list(STOP_CASES):
      for seed in args.seeds:
        with contextlib.redirect_stdout(sys.stderr):d=run(name,seed)
        results.append(d);print(name,seed,d['stop'],d['goal_error_m'],d['min_center_m'],flush=True)
        expected='scan_goal_estimate' if name in GOAL_CASES else STOP_CASES[name]
        ok=(d['stop'] in (expected if isinstance(expected,tuple) else (expected,)) and d['min_center_m']>=SAFE and d['max_heading_deg']<=80 and d['travel_m']<=max(2.60,1.5*d['goal']) and (name not in GOAL_CASES or d['goal_error_m']<=.05))
        if not ok:failures.append([name,seed,d['stop']])
        # The suddenly introduced obstacle must invalidate an old subgoal,
        # and both removal scenarios must select the original main goal again.
        if not args.baseline and name in ('insert_170','insert_remove_170','two_dynamic_200','two_dynamic_cycle_200') and not d['replan_reasons'].get('target_blocked'):
            failures.append([name,seed,'no_target_invalidation'])
        if not args.baseline and name in ('insert_remove_170','remove_170','goal_block_remove','two_dynamic_cycle_200') and not d['replan_reasons'].get('direct_reopened'):
            failures.append([name,seed,'no_direct_reopen'])
    args.output.write_text(json.dumps(dict(results=results,failures=failures),indent=2)+'\n');print('failures:',failures)
    if failures:raise SystemExit(1)
if __name__=='__main__':main()
