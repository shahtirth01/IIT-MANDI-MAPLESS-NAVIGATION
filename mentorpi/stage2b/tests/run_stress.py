"""Additional layouts and noise/gap perturbations; report outcomes, not a safety certification."""
import argparse,contextlib,sys,json
from pathlib import Path
from scenarios import run
CASES=[('three_200',i,.002,0) for i in range(3)]+[
 ('two_dynamic_200',3,.004,0),('two_dynamic_cycle_200',4,.004,0),
 ('insert_170',5,.004,6),('insert_remove_170',6,.004,6),
 ('two_200',7,.004,6),('single_140',8,.004,12)]
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=Path('stress_results.json'));args=parser.parse_args()
 results=[]
 for name,seed,noise,gap in CASES:
    with contextlib.redirect_stdout(sys.stderr):d=run(name,seed,noise,gap)
    d.update(noise_sigma_m=noise,missing_sector_deg=gap);results.append(d)
    print(name,seed,d['stop'],d['goal_error_m'],d['min_center_m'],flush=True)
 args.output.write_text(json.dumps(results,indent=2)+'\n')
