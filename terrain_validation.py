"""Run the frozen follow-up matrix. Output directories must be fresh."""
import argparse
import csv
import json
import sys
import subprocess
import platform
import hashlib
from importlib.metadata import version
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

ROOT = Path(__file__).resolve().parent
SIM = ROOT / "iit_mandi_navigation.py"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, required=True)
parser.add_argument("--workers", type=int, default=1)
args = parser.parse_args()
if args.workers < 1:
    parser.error("--workers must be positive")
args.output.mkdir(parents=True, exist_ok=False)
manifest = dict(python=sys.version, platform=platform.platform(), workers=args.workers,
                simulator_sha256=hashlib.sha256(SIM.read_bytes()).hexdigest(),
                packages={p:version(p) for p in ("numpy","scipy","matplotlib","threadpoolctl")})
(args.output/"environment.json").write_text(json.dumps(manifest, indent=2))
variants = {"revised": [], "legacy": ["--legacy-retreat"], "raw": ["--no-gp-correction"],
            "drift": ["--odom-step-std", ".015"], "tilt": ["--scan-sectors", "4"],
            "memory": ["--elevation-history", "3"]}
jobs = []
with (ROOT/"review-evidence/multiseed-7-9/results.csv").open() as f:
    for row in csv.DictReader(f):
        if row["status"] == "retreat_blocked":
            for variant in ("legacy","revised"):
                jobs.append((int(row["map"]),int(row["seed"]),row["mode"],variant))
for m in range(11,21):
    for seed in (7,8,9):
        for mode in ("adaptive","continuous","pid"):
            jobs.append((m,seed,mode,"revised"))
    for variant in ("legacy","raw","drift","tilt","memory"):
        jobs.append((m,7,"adaptive",variant))

def run(job):
    m,seed,mode,variant = job
    folder = args.output/f"m{m}-s{seed}-{mode}-{variant}"
    command = [sys.executable,str(SIM),"--map",str(m),"--map-seed",str(seed),"--seed",str(seed),
               "--mode",mode,"--kl","375","--ticks","500","--recovery","--output",str(folder),*variants[variant]]
    proc = subprocess.run(command, capture_output=True, text=True)
    folder.mkdir(exist_ok=True)
    (folder/"stderr.txt").write_text(proc.stderr)
    if proc.returncode:
        raise RuntimeError(f"{folder}: {proc.stderr[-500:]}")
    print(folder.name,json.loads(proc.stdout)["status"], flush=True)

if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        for _ in pool.map(run,jobs):
            pass
