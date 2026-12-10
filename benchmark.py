"""Paired miniature-map evaluation through the simulator's public CLI."""
import argparse
import csv
import hashlib
import json
import math
import platform
import subprocess
import sys
from collections import Counter
from importlib.metadata import version
from itertools import product
from pathlib import Path

SIM = Path(__file__).with_name("iit_mandi_navigation.py").resolve()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--maps", nargs="+", type=int, choices=range(1, 11), default=list(range(1, 11)))
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 8, 9])
    parser.add_argument("--ticks", type=int, default=500)
    parser.add_argument("--dropout", type=float, default=0.)
    parser.add_argument("--range-jitter", type=float, default=.012)
    parser.add_argument("--always-update", action="store_true", help="Force adaptive refits on each eligible scan")
    parser.add_argument("--recovery", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.ticks < 1 or min(args.seeds) < 0 or not 0 <= args.dropout <= 1 or not math.isfinite(args.range_jitter) or args.range_jitter < 0:
        parser.error("check tick limit, seeds, dropout probability and range jitter")
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = dict(arguments=vars(args), python=sys.version, platform=platform.platform(),
                    simulator_sha256=hashlib.sha256(SIM.read_bytes()).hexdigest(),
                    packages={k: version(k) for k in ("numpy", "scipy", "matplotlib", "threadpoolctl")})
    (args.output / "environment.json").write_text(json.dumps(manifest, indent=2, default=str))
    fields = "map seed mode status ticks path_m footprint_clearance_lower_bound_m required_clearance_m kl_above_threshold solver_calls mean_compute_ms p95_compute_ms over_budget_ticks".split()
    counts = Counter()
    with (args.output / "results.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for m, seed, mode in product(dict.fromkeys(args.maps), dict.fromkeys(args.seeds), ("adaptive", "continuous", "pid")):
            folder = args.output / f"map{m}_seed{seed}_{mode}"
            command = [sys.executable, str(SIM), "--map", str(m), "--map-seed", str(seed),
                       "--seed", str(seed), "--mode", mode, "--ticks", str(args.ticks),
                       "--dropout", str(args.dropout), "--range-jitter", str(args.range_jitter),
                       "--recovery" if args.recovery else "--no-recovery", "--output", str(folder)]
            if args.always_update and mode == "adaptive":
                command.append("--always-update")
            result = subprocess.run(command, capture_output=True, text=True)
            folder.mkdir(exist_ok=True)
            (folder / "stderr.txt").write_text(result.stderr)
            data = {"status": "execution_error"} if result.returncode else json.loads(result.stdout)
            writer.writerow(dict(map=m, seed=seed, mode=mode, **{k: data.get(k) for k in fields[3:]}))
            handle.flush()
            counts[mode, data["status"]] += 1
            print(m, seed, mode, data["status"], flush=True)
    for (mode, status), total in sorted(counts.items()):
        print(mode, status, total)
    return int(any(status == "execution_error" for _, status in counts))


if __name__ == "__main__":
    sys.exit(main())
