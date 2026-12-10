"""Locate the first decision or motion difference in two simulator tick logs."""
import argparse
import csv
from itertools import zip_longest
from math import isclose, isfinite

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("reference", type=argparse.FileType("r"))
parser.add_argument("candidate", type=argparse.FileType("r"))
parser.add_argument("--atol", type=float, default=1e-5)
args = parser.parse_args()
if not isfinite(args.atol) or args.atol < 0:
    parser.error("--atol must be finite and nonnegative")
decisions = ("tick", "event", "route_event", "gp_update", "solve")
motion = ("x", "y", "speed", "steer")
logs = [csv.DictReader(f) for f in (args.reference, args.candidate)]
for log in logs:
    missing = set(decisions + motion) - set(log.fieldnames or ())
    if missing:
        parser.error(f"missing columns: {sorted(missing)}")
for left, right in zip_longest(*logs):
    if left is None or right is None:
        print("One log ends before tick", (left or right)["tick"])
        break
    changed = [k for k in decisions if left[k] != right[k]]
    changed.extend(k for k in motion if not isclose(float(left[k]), float(right[k]), rel_tol=0, abs_tol=args.atol))
    if changed:
        print("First difference at reference tick", left["tick"])
        for k in changed:
            print(f"{k}: {left[k]} -> {right[k]}")
        break
else:
    print("Decisions and motion match within the specified tolerance.")
