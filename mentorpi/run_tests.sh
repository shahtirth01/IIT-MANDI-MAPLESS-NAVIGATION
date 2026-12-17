#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset PYTHONOPTIMIZE
python3 build.py --verify
for suite in test_sync test_yaw relay_test adapter_test test_overlap test_rejection test_routes; do
    echo "Running $suite"
    python3 "tests/$suite.py"
done
