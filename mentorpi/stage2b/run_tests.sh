#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset PYTHONOPTIMIZE
python3 build.py
python3 tests/test_replan.py
# The frozen test scripts hard-code the archive basename. In an isolated
# temporary directory only, alias the experimental archive so the original
# checks execute against Stage2B without editing any baseline test/source.
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cp -r ../tests "$work/tests"
cp MentorPiStage2B.pyz "$work/MentorPiAlign.pyz"
(
 cd "$work"
 for suite in test_sync test_yaw relay_test adapter_test test_overlap test_rejection test_routes; do
   echo "Running Stage2B $suite"
   python3 "tests/$suite.py"
 done
)
python3 tests/run_matrix.py --output build_results.json
