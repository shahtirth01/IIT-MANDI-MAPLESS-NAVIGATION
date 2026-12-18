#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset PYTHONOPTIMIZE
python3 build.py
archive=MentorPiStage2BLabAudit.pyz
python3 tests/test_audit.py
python3 tests/test_resilience.py
python3 tests/test_reversal.py
python3 tests/test_two_box_layouts.py --output two_box_results.json
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/matrix/mentorpi/stage2b/tests" "$work/regression"
cp ../stage2b/tests/*.py "$work/matrix/mentorpi/stage2b/tests/"
cp tests/run_matrix.py "$work/matrix/mentorpi/stage2b/tests/"
cp "$archive" "$work/matrix/mentorpi/stage2b/MentorPiStage2B.pyz"
cp -r ../tests "$work/regression/tests"
cp "$archive" "$work/regression/MentorPiAlign.pyz"
(
 cd "$work/regression"
 for suite in test_sync test_yaw relay_test adapter_test test_overlap test_rejection test_routes; do
    python3 "tests/$suite.py"
 done
)
python3 "$work/matrix/mentorpi/stage2b/tests/test_replan.py"
python3 "$work/matrix/mentorpi/stage2b/tests/run_matrix.py" --output matrix_results.json
python3 "$work/matrix/mentorpi/stage2b/tests/run_stress.py" --output stress_results.json

python3 tests/test_plant.py --output plant_results.json
