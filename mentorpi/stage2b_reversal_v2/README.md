# Stage 2B reversal V2 (experimental)

This separate experiment extends the bounded zero-crossing recovery to visibility invalidation and a reused plan's last zero input, with fresh-scan feasibility validation and individual diagnostic checks. It doubles the running subgoal-position cost from 10 to 20 and the terminal subgoal pose-error cost from 45 to 90.

**Status: dry-route only.** Five previously successful synthetic multi-obstacle acceptance runs stopped at `no_progress` with the doubled weights; 34/39 goal cases completed and all 12 required protective-stop cases stopped. The focused reversal tests and the seven inherited test suites passed. Four of six extra approximate two-box cases reached the goal. These are synthetic scans, not hardware replay. See [results.json](results.json) and [PAPER_DIFFERENCES.md](PAPER_DIFFERENCES.md).

The frozen Align, Stage 2B and reversal archives remain untouched.

For stationary preview with the robot motor output disabled, run:

```bash
python3 /tmp/MentorPiStage2BReversalV2.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=2.0
```

Retain the independent guard and emergency stop; keep people outside the test area. A stationary preview does not validate closed-loop behaviour.

## Preferred comparison candidate

`MentorPiStage2BReversalV2BaseWeights.pyz` preserves the original running and terminal weights 10/45 with the identical new reversal fix. Its 51-case offline acceptance matrix passed (39 expected goal arrivals, 12 expected protective stops); focused and inherited suites also pass. Four of six extra two-box layouts reached the goal; two stopped for exhausted feasible subgoals. [Original-weight results](results_base_weights.json). A separate running-only doubling ablation (20/45) reached 38/39 expected goals; one travel-limit stop. [Ablation results](results_running_only.json). No real hardware validation is claimed.

Preferred next stationary test:

```bash
python3 /tmp/MentorPiStage2BReversalV2BaseWeights.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=2.0
```

Build the original-weight variant with `python3 build.py --base-weights` and reproduce its tests with `bash run_tests.sh --base-weights`. Default build/test invocation selects doubled weights; the acceptance matrix is expected to report the documented regressions.
