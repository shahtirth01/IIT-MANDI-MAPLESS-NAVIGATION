# MentorPi Stage 2B resilience experiment

Separate from the verified Align and preceding Stage 2B variants. New experiments:
- Shorter qualified GP-sector candidates when the ordinary search is exhausted.
- One alternate fully constrained NMPC solve for an infeasible selected target.
- Observed outer-side congestion preference to avoid lateral dead ends.
- A one-time zero-command motion-mismatch verification when scan motion is low but credibly positive; three fresh settled samples including scan position are required. No move on true stall, opposite motion, repeated mismatch, obstruction or failed verification.
- Terminal subgoal pose-error weight doubled (45 -> 90); running position weight remains 10.

All original hard protection, guard and independent emergency stop requirements remain. `no_feasible_subgoal`, `no_feasible_control`, `no_progress`, stale or inconsistent sensor evidence, margins, braking intrusion and hardware motion protection can still stop the robot. Do not remove these checks to force a run. The outer-side advisory is a preference, not a map or free-space certificate.

Stationary dry preview after independently verifying the guard, stopping capability and clear area (no people as obstacles):

```bash
python3 /tmp/MentorPiStage2BResilient.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=2.0
```

Motion mismatch diagnostic: collect the complete `STALL_CHECK`, `MISMATCH_VERIFY`, `MISMATCH_RESUME` and stop lines. `hold_motion_mismatch` commands zero; only one automatic verification is permitted per trial. Other faults can still latch a stop. No hardware claim is made from simulated tests.

See [PAPER_DIFFERENCES.md](PAPER_DIFFERENCES.md).

## Validation summary

- Final ordinary matrix: 51/51 pass (39 goal arrivals, 12 expected protective stops).
- Six approximate two-box layouts: 6/6 reach goal with the congested-side preference.
- Additional stress: 8/9 reach goal, including all three three-box routes; one higher-noise insertion case stops at no_progress.
- Focused motion discrepancy tests: positive recovery, zero/opposite/repeated mismatch, intrusion, scan failure, unsettled sensor and rolling hold cases, plus prior reversal and short/alternate subgoal checks pass.
- Seven inherited suites pass. See [results.json](results.json). All testing is offline, not a real robot demonstration. 
