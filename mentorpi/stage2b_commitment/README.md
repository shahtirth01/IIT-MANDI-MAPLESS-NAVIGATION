# MentorPi Stage 2B side-commitment experiment
Parent: Stage2BResilient (commit 9919eec018a18ed7994b864800b83f9be3f7477b). Align and Resilient are untouched.

Changes: soft opposite-side candidate cost when the previous segment is still eligible; bounded recovery of a proven rate-limited yaw zero-crossing (rather than requiring recent blockage and a single route-wide allowance). The terminal weight remains 90, running weight 10. The cached lookahead is diagnostic, never issued. Current raw geometry and NMPC feasibility, settled-sensor checks and recovery budget are required. Emergency stop, collision/braking constraints, motion-mismatch and sensor verification are unchanged.

**Offline experimental candidate, not a hardware-verified release.** Reconstructing the reported log using synthetic rays now produces a bounded zero-command hold. The soft penalty is not demonstrated to lower switch counts across the ordinary successful synthetic routes, which are unchanged relative to the Resilient results.

Validation: 39/39 expected goal arrivals plus 12/12 expected protective stops; 6/6 approximate two-box layouts; 8/9 stress scenarios (the higher-noise sudden-insertion seed 3 still stops at no_progress, with no opposing-target evidence or feasible crossover pair). Focused resilience/reversal tests and seven inherited suites passed. The physical test video and text logs are not a raw sensor replay. No powered trial is authorized by this result.

After independently verifying that the guard and emergency stop are operational, a stationary dry preview (no motors) is:
```bash
python3 /tmp/MentorPiStage2BCommitment.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=2.0
```

See PAPER_DIFFERENCES.md for the precise changes and results.json for the individual offline cases. Run `bash run_tests.sh` to reproduce the test suites.
