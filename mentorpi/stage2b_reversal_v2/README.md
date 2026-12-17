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
