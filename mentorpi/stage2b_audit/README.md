# MentorPi Stage 2B LabAudit

**18 December 2026 — one offline-validated experimental release for the supervised lab.**

Parent: Commitment commit 77037a8. The existing hardware-demonstrated Align archive and all previous experiments remain unchanged.

- [Two-hour testing checklist and commands](LAB_RUNBOOK.md)
- [Per-module audit](AUDIT.md)
- [Paper differences, numerical gates and evidence](PAPER_DIFFERENCES.md)
- [Individual synthetic results and weight ablations](results.json)
- Executable: MentorPiStage2BLabAudit.pyz

Acceptance: 51/51 ordinary outcomes (39 arrivals plus 12 protective stops), 6/6 added two-box arrivals, 9/9 noisy stress arrivals, 17/18 lagged/noisy wider-room arrivals versus 8/18 for Commitment. One remaining scan-overlap stop close to the goal. All synthetic tests only; the real robot, braking and endpoint accuracy require supervised validation. Retain 10/90 running/terminal costs after 4x/16x ablations. The hard collision/stopping and emergency protections are not disabled.

Run `bash run_tests.sh` for offline reproduction; `python3 tests/run_ablation.py --seeds 0 1 2 --output ablation.json` for the exponential tracking-weight experiment. Build verifies frozen parent and Align hashes first.
