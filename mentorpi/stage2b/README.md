# MentorPi Stage 2B — experimental

**Start from Align, never replace it.** This is a planar flat-floor development package for multiple stationary boxes, sudden appearance/removal, and raw-scan-driven subgoal replanning. The research algorithm remains A-VSGP + KL + NMPC. Read [algorithm changes](PAPER_DIFFERENCES.md) and [offline evidence](results.json) before testing. The verified base remains at `../MentorPiAlign.pyz`.

## Build and validate (no ROS or motors)

From the repository root, with Python 3.10+, NumPy, SciPy and threadpoolctl installed according to `mentorpi/requirements.txt`:

```bash
python3 mentorpi/build.py --verify
python3 mentorpi/stage2b/build.py
bash mentorpi/stage2b/run_tests.sh
```

The experimental builder combines the unchanged baseline modules with the five explicit Python overlays, and archives this delta document. `run_tests.sh` uses the original seven baseline test scripts against the experimental package in an isolated temporary directory and runs the new logic checks and closed-loop scenario matrix. Raw evidence from the recorded run is in `results.json`; reruns write `build_results.json`. For a direct baseline comparison, run `python3 mentorpi/stage2b/tests/scenarios.py --baseline`. The code does not use ROS in these offline tests.

## Lab gate — do not skip dry preview

Download `MentorPiStage2B.pyz` from this branch, copy to `/tmp/MentorPiStage2B.pyz` inside the MentorPi ROS 2 Humble container. Verify the checksum against the recorded value below. Stop past planners and guard, and ensure no alternate command publishers are active. Keep an independent physical motor stop available. Test on a clear, enclosed flat floor with no people, thin hazards, low or overhanging objects, stairs or drops. Keep all people outside the operating area. Use only suitable boxes detectable at laser height; introduce or remove a box using a method that keeps all people outside the motion area (otherwise stop first). Do not use a person as a test obstacle.

Start **unpowered**, with sensors and transforms already running:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 /tmp/MentorPiStage2B.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=1.40
```

Verify stationary calibration, the reported nearest/front range against physical distance, `scan_xy`, subgoal, KL, `replan`, `local_KL`, and compute time. Repeat with a box, then two boxes while stationary. A dry preview does not validate moving registration, actuator response, braking or obstacle avoidance. Abort on inconsistent geometry, timing, scan/IMU/guard faults, or unexpected movement. Do not disable checks to force progress.

Only after the above and an independent low-speed braking/stop verification, use a fresh guard and a supervised powered lab trial. The unchanged guard identifies itself as `Align`; that is its original protocol, not a different package. Guard and planner must both be run from the same experimental archive. Wait for `GUARD_READY`. Use the existing guard `/lab/stop` Trigger service, planner Ctrl+C, and independent physical stop if needed. Powered mode arms automatically after calibration and can resume after bounded replan holds; no one may enter the area while armed.

Suggested sequence (one run at a time; restart guard each run): clear route at 1.40 m; one box at 1.40 m; two suitably spaced boxes at 1.70 m; two boxes at 2.00 m; only then a safely placed sudden box and a removal scenario. Measure actual endpoint, minimum separation, stop distance, runtime and all logs per run. Do not proceed after a safety stop without investigating. Do not increase bounds to force completion. Goals beyond 2.00 m require a separate validated change to the pose-reference and trial envelope.

## Constraints and stop policy

| Limit | Stage 2B |
|---|---:|
| Goal distance | 0.10–2.00 m |
| Forward / lateral command | max 0.20 m/s / zero |
| Yaw rate / heading from launch | ±0.35 rad/s / ±80° |
| Travel / lateral displacement | 2.60 m / ±0.65 m |
| Hard nearest return / connection reserve | 0.252 m / 0.307 m (center to observed return) |
| Powered route elapsed time | 80 s default (2 × expected_time_s) |
| Goal error | <0.04 m estimated |
| Replan retry | up to 2 s with zero command |

Expected terminal protective states include `proximity_hard`, `braking_intrusion`, `replan_exhausted:*`, `motion_mismatch`, `scan_overlap`, `scan_inconsistent`, `time_limit`, `travel_limit`, watchdog, guard and emergency stops. A terminal stop is not automatic restart permission. `target_blocked` / `direct_reopened` indicate geometric changes and may also be caused by ordinary ego-motion; they are not pedestrian identification. `goal_region_capture` means a reachable subgoal inside the same goal tolerance, not a changed requested goal.

## Recorded offline acceptance

51 runs, 17 scenarios × seeds 0, 1, 2 with 2 mm Gaussian scan-range noise; 39/39 designated completion cases reached the unchanged goal tolerance and 12/12 stop cases produced the expected protective stop categories. All seven inherited test scripts and new local-KL, target invalidation, removal, braking and goal-region unit checks passed. The largest simulated ground-truth endpoint error in completion cases was 0.0400 m; smallest sampled box-center distance was 0.3101 m; longest goal-reaching path was 2.554 m; largest heading excursion was 79.07°. Ground-truth and estimator endpoint values are separate in `results.json`. The 10 m distance sentinel indicates no box, not measured clearance. Pi runtime is not established; host-compute timing includes concurrent tests.

The harder second-box insertion/removal case reached the goal for all three seeds after adding the approach envelope and goal-region sampling; Align's paired comparison stopped at `travel_limit` in two seeds. The final controller still exhibited up to nine yaw-rate sign changes above 0.06 rad/s in a 2 m combined case; this count includes intended turns and does not prove or exclude oscillation. A prototype that kept the old target as an extra qualified candidate reduced some target switches but caused a premature `no_progress` stop in a previously passing two-box seed, so it was rejected. The final controller keeps Align's normal switch-distance weighting for valid previous targets only.

Additional stress checks: 9/9 reached the goal, including the three-box layout at 2.00 m (three seeds), combined dynamic cases at 4 mm noise, and selected 6° / 12° left-side missing-beam sectors. The maximum independent endpoint error across all completion cases was 0.0403 m. Reproduce those checks with:

```bash
python3 mentorpi/stage2b/tests/run_stress.py --output stress_results.json
```

## Experimental archive checksum

```text
450194664a6eaa37f56db1d6b91ebfa607511f0c603ac53a2eb56430e55734e5  MentorPiStage2B.pyz
```
