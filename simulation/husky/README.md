# Husky mapless navigation — V2.6 frozen baseline

This is the exact executable used in successful long-range navigation Test 12 on ROS Noetic / Gazebo Classic 11 (Ubuntu 20.04). It preserves the MentorPi-inspired A-VSGP, RBF, KL novelty, adaptive subgoal selection and joint NMPC approach. Uses 2D LiDAR, IMU and wheel/EKF odometry; no SLAM, Nav2, depth, or ground-truth feedback to controller. Simulation only.

## Run

With Husky and sensors running, set up the same obstacle environment and unpause physics. Use the evaluator in one terminal before starting navigation in another.

```bash
python3 husky_avsgp_v2_6_diagnostic.pyz evaluate --goal 15 5 --model husky --tol 0.05 --out test12_ground_truth.csv
```

```bash
python3 husky_avsgp_v2_6_diagnostic.pyz run --goal 15 5 --set goal_tol=0.05 cem_iters=2 cem_elites=3 loc_candidate=false log_path=test12_navigation.jsonl scan_log_path=test12_scan.jsonl.gz
```

The goal is in the start frame (forward, left). Leave the experimental localization candidate disabled. The V2.6 optional scene recorder has a known Pose/quaternion bug; do not enable it in this frozen executable. ROS contact telemetry was not available in the recorded trial.

## Test 12 evidence (28 Dec 2026)

| Metric | Recorded value |
|---|---:|
| Requested goal | (15, 5) m |
| Requested straight-line distance | 15.811 m |
| Final measured position | (15.06346, 4.91671) m |
| Actual goal error (Gazebo trajectory, final matched instant) | 0.10471 m |
| Requested tolerance | 0.05 m (not met) |
| Start / evaluator settled receipt timestamps | 147.884 / 214.621 s |
| Duration including settling | 66.737 simulation seconds |
| Actual travelled distance over matched interval | 18.235 m |
| Final raw EKF position error | 2.45389 m |
| Final corrected position-estimation error | 0.16245 m |
| Corrected position RMSE | 0.07736 m |
| Final yaw estimation error | +0.452 degrees |
| Decisions / raw scan frames | 538 / 538 |
| Ground-truth matches | 537 (maximum nearest receipt-time skew 12 ms) |
| Nonzero solve-time samples | 415 |
| Median / p95 / max solve time | 221.60 / 298.91 / 442.41 ms |
| Median / p95 / max wall time before publication | 237.30 / 330.06 / 664.54 ms |
| Peak Gazebo translational / angular speed magnitude | 0.626 m/s / 1.024 rad/s |

Controller reported goal_reached, but the true 5 cm tolerance was not met. The pose-estimation error and endpoint goal error are distinct metrics. The observed peak speed magnitudes exceed the nominal command caps (0.4 m/s, 0.8 rad/s); this is an execution-dynamics issue to investigate, not evidence that the command caps were changed.

The finalized scan decisions show 414 tracking, 51 measured-braking clearance stops, 27 measured-braking visibility stops, one execution-stall replan, one late plan and 44 terminal decisions. A stop count is a per-decision count, not the number of distinct events. The video shows detours, return toward the destination and stationary finish, with no obvious collision in inspected frames. This is visual evidence only, not certified contact-free behavior or minimum clearance. Earlier clearance deadlock and localization limitations remain open. No V2.7 recovery changes are included. The frozen executable passed 39/39 targeted offline regressions.

SHA-256 of frozen executable: `ce6a3789ef16182f0eaf087d2adeb3adb9c044c5394c89b8ddcb86103dc8af64`.

## Seven selected plots (actual Test 12 telemetry)

- [Trajectory and adaptive subgoal selection](plots/07_subgoal_selection_xy.png)
- [Raw LiDAR range history](plots/23_lidar_scan_history.png)
- [NMPC objective](plots/04_nmpc_cost.png)
- [Linear velocity](plots/01_linear_velocity.png)
- [Angular velocity](plots/02_angular_velocity.png)
- [Position-estimation error](plots/21_position_error.png)
- [Planning runtime and sensor sample ages](plots/11_planning_latency.png)

Finalized decision records are merged by simulation timestamp with navigation logs; evaluator samples are aligned in the start frame. Ground-truth time-series plots are restricted to the recorded controller interval. Gazebo speed fields are magnitudes (not signed), while commands and estimator velocities are signed. Planning runtime is measured in wall time, sensor sample ages in simulation time; neither is an end-to-end actuation delay. Missing NMPC costs are gaps. LiDAR displays recorded range, capped at 8 m for readability, not an inferred GP posterior. GP posterior uncertainty was not recorded; obstacle scene/contact was not recorded, so the trajectory plot does not invent obstacle outlines. See [plot manifest](plots/plot_manifest.json) and [trace audit](test12_audit.json).

Reproduce the plots with NumPy and Matplotlib from the original experiment files:

```bash
python3 husky_plot_results.py --nav test12_navigation.jsonl --truth test12_ground_truth.csv --scan test12_scan.jsonl.gz --goal 15 5 --out plots --research-only
```

The original large telemetry files are retained separately, not committed, to keep the repository focused. SHA-256 of inputs:

- test12_navigation.jsonl: `cda95c7dd0adb37f1f333033242dc32910013d5ecb3fbea3a63a6ae69b2f96f5`
- test12_ground_truth.csv: `07ee137d58bf7f60ee5b3c3e4084587b7601037c7657198e07f243f4ea1019ff`
- test12_scan.jsonl.gz: `cb6bdeb300416674860782d2cd6bedab02f09797ef919c180382917d20ce47a6`

The archived console log is a sampled record of the same successful run; the prior console-only plots are superseded.

## Test 13 · V2.7

[Custom-world navigation results, latency and response delay](test13/)
