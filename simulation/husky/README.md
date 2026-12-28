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
| Actual settled goal error (independent Gazebo evaluator) | 0.104 m |
| Requested tolerance | 0.05 m (not met) |
| Start/settled receipt simulation timestamps | 147.884 / 214.621 s |
| Duration including settling | 66.737 simulation seconds |
| Controller terminal state | goal_reached |
| Sampled console decision rows | 65 |
| Nonzero solve-time samples | 58 |
| Median / p95 / max reported solve time (sampled) | 220.55 / 307.59 / 442.4 ms |

The video review showed detours past the obstacles, return toward the final goal, and a stationary finish, with no obvious collision in inspected frames. This is visual evidence only, not certified minimum clearance or contact-free behavior. The exact executable passed 39/39 targeted offline regressions; one successful run is not a statistical reliability claim. Earlier clearance deadlock and localization limitations remain open. No V2.7 recovery changes are included.

SHA-256 of frozen executable: `ce6a3789ef16182f0eaf087d2adeb3adb9c044c5394c89b8ddcb86103dc8af64`.

## Selected plots

The provided Test 12 console log is the source for all six charts below. It is sampled output, not full-rate telemetry. No simulated replacement measurements are plotted. Commanded velocity is not measured velocity; subgoals are selected targets, not robot path; solve_ms is not end-to-end sensor latency. The -1 goal-reached sentinel is treated as missing rather than zero.

- [Linear velocity](plots/01_linear_velocity.png)
- [Angular velocity](plots/02_angular_velocity.png)
- [Estimated remaining goal distance](plots/03_goal_distance.png)
- [Reported planning latency](plots/04_planning_latency.png)
- [Recorded KL divergence](plots/05_global_kl.png)
- [Selected subgoal locations](plots/06_selected_subgoals.png)

Reproduce the charts with NumPy and Matplotlib:

```bash
python3 plot_test12_console.py test12_console.log --out plots --csv test12_console_samples.csv
```

The full Test 12 JSONL navigation, CSV ground truth and raw scan file were not supplied for this commit. For future full-rate plots, the separate post-processing script `husky_plot_results.py` accepts these files:

```bash
python3 husky_plot_results.py --nav test12_navigation.jsonl --truth test12_ground_truth.csv --scan test12_scan.jsonl.gz --goal 15 5 --out full_plots
```

Actual XY trajectory, NMPC objective, raw LiDAR, measured velocity, localization drift and sensor delays need those files. No plots from stalled runs or experimental V2.7 are included.
