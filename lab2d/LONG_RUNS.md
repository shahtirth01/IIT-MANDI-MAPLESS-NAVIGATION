# MentorPi · long laboratory runs

[Video at 10× simulation speed](long_results/routes.mp4) · [Trajectory comparison](long_results/paths.png) · [Recovery comparison](long_results/recovery.png)

**Simulation and stationary evidence only.** The stock ROS adapter still requires full scan coverage. The directional checker has no motor publisher. Wall following and reverse are confined to the recovery simulator. The 30 cm wall test cannot establish that a long course is ready.

## Long-range controller

The planner sees pose, a relative goal expressed in the odometry frame and current laser returns. No prebuilt world geometry is supplied. CorridorPlanner uses GP/KL adaptation, subgoal selection and the original 15-step shooting controller. On every cycle it checks angular gaps over 4° against the leading half of the circular footprint, including parallax and 5° extra allowance. A gap overlapping the candidate velocity, previous command or supplied measured velocity vetoes the motion. Rotation with gaps and reverse are rejected. This assumes a centered circular footprint and fixed laser mounting. Unknown sectors may hide objects and the model is incomplete for stopping dynamics.

| Suite | Outcomes |
|---|---|
| [Development](long_results/development.csv) | 12/12 goals. Three seeds each for 7 m with two boxes, 8.5 m and 10 m with three boxes, and 10 m clear. |
| [Challenge](long_results/challenge.csv) | 6/6 goals through alternating barriers and 3/3 through three boxes with random dropout. Drift caused three position misses. Beam loss, a new forward gap and a sealed route each caused a stop. |

The 21 successful runs had no zero-translation tracking ticks. The smallest continuous disk gap bound was 9.799 cm. The three 7 m misses finished 10.50–10.62 cm from goal despite reporting arrival in odometry. Their position estimates added 1% longitudinal and 0.4% lateral bias per metre. The sealed case stopped when a rear gap entered the required direction, without proving the route impossible.

In the 10 Hz ray caster, 504 beams start 12 mm behind the center. Static boxes, 3 mm range noise, 12 m range limit, first-order velocity response 0.60 per tick and 0.09 mm translational perturbation per tracking step. Rear dropout masks ±8° around the rear axis. Sparse means 2.5% independent dropout per beam. Loss rejects 60 beams at tick 50. Forward removes ±5° at tick 50. Blind introduces the rear mask after tick 120. The auditor subtracts the 16 cm disk radius and half the step length from midpoint distance to solid geometry. It includes a final zero-command coast and checks a 3.5 cm true terminal tolerance. Host execution is not real time. No run demonstrates how a Raspberry Pi meets the control deadline.

## Recovery controller

The five modes in recovery.py are explicit. TRACK_GOAL enters AVOID_SUBGOAL on a lateral target. It penalizes opposite-side choices for 30 ticks and holds the mode at least 22 ticks before normal exit. Failed targets are penalized for 650 ticks. Short-term occupancy uses only recent positive detections transformed by pose, with 25 mm lateral expansion. The experiment uses odometry and no IMU fusion.

WALL_FOLLOW follows a tangent to the nearest return and regulates distance. It is entered on stalled progress, a laterally escapable blockage or completion of a retreat. Normal exit requires at least 20 ticks, three clear direct-path checks and 4 cm improvement over the stored hit distance. BACKTRACK uses breadcrumbs spaced about 4 cm apart, requiring fresh clear segments and no >4° gaps. Trials allow at most two retreat attempts, with 0.85 m and 1.25 m displacement targets. Missing rear information forbids retreat. SAFE_STOP latches on goal or failure. This is a local heuristic and may still pick the longer wall side or fail.

The initial prototype exhausted its recovery budget at the wall and U-trap. Preventing accidental negative forward velocities outside BACKTRACK and preferring a lateral escape corrected those trials. The preliminary summary logger also failed after writing traces because it read the new mode field as time. The corrected logger uses the timing column. Early trace outcomes are in [development notes](long_results/iterations.csv).

[Recovery runs](long_results/recovery.csv) use two seeds across seven scenes and two sensor faults. Ten reached goal, two stopped for hidden rear sectors and two stopped on injected scan failures. Both 22% lateral-slip trials stopped early, one on an occupied buffer and one on an obstructed retreat. In the slip model odometry integrates commanded drive response while the physical plant delivers 78% of lateral displacement.

[Slip-aware follow-up](long_results/robust.csv) checks both nominal lateral motion and 70% response in the NMPC horizon. The expanding subgoal radius increases from 26.2 to 29.7 cm and the horizon check adds 1 cm. All three slip cases reached goal including a new seed. The other three regression cases also reached goal. This combines two changes and cannot isolate the benefit of either. Some 95th percentile computation times exceeded 100 ms under parallel load. This mode solves on each tick, without stored control reuse.

[Additional cases](long_results/robust_fresh.csv) with seed 449 reached the 7 m goal in the full-visibility pocket, wall and rear-gap two-box scenes. The hidden rear, mid-run front gap and low scan quality trials each stopped. These are targeted regressions on known layout families.

## Stationary recordings and handoff

Across the 120 recorded scans the directional controller proposed movement on 30/30 right-side obstacle scans and 28/30 short wall scans. Two wall scans failed quality. All 30 open-room and 30 front-obstacle scans vetoed the long launch because an unknown sector intersected the intended leading area. Both 7 m and 10 m queries gave these same counts for the three non-wall recordings. These are repeated evaluations of the same scans. Recordings lack motion and timestamps. No operational confidence can be inferred from the synthetic success rate.

route_check.py runs a stationary diagnostic over a maximum of 60 distinct scans or 15 s. It checks frame names, mounting, freshness, skew and odometry twist. It reports candidates rather than publishing them. The separate --measure mode passively records /cmd_vel and /odom for 20 s while an operator independently supervises a single translation. The command integral assumes a maximum 200 ms hold. Compare the output to actual floor displacement measured independently. Wheel odometry cannot measure slip by itself. Neither mode enables motors.

Before autonomous trials, check the physical stop and base timeout, command exclusivity, supervised short forward, lateral and reverse motions, floor measurements, full rear visibility and braking room. Start with 30 cm and then 1 m. Do not use the simulation-only recovery code on hardware. A gap on the approach is a stop reason. A free-looking floor does not establish coverage.

## Reproduction

Within lab2d, long_run.py generates development and challenge traces. recovery_runs.py generates the three FSM batches. verify_routes.py takes the summary CSV paths for independent checks. route_video.py and recovery_plot.py regenerate the plots and 10× video. The station monitor can be packaged as a Python zipapp with entry point route_check:main from route_check.py, motion_audit.py, robot.py, planner.py, corridor.py and replay_scans.py. Its offline --replay option takes the original three-scene ZIP followed by the wall JSON. No raw lab scans are committed.

Independent sequential reruns of the slip-aware 7 m triple-box trial (449) and U-shaped trial (163) reproduced every recorded trajectory and decision field except runtime. Their host p95 computation times were 26.89 ms and 32.23 ms. These are separate from parallel timings and cannot predict Raspberry Pi performance.

[All 55 simulation traces](long_results/traces.zip)
