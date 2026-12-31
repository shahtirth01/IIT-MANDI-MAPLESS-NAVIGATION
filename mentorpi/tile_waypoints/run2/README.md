# MentorPi Run 2 · Two-waypoint lab trial

[Watch or download the lab video](MentorPi_Run2.mp4) · [Read the eight-page report](MentorPi_Run2.pdf) · [Tested controller](../MentorPiStage2BTileWaypoints15cm.pyz)

The robot started at (0, 0) facing forward. Each tile measures 0.60 m, with +X to the right and +Y forward. The planner registered both arrivals and the guard stopped with `planner_end scan_goal_estimate`. The silent MP4 retains all 3,917 original frames at 832 × 464 pixels (about 60 fps). The video stream was copied without re-encoding.

| Target (tiles) | Onboard estimate (tiles) | Estimated offset |
|---|---|---:|
| (5, 5) | (4.935, 4.995) | 3.91 cm |
| (5, 8) | (5.059, 7.971) | 3.95 cm |

The estimated path was 7.50 m over 53.62 seconds from first proposal to stop. The direct route through both targets measures 6.04 m. The camera recording provides no calibrated ground truth for physical localization error or clearance.

![Estimated trajectory and both waypoint arrivals](plots/01_route.png)

## Timing and interpretation

Tracking computation took 20.85 ms at the median and 29.31 ms at the 95th percentile. Median LiDAR sample age just before command issue was 132.16 ms, including computation. The command-to-IMU yaw correlation peaked near 85 ms. Combining these gives a rough 217 ms angular response estimate. No direct end-to-end measurement was available.

The linear and angular odometry alignment peaks of 5 and 15 ms are shorter than the roughly 20 ms odometry sampling interval. They do not establish physical motor delay. The planner logged 500 solves, 19 control reuses and 486 GP updates. The recorded cost terms describe subgoal selection. The full NMPC objective was unavailable.

## Figures

1. [Route and waypoint estimates](plots/01_route.png)
2. [Subgoal selection](plots/02_subgoals.png)
3. [Obstacle proximity and planning margins](plots/03_proximity.png)
4. [Linear and angular velocity](plots/04_velocity.png)
5. [Response delay estimates](plots/05_response_delay.png)
6. [Computation and sensor timing](plots/06_timing.png)
7. [KL divergence](plots/07_KL.png)
8. [Subgoal score and NMPC feasibility](plots/08_planning.png)
