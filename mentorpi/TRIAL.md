# Single-obstacle lab trial · 17 December 2026

The operator confirmed that MentorPi moved smoothly around the box without contact and returned toward the original goal line. This is one completed hardware trial with the frozen [Align application](MentorPiAlign.pyz).

## Setup and outcome

The trial used a MentorPi Mecanum, planar LiDAR and IMU on a flat lab floor. The intended setup placed a roughly 20 cm wide box about 55 cm ahead with space on either side. Exact obstacle placement was not independently surveyed. The controller operated without a global map, Nav2, SLAM or depth-camera input.

| Quantity | Value |
|---|---:|
| Requested goal in start frame | (1.400, 0.000) m |
| Last estimated position | (1.370, −0.022) m |
| Estimated distance to goal from rounded coordinates | 0.0372 m |
| Estimated heading at stop | 0.637 rad (36.5°) |
| Elapsed time from first proposal | 22.1 s |
| Solver calls / reused controls | 172 / 45 |
| GP updates / subgoal switches / hold resets | 151 / 9 / 10 |
| Stop reason | `scan_goal_estimate` |

The controller accepted position within 4 cm. It did not require a final heading of zero. The Euclidean position error is the square root of 0.030² + 0.022² metres squared.

## Evidence

The following two lines are the final planner output supplied by the operator.

```text
motors True scan_goal_estimate left vx_vy [0.0, 0.0] wz 0.0 heading 0.637 scan_xy [1.37, -0.022] front_m 6.030763887273028 subgoal None KL 2.5437355503946364 control None max_gap_deg None gap_bearing_deg None compute_ms 5.65 margin_m None
STOP reason= scan_goal_estimate tracking_started= True seconds_since_first_proposal= 22.1 solves= 172 reused= 45 gp_updates= 151 subgoal_switches= 9 hold_resets= 10
```

No synchronized raw recording of this run, external distance measurement, minimum physical clearance or repeated-trial success rate is available here. The stationary fixture in the test suite is from a different recording.
