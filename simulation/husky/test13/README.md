# Test 13 · Husky V2.7 in Gazebo

[Navigation report](Test13.pdf) · [Delay report](Test13_Delays.pdf) · [Navigation plots](plots/) · [Delay plots and CSV data](delay/)

Husky reached (15, 5) m within the 0.20 m tolerance. Gazebo recorded a settled error of 0.156 m after 75.83 simulation seconds and 23.59 m of travel. The saved world contains 11 static obstacles. The executable in the parent folder belongs to Test 12.

![Gazebo trajectory](plots/01_trajectory.png)

## Timing

The scan archive recorded 16 late plans across 456 decisions through first goal detection. Across 409 timed solves the median was 322 ms and the 95th percentile was 570 ms of wall time.

![Linear and angular delay estimates](delay/01_response_delay.png)

The estimated lags were 420 ms for linear speed and 350 ms for yaw rate in simulation time. These are peak correlations between scan-indexed commands and measured velocities. They include planning time. Publication timestamps were unavailable, so actuator delay remains unknown.

## Contact status

The recorded chassis collision box is 2.9874 m long. Its planar projection suggests possible contact near the first cube and sphere. The full sphere projection can overstate overlap. No contact trace was available, so this run establishes goal attainment only.
