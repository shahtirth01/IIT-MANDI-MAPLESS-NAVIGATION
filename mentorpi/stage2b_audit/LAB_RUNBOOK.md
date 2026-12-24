# IIT Mandi — two-hour lab checklist

Use the single LabAudit archive and matching guard. Align remains the successful one-obstacle fallback. This is an experimental offline-validated candidate, not a hardware-certified controller.

## 0–15 min — command path and setup

- Test only with boxes on flat unobstructed floor and ample room either side. No people in the operating area or used as obstacles. Have an independent physical stop and a separate stop terminal available. Keep the robot stopped during setup.
- Source the same ROS 2 Humble environment used in the successful trial, then inspect:
  ```bash
  ros2 topic info /scan_raw
  ros2 topic info /imu
  ros2 topic info /odom_raw
  ros2 topic info /ros_robot_controller/set_motor -v
  ros2 topic info /cmd_vel -v
  ```
- The direct motor topic must have exactly one publisher, expected /odom_publisher. If /hand_gesture or another competing application is present, stop that confirmed application through its normal launch/service/process controls and verify the count again. Do not kill the controller, odom_publisher, guard or LiDAR. A supervisor may relaunch a conflicting process. The guard refuses nonzero traffic with a conflicting publisher count; stopping the planner alone cannot stop another direct publisher.
- Start a fresh guard in a dedicated terminal:
  ```bash
  python3 /tmp/MentorPiStage2BLabAudit.pyz --guard
  ```
  Expected: GUARD_READY. /cmd_vel should have only avsgp_guard publishing. For an emergency ROS stop, in the separate terminal:
  ```bash
  ros2 service call /lab/stop std_srvs/srv/Trigger '{}'
  ```
  A physical stop is independent of ROS and remains required.

## 15–30 min — stationary preview, clear lane, regression

```bash
python3 /tmp/MentorPiStage2BLabAudit.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=1.4
```
Expect calibration, hold_startup, tracking proposals then time_limit after roughly 2 seconds of proposals; actual robot motion must remain zero. Confirm single box left/right proposals in stationary preview if practical.

Only after verifying the independent stop, correct motor graph, scan/IMU and clear supervised operating region, use the powered route entry. Start a fresh guard for each powered run. The following starts motion automatically after valid calibration and accepted proposals; never invoke around people.

```bash
python3 /tmp/MentorPiStage2BLabAudit.pyz --ros-args \
  -p mode:=route -p enable_motors:=true -p goal_m:=1.4 \
  2>&1 | tee /tmp/labaudit-140.log
```
First run on a clear lane; then a single stationary box with adequate clearance. Confirm actual position and no contact. If a hard stop or anomalous motion occurs, stop testing and inspect the logs. Do not defeat guards.

## 30–90 min — target demonstration

- If regression is successful, test two stationary boxes at 2.0 m, first staggered with generous clearance. Use identical command with goal_m:=2.0 and separate log filename. Test mirror layout only after successful first run.
- Test box insertion well outside the current stopping corridor, with boxes placed safely and no person stepping into the path. Removal should reopen the original goal connection. Treat a protective stop as correct when intrusion enters the stopping tube. Do not force continued movement.
- Repeat the successful configuration; require at least two repeatable runs before expanding to three boxes.

## 90–120 min — three boxes, evidence and shutdown

If previous tests succeed, use three stationary boxes with generous passages at 2.0 m. Collect final STOP lines, goal estimate, independent measured endpoint, minimum observed clearance, video and any abnormal motion. Do not exceed the 2 m goal release. If feasible, record synchronized /scan_raw, /imu, /odom_raw and /lab/decision on a separate laptop to avoid Pi recorder overhead. Keep logs for any failure; restart the guard per run, not the entire setup. Stop safely at the deadline.

Terminal safety reasons (proximity_hard, braking_intrusion, motion_mismatch, watchdog, scan_unobservable, scan_overlap or other unverified motion) are not warnings to ignore. hold_replan:<reason> is a bounded stopped verification, not permission to push the robot. Persistent replan failure becomes replan_exhausted:<reason>.
