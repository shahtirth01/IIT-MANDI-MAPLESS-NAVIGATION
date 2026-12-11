# MentorPi sensor-only ROS 2 adapter

This branch consumes the robot's native planar LaserScan and its depth camera's XYZ PointCloud2. The camera driver supplies calibrated depth points. Both inputs use the TF tree at their own acquisition timestamps. Only depth points enter the terrain GP. Planar returns veto cells before footprint inflation. Missing laser returns and space behind the camera supply no ground evidence.

The node publishes JSON diagnostics on `/mentorpi_shadow/decision`. It has no motor publisher. Positive forward speed and yaw rate describe a simulated forward-and-turn motion with zero lateral speed. The controller retains a virtual bicycle model, buffered commands and miniature simulation calibration. The nominal width and length defaults are 0.171 and 0.212 m; measure the assembled chassis. The diagnostic is an offline/shadow proposal, not a validated mecanum controller. It assumes a ground-level body frame, an approximately horizontal laser and a gravity-aligned odometry frame. Each laser scan uses one timestamp. Sensor latency, sensor dropouts, high compute time, manual motion that diverges from proposals and missing rear depth coverage limit interpretation.

## Running and replaying

Use a ROS 2 Humble environment with rclpy, sensor_msgs, std_msgs, tf2_ros, message_filters, and the numerical dependencies in requirements.txt importable by the same interpreter. Python must match the ROS installation. From the repository root:

```bash
ros2 topic list -t
ros2 topic info /scan_raw -v
ros2 topic list -t | grep PointCloud2
python3 mentorpi_shadow.py --ros-args -p scan_topic:=/scan_raw -p cloud_topic:=/ascamera/camera_publisher/depth0/points -p world_frame:=odom -p body_frame:=base_footprint -p goal_x_m:=1.0 -p goal_y_m:=0.0
```

Replace the cloud topic and frame names with those advertised by the running drivers. The goal is an absolute coordinate in the chosen odometry frame. Sensor data QoS is best-effort. Headers must be stamped and frame IDs connected through TF. The default pairing tolerance is 80 ms and maximum accepted input age is 0.5 s. The `cloud_stride` parameter subsamples image rows and columns before conversion. In a second terminal inspect `ros2 topic echo /mentorpi_shadow/decision`. A waiting status means synchronized pairs are unavailable. A transform error identifies the missing frame. A planner refusal is a valid observation.

For replay, record the actual scan and cloud topics plus /tf and /tf_static. Capture any additional dynamic transform sources required by your setup. Play the bag with `ros2 bag play BAG --clock` and launch this node with `-p use_sim_time:=true`. For the first comparison use the same stationary pose and goal with clear floor and a box ahead. Compare depth and laser counts, planner events and callback latency. No ROS runtime or physical sensor bag was available during branch validation.

An `expired_during_planning` event means at least one sensor timestamp exceeded the age limit during computation. The node reports callback time, discards planner state and omits the velocity proposal.
