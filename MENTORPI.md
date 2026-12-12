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


## Planner and fusion handoff after the flat-floor session

The default body dimensions are 0.212 m long and 0.171 m wide. Both planning adapters use the greater of the centered body half-diagonal and the configured planning radius (0.16 m by default, from the lab costmap setting). This assumes the assembled footprint is centered on base_footprint. Measure the farthest wheel, bracket and sensor projection from that origin on the assembled robot to confirm coverage. The additional footprint clearance remains 0.05 m. A 0.42 m opening is the geometric minimum for this disc. Flat proposal checks add a further 0.015 m reserve and a sampled sweep allowance.

The [seed-7 generated-map audit](review-evidence/mentorpi-profile/map-geometry-seed7.csv) re-evaluates the existing sampled passage through gate centers with this profile. Fifteen layouts retain a clearance witness, three contain undersized slots (15, 17, 19), and two have an uncertified witness (14, 16). This audit uses offline map geometry. The online planner still receives local observations and a goal. Ground-truth traversals, tire contact and sensing coverage are separate questions.

The fusion handoff currently takes stamped camera XYZ and planar LaserScan with frame IDs and timestamped transforms. Depth returns supply measured ground samples, planar hits veto cells, and unknown ground stays unsupported. A future fused grid needs to distinguish observed traversable ground, occupied or unsafe ground, and unknown ground. Preserve acquisition times and frames. Never encode a missing beam or an unobserved depth cell as measured floor.

For the flat-floor diagnostic, a 5 cm high patch 28 cm ahead is still capable of vetoing a proposal. Its cause needs synchronized clear-floor and real-obstacle observations plus a floor reference. Both corrected and uncorrected heights are logged by the existing adapter. A reported pitch offset of about 6 degrees can independently exceed the flat-mode 5 degree tilt limit. A stale TF or sensor pair prevents interpreting either result.

The planar-only planner now reports forward_sector_beams, forward_invalid_beams and forward_rejection when it evaluates scan coverage. An early pose veto or insufficient scan ends the check before those fields exist. A global invalid count alone does not identify a blocked corridor. Reusable prior beams are diagnostic only. The current planar guard rejects commands using reused beams.

The fused flat diagnostic and its guard share 0.05 m/s forward and 0.15 rad/s yaw limits. They allow independent yaw and use zero lateral speed. The reported raised-wheel test establishes wheel rotation at 0.05 m/s. Ground speed, stopping distance and the expiry of stale command-based odometry still need independent measurement. The fused relay continues to reject attempts to arm. Treat a proposal, a relay acceptance, measured body motion and a physically measured final goal distance as four distinct observations.

### Terrain-method runs and trajectory retention

The fused terrain shadow uses the paper schedule and segment-based subgoal cost recorded in [the methodology audit](PAPER_DIFFERENCES.md#paper-method-terrain-evaluation-december-12). The surveyed flat-floor detour remains a separately named diagnostic. Archive all attempts with the terrain replay entry point, including immediate stops. The [December 12 archive](review-evidence/mentorpi-paper/trajectories.zip) covers 20 generated arenas and 10 reconstructed atlas panels, each with seeds 7 and 47291. Seed 47291 was previously evaluated and is a replay seed here.
