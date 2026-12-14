# Stationary MS200 replay

A 1 m forward goal and a stationary pose were used for all scans. The recorded transform places the LiDAR 12 mm behind the base origin with identity rotation. The ZIP contained 30 scans per scene, without headers, odometry or IMU. These scans cannot test stale_or_skew, velocity tracking, stopping distance, actual clearance or goal completion.

| Scene | Median nearest base distance | Proposed initial direction | Directional hold | Installed controller hold |
|---|---:|---|---:|---:|
| Clear | 1.376 m | Straight 30 | 30 | 30 |
| Front obstacle | 0.527 m | Left 4, right 26 | 29 | 30 |
| Right obstacle | 0.440 m | Straight 30 | 0 | 30 |

These are independent starts, recorded as cold in the output. The stream rows repeat the same scans in file order with planner memory and a fixed pose. In stream mode all 30 frontal proposals went left and 28 triggered a directional hold. Direction can depend on which scan arrives first. Do not interpret the 180 rows as independent trials.

The clear recording has a persistent 9.12–10.19 degree gap crossing the forward axis in the sensor frame. The median bracketing returns are 9.54 and 10.68 m. With the front obstacle the sector has actual close returns. A distance or surface effect is plausible. The data cannot determine what lies inside a missing sector.

replay_scans.py accepts the three-file ZIP as a positional argument. Without an archive it listens to /scan_raw for up to 30 stationary frames or 15 seconds and prints independent proposals. There is no actuator publisher. Use only with the measured mounting and stationary robot. The scanner data and per-frame results are kept out of GitHub.

The diagnostic uses the same GP and NMPC after separating the global gap check. It evaluates the first pure translation only. The unknown angular intervals above 4 degrees are expanded by asin(0.012 / 0.236) for parallax. Any overlap with the leading half of the disk results in hold_unknown. Rear-only gaps are reported separately. Mixed rotation or zero translation returns hold. This is an experimental geometric classification, without a guarantee for curved motion, residual velocity, thin objects or sensor faults. The installed robot.py path retains its previous full-scan veto, raw proximity checks and disabled output default.

A useful next control is a wide matte surface about 1.5–2 m ahead, beyond the test goal. Keep the robot fixed and compare the missing sector with and without that surface.

## Wall test, 30 cm goal

wall_replay.py takes the single JSON array recorded by the lab scanner and writes wall_results.csv. Scan indices start at one. Cold starts and sequential replay use the same 30 stationary frames. A failed quality check is logged without a proposal and resets offline history for the next frame. This does not mimic live restart or release a latched stop.

The baseline rejected 28 scans for angular coverage and two for quality. Frames 10 and 14 supplied 449/502 and 451/502 valid ranges. On the other 28, all gaps above four degrees were behind the proposed translation under the offset-aware directional test. The preview selected the 30 cm target straight ahead, with 4 cm/s initial speed and zero lateral or yaw command in every independent start. The lowest distance to an observed return after subtracting the planning radius over the proposed segment was 40.6 cm. Missing returns are unknown. No motion, timing or braking test was performed.
