# MentorPi on a flat laboratory floor

[7–10 m simulations, recovery tests and hardware limitations](LONG_RUNS.md) · [Long-route video](long_results/routes.mp4)

**Simulation evidence only.** The original short-course simulation and ROS adapter share a planner. The new long-course and recovery versions are experimental. Motor output defaults off. The recorded runs use no prebuilt map, Nav2, SLAM, depth data or IMU fusion.

[Four simultaneous runs · MP4](results/demo.mp4) · [All outcomes](results/summary.csv) · [Per-tick traces](results/traces.zip) · [Development failures](results/development_history.csv) · [Separate sensor stress test](results/stress.csv)

![Development trajectories](results/straight.png)
![Held-out trajectories](results/diagonal.png)

## What the evidence shows

| Split | Reachable goals | Blocked cases | Smallest disk gap, conservative |
|---|---:|---:|---:|
| Development, seeds 7, 17, 37, 53, 79 | 25/25 | 5/5 stopped | 9.532 cm |
| Held out, seeds 103, 211, 313, 419, 521 | 20/20 | 5/5 stopped | 9.544 cm |

Five seeds per family. The straight room varies sensor and drive noise only. Other families also vary one or two obstacle coordinates. Held-out geometry templates were defined before tuning and first run after freezing the controller. These are correlated synthetic trials. The result does not estimate a hardware success probability.

Across 55 final trials, 45 goals and 10 stalls. No recorded tracking tick commanded zero translation. Largest successful final error was 3.388 cm. The controller does not prove unreachability. On the sealed wall and 37 cm opening it searched for 25.3–32.2 simulated seconds before stopping for insufficient progress. Some paths oscillated. The required disk corridor is at least 42 cm wide. The narrow development passage is 58 cm wide.

The video replays seed 7 at four times simulated speed. Each plot overlays five paths on the first seed's obstacles. For exact geometry use the layout function with the row's own seed. The vehicle is 21.2 × 17.1 cm with a centered 16 cm planning disk. The auditor subtracts this radius plus half the integration segment length from the midpoint distance to each solid box. This bounds the gap along the continuous straight segment. The 5 cm clearance request is measured outside this disk. The other audit resamples segments at ten subdivisions.

## Reproduction and limits

The entry point in sim.py runs development by default and includes held-out layouts with the argument `test`. Run scripts from lab2d. The results directory contains the committed summaries. Per-run CSVs can be recovered by extracting traces.zip there. audit.py verifies those traces. render.py recreates both plots and the video from the CSVs with Pillow, DejaVu Sans and FFmpeg with libx264. test_lab.py and test_adapter.py use unittest. The latter substitutes in-memory ROS objects. stress.py generates a separate table. Runtime versions here were NumPy 2.3.5, SciPy 1.17.0, threadpoolctl 3.6.0 and Pillow 13.0.0. Pi package compatibility remains untested.

The synthetic scanner uses 504 evenly spaced rays at 10 Hz with independent 3 mm standard deviation noise. Static rectangles, perfect odometry, first-order velocity response of 0.72 per tick and small translational slip. No wheel saturation model, motion distortion, network delay or dynamic people. A 70 s cap applies. Goal capture is 3.5 cm and the plant continues through braking. The planner only receives body-frame returns, pose and goal. Its 8,872 GP updates, 11,251 solves and 5,198 reused commands are actual counts. Timing is host wall time under parallel load. The simulator advances by 0.1 s irrespective of processing time.

Early iterations are separate from the final counts. Version 1 stopped early on all 15 box, stagger and detour trials. Version 2 used exact segment projection and a larger reserve but still stopped on the seed 7 stagger. Version 3 expanded the margin down the ray and lost three passage entries. Version 4 admitted short alignment steps everywhere and stalled twice on detours. The primary selection rule reserves the shortest alignment step for constrained openings or goal approach. The history table includes all 96 preliminary outcomes.

## ROS 2 Humble adapter

robot.py defaults to no motor publisher and a zero relative goal. The start pose defines the forward_m and left_m axes. enable_motors is read only at startup. The adapter needs fresh /scan_raw, /odom and /imu with sensor QoS. IMU is only a timestamp heartbeat. Laser TF is looked up at acquisition time. The odometry child must match base_frame (default base_link). The planning disk assumes that frame is centered. A missing transform or mismatched frame can prevent startup. /lab/decision carries JSON diagnostics.

The software rejects stale or future stamps, receipt ages above 250 ms, inter-sensor skew above 150 ms, poor return coverage, excessive speeds and conflicting velocity publishers when enabled. The translational norm limit is 0.10 m/s and yaw limit is 0.15 rad/s. /lab/stop (Trigger) and /lab/estop (Bool true) latch a stop until restart. The watchdog checks every 20 ms and expires within 200 ms of the last accepted command or earlier at data expiry. The service and topic run on the executor and can be delayed during computation. A process crash, frozen host or disconnected transport can prevent zero delivery.

Physical validation remains open. Confirm TF, clock, stream rates, odometry axes, actual lateral command support, exclusive motor topic, braking distance, controller timeout and independent physical stop under lab supervision before considering motion. A planar scan can miss low objects, elevated obstacles, glass, thin features and drop-offs. Restrict the intended demonstration to an enclosed, level, surveyed area with stationary scan-height obstacles. The planner cannot certify hardware clearance from sampled rays.

## Sensor stress results

[Initial stress failures](results/stress_before.csv) · [Same seeds after correction](results/stress.csv) · [Fresh seeds after correction](results/stress_fresh.csv)

The independent stress harness uses an assumed inverted laser 12 mm behind the base origin, 2.5% random no-returns, an extra 6 mm of range noise, 3 mm and 0.005 rad pose noise, and a slower response coefficient of 0.5. The laser offset and noise are test assumptions. The harness uses the adapter's scan projection with synthetic messages. It estimates post-stop position by summing residual translational velocity with fixed yaw. It bounds residual coast length separately for clearance.

The original controller returned blocked on passage 807, passage 908 and door 807, where a widening clearance reserve left no available ray. After the original held-out evaluation, a fallback was added only when every candidate was rejected. It checks a short segment against a fixed 25 cm center-to-return distance, leaving 9 cm beyond the planning disk. All other checks remain active.

All 24 post-change stress runs declared goal. Under a stricter check of estimated resting position, **22/24** finished within 3.5 cm, including 11/12 on fresh seeds. Door 1009 ended at 3.60 cm and box 1811 at 3.62 cm. These two misses illustrate sensitivity to pose noise and residual coast. Minimum conservative clearance in these runs was 9.76 cm. The fresh cases use the same four families with new seeds. They are excluded from the 55-run table.

A full rerun after the fallback reproduced all 55 original trajectories, commands and decisions exactly, excluding host timing. The archive retains the original timing measurements.
