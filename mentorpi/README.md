# MentorPi lab navigation

[Run 2 results](tile_waypoints/run2/) · [Video](tile_waypoints/run2/MentorPi_Run2.mp4) · [Plots](tile_waypoints/run2/plots/) · [Tile waypoint controller](tile_waypoints/MentorPiStage2BTileWaypoints15cm.pyz)

[Waypoint source and verification](tile_waypoints/) · [Previous Stage 2B experiments](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/tree/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi)

## Align single-obstacle baseline

[Hardware trial](TRIAL.md) · [Frozen zipapp](MentorPiAlign.pyz) · [Python source](src/) · [Offline checks](tests/)

The baseline uses a Raspberry Pi running ROS 2 Humble in the MentorPi container. A planar laser scan supplies obstacle returns. An IMU and registration against the initial scan supply the short-range pose estimate. The guard is the sole intended publisher on `/cmd_vel`.

## Verify the baseline

From this directory with NumPy, SciPy and threadpoolctl installed, run

```bash
python3 build.py --verify
bash run_tests.sh
```

The first command checks the SHA-256 digest and compares every archived file with the checked-in source. The suite runs seven offline scripts against the packaged application. It covers timing, yaw integration, guard and adapter callbacks, overlap recovery, rejection of unrelated geometry, and synthetic routes. The adapter uses a stationary scan fixture, so some tests deliberately expect a stall after tracking starts.

`python3 build.py` creates `build/MentorPiDev.pyz` separately. The test runner verifies the frozen build and fails on a source mismatch. Keep experimental changes separate from the baseline.

```text
257c108446c891616754b90f671d1d9487c1ae00365c1ae10cdb2cf42a4096c9  MentorPiAlign.pyz
```

## Stationary preview

Inside the sourced ROS container with the sensors and transforms running, use a copy of the verified archive at the path below. Stop previous trials first. Leave the guard off for this preview.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 /tmp/MentorPiAlign.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=1.40
```

The preview stops after about two seconds of proposals. Check the reported front distance against the physical setup and inspect the subgoal and yaw direction.

## Supervised hardware use

Powered mode starts automatically after calibration and can resume once after a pause. There is no overall powered runtime limit. Use a clear, enclosed, level lab area with an independent physical stop and continuous supervision. Keep people, thin obstacles, edges and drop-offs outside the operating area. The visibility model assumes hazards at least 80 mm wide at scan height. Stop immediately if the motion differs from the intended route.

With other controllers stopped, start a fresh guard in one terminal. Wait for `GUARD_READY | Align` and leave it running. If the guard stops, do not arm.

```bash
python3 /tmp/MentorPiAlign.pyz --guard
```

The next command **enables motion** in a second sourced terminal.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 /tmp/MentorPiAlign.pyz --ros-args \
  -p mode:=route -p enable_motors:=true -p goal_m:=1.40
```

Use Ctrl+C on the planner to cancel. The guard also provides the `/lab/stop` Trigger service. A software stop cannot guarantee control of a separate motor publisher.

## Implementation guide

| Files | Responsibility |
|---|---|
| [robot.py](src/robot.py), [avoid.py](src/avoid.py) | Match `/scan_raw`, `/odom_raw` and `/imu`, check motion and enforce the trial envelope |
| [progress.py](src/progress.py) | Estimate translation, retry low overlap against the starting scan |
| [planner.py](src/planner.py), [route.py](src/route.py) | GP prediction, KL updates and sector selection |
| [nmpc.py](src/nmpc.py), [visibility.py](src/visibility.py), [escape.py](src/escape.py) | Evaluate control sequences, stopping clearance and gaps |
| [route_guard.py](src/route_guard.py), [lab_limits.py](src/lab_limits.py) | Relay commands with a 200 ms maximum lease and enforce limits |

Align limits forward requests to 0.20 m/s and yaw requests to ±0.35 rad/s. Lateral velocity is zero. Heading excursion is limited to 80°, travel to 2.60 m and lateral displacement to 0.65 m. The [historical notes](PAPER_DIFFERENCES.md) retain earlier experimental settings and filenames so the archive remains reproducible. Earlier settings are superseded by the source linked here.
