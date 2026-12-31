# MentorPi tile waypoints

[Run 2 results](run2/) · [Lab video](run2/MentorPi_Run2.mp4) · [Tested package](MentorPiStage2BTileWaypoints15cm.pyz)

The robot starts facing +Y, with +X to its right. Run 2 used absolute tile coordinates (5, 5) and (5, 8) on a 0.60 m grid.

## Source guide

| Module | Responsibility |
|---|---|
| [tile_route.py](src/tile_route.py) | Convert tile coordinates into route legs |
| [avoid.py](src/avoid.py) | Advance waypoints and coordinate recovery |
| [route.py](src/route.py) | Evaluate subgoals and check goal clearance |
| [planner.py](src/planner.py) and [nmpc.py](src/nmpc.py) | Perception and predictive control |
| [robot.py](src/robot.py) and [route_guard.py](src/route_guard.py) | ROS 2 integration and command supervision |

The [source directory](src/) contains the 13 modules specific to this package. It shares [the entry point](../src/__main__.py) and [visibility checks](../src/visibility.py) with Align. Use the packaged executable for deployment. [Shadow](MentorPiShadow.pyz) is a separate observation and comparison tool.

## Offline verification

From the repository root, compare all 15 modules with the frozen archive and compile them without starting ROS or sending motor commands.

```sh
python3 mentorpi/tile_waypoints/verify_source.py
```

[Historical Stage 2B sources and offline tests](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/tree/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi)
