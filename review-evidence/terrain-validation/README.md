# Frozen-threshold terrain evaluation

The [frozen simulator revision](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/commit/5a963f36bda4a1f7fb792c63f1b2cb1e032767a4) produced the 158-run matrix. Eighteen replay the nine historical blocked retreats under the original and revised rules. Ninety compare three controllers on ten new maps using seeds 7–9. Fifty isolate five changes from the revised adaptive reference on seed 7 across those maps. The scan, odometry and memory experiments each vary one setting. The same seeds drive sensor noise in each matched run; changing acquisition may change which beams receive each draw.

KL remained 375. The footprint clearance requirement remained 5 cm. Maps 17 and 19 have no through-route under that rule. Other maps have a geometric clearance witness. All timings in this matrix were collected concurrently.

| Controller | Goals on eight admissible maps | Goals on the two slots | Below 5 cm across all 30 | Minimum bound |
|---|---:|---:|---:|---:|
| adaptive | 16/24 | 0/6 | 0 | 6.48 cm |
| continuous | 14/24 | 0/6 | 0 | 6.71 cm |
| pid | 10/24 | 0/6 | 0 | 6.45 cm |

| Map | Adaptive goals | Continuous goals | PID goals |
|---|---:|---:|---:|
| 11 | 3/3 | 3/3 | 3/3 |
| 12 | 3/3 | 3/3 | 2/3 |
| 13 | 3/3 | 0/3 | 0/3 |
| 14 | 3/3 | 3/3 | 3/3 |
| 15 | 0/3 | 0/3 | 0/3 |
| 16 | 2/3 | 2/3 | 0/3 |
| 17 | 0/3 | 0/3 | 0/3 |
| 18 | 0/3 | 0/3 | 0/3 |
| 19 | 0/3 | 0/3 | 0/3 |
| 20 | 2/3 | 3/3 | 2/3 |

## Adaptive paired comparisons at seed 7

| Variant | Goals across ten | Status differences from revised | Below 5 cm |
|---|---:|---:|---:|
| legacy | 5/10 | 0 | 0 |
| revised | 5/10 | 0 | 0 |
| raw | 6/10 | 3 | 0 |
| drift | 5/10 | 1 | 0 |
| tilt | 5/10 | 2 | 0 |
| memory | 5/10 | 0 | 0 |

The raw variant disables only the displacement of returns. The GP still sets the KL trigger and predicts ranges. Drift adds independent 0.5 mm standard deviation per miniature horizontal axis per tick to the position estimate. Tilt models four azimuth packets per scan with interpolated poses and ideal attitude compensation; it also changes ray visibility. Memory vetoes currently supported cells with high variance over three recent scans. Historical returns cannot declare unseen space clear.

## Historical blocked retreats

The pose margin is estimated surplus above the required 5 cm. The legacy waypoint gate adds a 3 mm sampling reserve. Negative surplus rejects movement even if that reserve is removed. A blank means that guard was never reached.

| Map | Seed | Mode | Original replay | Margin at stop (mm) | Revised outcome | Revised reverse (cm) |
|---|---|---|---|---:|---|---:|
| 1 | 7 | adaptive | retreat_blocked | -130.78 | retreat_blocked | 0.00 |
| 2 | 9 | pid | retreat_blocked | 0.98 | goal | 5.90 |
| 3 | 7 | pid | retreat_blocked | -1.99 | retreat_blocked | 0.00 |
| 4 | 7 | pid | retreat_blocked | 0.98 | goal | 10.68 |
| 5 | 8 | continuous | retreat_blocked | -130.78 | retreat_blocked | 0.00 |
| 5 | 8 | pid | retreat_blocked | 2.44 | retreat_blocked | 73.68 |
| 7 | 8 | pid | retreat_blocked | 0.98 | retreat_blocked | 120.54 |
| 7 | 9 | pid | retreat_blocked | 0.98 | tick_limit | 112.14 |
| 8 | 8 | pid | retreat_blocked | 0.98 | retreat_blocked | 0.13 |

[All run outcomes](results.csv) · Raw traces and manifests: [replays](replays.zip), [maps11-13](maps11-13.zip), [maps14-16](maps14-16.zip), [maps17-20](maps17-20.zip)

## GP displacement and motion

With GP displacement disabled, 1/10 matched the reference over the entire trace (same events and motion within 1e-5 in logged units). This comparison leaves GP-based KL scheduling active.

## Map 1 provenance

The original 92-tick archived CSV and the instrumented legacy replay match in decisions and motion at the trace comparator tolerance. The reported 189-tick successful run has only a summary and plotted trajectory available. Its first divergent tick and cause are undetermined.

## Delayed drive and synthetic objects

Map 11, seed 7, adaptive, true displacement feedback. The control has one tick of latency, finite actuation and braking, a verified-corridor speed cap and nominal range jitter of 0.4 mm at miniature scale. The cutoff is 500 decision ticks plus time to stop. Object checks use nine positions per tick through stopping. They are samples, not continuous clearance bounds. No prediction of future obstacle motion is used.

| Scenario | Outcome | Ticks including braking | Smallest sampled gap |
|---|---|---:|---:|
| control | goal | 165 | 18.55 cm |
| estimated-slip | retreat_blocked | 168 | 7.45 cm |
| grass | retreat_blocked | 80 | 18.55 cm |
| moving | retreat_blocked | 71 | 3.81 cm |
| overhang | goal | 165 | 18.55 cm |
| range-noise | no_feasible_subgoal | 1 | 18.55 cm |
| rock | goal | 164 | 9.06 cm |
| slip | goal | 202 | 18.55 cm |
| uncertainty | goal | 165 | 18.55 cm |
| zero-delay | goal | 154 | 18.55 cm |

The rock and moving target are opaque box proxies, the grass consists of low tufts, and the overhead obstacle is a raised box. These experiments test geometry only. Traversability of vegetation, object classification and dynamic collision avoidance remain open. The slip estimator measures longitudinal traction only. It worsened the result on this particular patch. The uncertainty-speed switch had the same completion time as the reference in this case. No gain is established.

## Isolated timing

The adaptive profile spent 8.09 s in GP observation, 6.99 s in NMPC solves and 4.44 s constructing local terrain over 92 ticks. Separately, synthetic scan generation took 26.96 s and is excluded from the navigation budget.

Map 1, seed 7, three controllers run sequentially after all concurrent benchmark workers completed. Compute covers the navigation call only. The independent cProfile pass is used for attribution; its wall times include instrumentation overhead.

| Controller | Goal status | Mean | p95 | Ticks above 100 ms |
|---|---|---:|---:|---:|
| adaptive | retreat_blocked | 195.9 ms | 479.1 ms | 61/92 |
| continuous | goal | 290.1 ms | 405.2 ms | 138/142 |
| pid | goal | 161.5 ms | 224.2 ms | 98/100 |

[Stress scenario logs and isolated timing profile](stress-and-timing.zip). The stress summaries include the exact options for replay.
