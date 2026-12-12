# MentorPi terrain-method replay

The archive includes 60 attempts on 30 distinct terrain fixtures, one trajectory CSV and one map PNG per attempt. The two seeds are 7 and 47291. Both were previously used. The simulator samples ideal synchronized forward depth and planar laser observations from the stored terrain height field. Camera height (12 cm), pitch (20 degrees down), azimuth span (60 degrees) and elevation span (45 degrees) are fixture assumptions. The laser is 16.3 cm above local ground and 1.2 cm behind the body origin. Only the independent evaluator and sensors access terrain geometry.

| Terrain suite | Goals / attempts | Adapter stopped before planner | Planner found no feasible subgoal | Final distance range | Minimum initial footprint clearance |
|---|---:|---:|---:|---:|---:|
| Generated arenas | 0/40 | 32 | 8 | 1.355–1.502 m | 0.0758 m analytic lower bound |
| Reconstructed atlas | 0/20 | 12 | 8 | 1.234–2.028 m | −0.1299 m slope-mask proxy |

All 60 attempts ended on the first scan. The horizontal laser had zero endpoints in the 44 pre-planner stops. Each independent depth probe, including those at these 44 starts, found no feasible subgoal and estimated a negative starting-pose clearance surplus. The probe never commanded motion. The resulting data do not measure NMPC tracking or whole-route infeasibility. One of 60 decision ticks exceeded 100 ms. Timing excludes sensing, plotting and the independent probe; the 44 pre-planner stops timed only the availability check.

The terrain method uses the KL-triggered sparse GP, verified-segment selection and constrained NMPC. [Method audit](../../PAPER_DIFFERENCES.md#paper-method-terrain-evaluation-december-12) · [Trajectories and settings](trajectories.zip) · [Per-run results](results.csv)
