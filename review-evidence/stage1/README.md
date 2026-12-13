# Stage 1 results

The 3D LiDAR planner did not complete a terrain route. The following comparisons retain a 16 cm planning disc, additional 5 cm clearance, 3.33 cm capture radius and KL 375. Every stop outside tolerance fails. All rows include 20 generated arenas and 10 reconstructed atlas panels. Seed 184379 was held out until the controller was frozen. It changes simulated noise, arena endpoints and arena 20 geometry. It does not generate new atlas layouts.

| Replay | Goals | Mean final distance | Decisions over 100 ms | Stop reasons |
|---|---:|---:|---:|---|
| [Paper baseline, seed 7](baseline.zip) | 0/30 | 1.5200 m | 18/30 | 30 no feasible subgoal |
| [Group at target radius](grouped.zip) | 0/30 | 1.5174 m | 25/46 | 28 no feasible subgoal, 1 rejected motion, 1 terminal hold |
| [Add terminal feedback](terminal.zip) | 0/30 | 1.5156 m | 31/110 | 28 no feasible subgoal, 1 rejected motion, 1 terminal stall |
| [Final replay, seed 7](verified.zip) | 0/30 | 1.5156 m | 31/110 | Same as terminal feedback |
| [Held-out seed 184379](holdout.zip) | 0/30 | 1.5260 m | 17/31 | 29 no feasible subgoal, 1 rejected motion |

[All results](results.csv) contains 156 records including repeats. The final two archives include two flat controls each, excluded above. [Initial flat controls](controls.zip) are duplicates for development. Each simulated run has a plot, per-tick CSV and summary. The issued control is logged in miniature SI units. Yaw and steering are radians, rate is radians per second. Timing measures the navigation call alone under concurrent workloads. No simulated ray casting, offline validation or plotting time is included.

## What failed

[First scan checks](first_scan.csv) compare predicted and measured coordinates on the same observations at seed 7. A 1 means the swept straight segment passed the terrain path test, without claiming NMPC feasibility. On arena 1 the GP-based starting surplus was −19.77 cm versus +5.73 cm using measured coordinates. The measured 6 cm path passed and 12 cm failed. The deployed simulation continues to use GP reconstruction. On arenas 8, 13 and 15 the GP-based 12 cm straight segment passed despite the original selector refusing all candidates. Grouping at target distance allowed 13 and 15 to start. Arena 8 still failed selection.

On arena 13 the previous local hold stopped at 6.67 cm travelled. Terminal feedback advanced 12.01 cm with 9.49 cm minimum clearance, 12.40° maximum roll and 2.10° maximum pitch. Peak KL was 5.98. No update followed and the final goal remained 1.347 m away. In each flat control pair the 12 cm task succeeded within 1 cm. The 1.30 m task stalled after one 12 cm subgoal with 1.18 m remaining and peak KL below 0.05. This isolates a continuation problem even without obstacles. A new planning trigger at local convergence would be a separate change to the intermittent schedule.

## Clearance and feasibility

[Geometric witnesses](geometry.csv) are computed offline. Each seed had 15 generated paths meeting geometric clearance, two uncertified examples (14 and 16), and three gates narrower than the 42 cm required span (15, 17 and 19). Both final runs failed every witness case. Minimum generated clearance was 7.81 cm and 7.34 cm respectively. Atlas clearance is a separate slope-mask proxy. Panels 14 and 16–20 were below 5 cm at the start, minimum −12.99 cm. None moved. A planner refusal does not prove route impossibility.

No sampled roll, pitch or yaw-model violation was observed in the final runs. Movement was limited. The attitude check uses a terrain tangent and the yaw check uses simulated pose increments. Neither verifies physical tracking. Nine tests and the built-in simulator self-test passed. The historical guarded controller remains separate.

The stage entry point uses the existing image_suite reconstruction for its atlas input. See [method and limits](../../PAPER_DIFFERENCES.md#stage-1).
