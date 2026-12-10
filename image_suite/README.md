# Challenge atlas: frozen adaptive replay

Source: supplied colour atlas, panels 11–20. The existing numbered arena suite is separate. The adaptive controller matches revision `64021da73518e5b50416ba07b65ea500ab620d9c`. All 30 runs used KL 375, recovery enabled, a 5 cm footprint clearance requirement, the default ideal sensor model with nominal range jitter and a 500-tick cap. Each panel has fixed start and goal positions and an initial heading toward its goal. Only sensor noise varies across seeds 7, 8 and 9.

## Results

| Panel | Terrain | Seed 7 | Seed 8 | Seed 9 | Driven distance range |
|---:|---|---|---|---|---:|
| 11 | Meandering river | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.004–0.004 m |
| 12 | Escarpment plateau | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |
| 13 | Winding valley | tick_limit | retreat_blocked | tick_limit | 0.938–3.052 m |
| 14 | Narrow canyon | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |
| 15 | Braided delta | retreat_blocked | retreat_blocked | retreat_blocked | 0.198–0.563 m |
| 16 | Caldera sinkhole | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |
| 17 | Eroded badlands | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |
| 18 | Boulder scree | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |
| 19 | Terraced ledges | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |
| 20 | Ridge & gorge | no_feasible_subgoal | no_feasible_subgoal | no_feasible_subgoal | 0.000–0.000 m |

![Reconstructed terrain and three recorded trajectories per map](trajectories.png)

## Reconstruction and feasibility

The 2 × 2 m extent and color bar were digitized from the image. The extractor assigns the nearest reference RGB band (31 resolved bands), fills the marker disks by linear interpolation from their surroundings, and applies a Gaussian with 1 cm standard deviation on a 201 × 201 grid. The simulator samples the result bilinearly. Absolute elevation, gradients and passability near markers or colour transitions are approximate. Water, friction, and material properties cannot be inferred from elevation colour.

A separate four-neighbour grid check excluded slopes above 28.65°, boundaries and cells too close to either under the circumscribed vehicle footprint plus 5 cm and a conservative grid reserve. Connected endpoint pairs by additional Gaussian smoothing: 0 cm: none, 2 cm: [13], 4 cm: [13]. Only the primary reconstruction fed the planner. This geometric check can reject traversable routes and does not model steering. Its clearance metric is a raster proxy. These results alone cannot establish original terrain feasibility or safety.

## Replay

From the repository root run `python image_suite/reconstruct.py` once. Then run `python image_terrain.py --map 13 --seed 7 --output runs/image13-s7`. The marked endpoints are fixed. [All 30 outcomes](results.csv) · [Raw traces and summaries](raw-runs.zip).

## Repeatability note

An earlier execution reported no_feasible_subgoal on Braided delta, seed 8. The archived execution reported retreat_blocked. Both missed the goal. The earlier tick trace was unavailable after the execution environment restarted, so the cause of the difference is unresolved. Counts above describe one complete archived sweep.

[Paired heading-aware pitch and roll experiment](heading-test/README.md)
