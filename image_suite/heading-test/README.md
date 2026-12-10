# Heading-aware pitch and roll replay

The 201 × 201 image-derived height fields, endpoints, three sensor seeds, KL threshold (375), 5 cm clearance requirement, 28.65° angle limits, recovery configuration and 500-tick cap match the original atlas experiment. The comparison changes terrain checks first and then sensor acquisition.

| Configuration | Goals | No feasible subgoal | Blocked retreat | Tick limit | Other | Zero travel |
|---|---:|---:|---:|---:|---:|---:|
| Archived baseline | 0 | 24 | 4 | 2 | 0 | 21 |
| Heading-aware, level scan | 0 | 25 | 3 | 2 | 0 | 22 |
| Heading-aware, tilted four-sector scan | 0 | 22 | 4 | 0 | 4 | 21 |

The planner estimates terrain gradients from observed returns. Each requested heading selects a conservative 5°-wide orientation bin. Within that bin the longitudinal pitch and lateral roll limits determine which cells can support the full buffered footprint. Unknown, rough and stepped cells retain their existing exclusions. NMPC and forward/reverse command checks use vehicle yaw along the rollout. The tilted test additionally points rays with the estimated local ground attitude in the simulator, then levels and deskews four packets using ideal pose information. This is a kinematic attitude model; changing packetization also changes the noise sample assigned to a beam.

The archived slope-clearance proxy assumes feasibility for all headings. It is retained for compatibility and is unsuitable as an orientation-specific safety verdict. Neither smoothing nor the input image was changed.

Replay with `python image_terrain.py --map 13 --seed 7 --heading-aware --scan-sectors 4 --output runs/heading-13-7`. Select one sector to isolate the planner change. [All paired outcomes](results.csv) · [Raw summaries and traces](traces.zip).

The four other tilted-scan outcomes were infeasible NMPC solves. In an offline first-scan diagnostic, 21 tilted runs had no initial feasible subgoal. Replaying those identical observations with only the hard slope gate bypassed produced initial commands in 9 cases; 12 still refused. Six of the 21 had negative pose surplus even before applying slope exclusions. Diagnostic commands were never driven. This establishes a contribution from the slope gate, without establishing that a safe complete route exists. [First-scan diagnostics](first_scan.csv)
