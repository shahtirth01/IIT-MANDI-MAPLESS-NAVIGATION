# Guarded simulation replay

Base main commit `405bda9b2d81d7ef59cb94c1255a79d4bb331834`. Development uses seed 7 for both endpoints and sensor noise on the generated arenas. Atlas endpoints are fixed. Seed 47291 is reserved for final evaluation. All comparisons use adaptive NMPC, the default single level scan, guarded recovery, a 500-tick cap, KL 375, 1/30 m goal radius and 0.050 m required footprint clearance.

The first scan on atlas panel 12 admitted zero arcs at 12 and 6 cm and 17 arcs at 3 cm, with the original steering limit and the original terrain and clearance checks. After the change the controller issued a validated first command, drove 4.26 mm in total and stopped 1.230 m from its goal. Three other initial rejections admitted a shorter arc (panels 16, 18 and 19). Panels 14, 17 and 20 already had negative estimated clearance surplus at the initial pose. [First-scan probes](first-scan.csv)

On generated arena 4, seed 7, the stopped-pose and first attempted reverse-endpoint surpluses were −90.14 mm and −91.38 mm. The swept surplus including interpolation reserve was −91.55 mm. No reverse distance was driven. The active guard rejected a motion that started below the clearance threshold. On atlas panel 15 both the stopped-pose and reverse-endpoint estimates were also negative.

An independent offline test rounds a hypothetical continuous path to an eight-connected node chain on each atlas panel. It allows a 1 cm reduction of the clearance threshold and expands the goal disk by half a cell diagonal to cover rounding. None of the ten slope-proxy rasters connects the start to that expanded disk under even these optimistic conditions. This concerns the digitized, bilinearly interpolated evaluation proxy. It does not establish passability of the terrain depicted in the original image. Panels 14, 17 and 20 already violate the proxy clearance at the supplied start.

## Measured plane replay

On generated arena 4, tick 26, the scan's corrected five-point plane had gradient (−0.355, −0.454) in a single cell under the buffered footprint. At the same location 20 nearby raw returns gave (0.006, −0.144). The following stationary scan again rejected the corrected plane. The second change uses measured coordinates for the recovery plane and residual roughness, while retaining raw and corrected spatial-support checks, raw step veto, footprint, slope, steering and command guards. The measured-plane run finished arena 4 with 0.01986 m final error and 0.08835 m minimum clearance. The self-test includes matched flat-floor scans with and without near-body returns. The former allowed forward motion and the latter produced zero speed.

[Per-run outcomes, distances, clearance and latency](results.csv) · [Stopped-pose, first reverse endpoint and swept margins](retreats.csv) · [Final planner first-scan probes](first-scan-final.csv)

In the results, `base` is simulation main, `short` is the shorter-stride change alone and `raw` adds the measured-coordinate plane fit. All three use seed 7. `holdout` is the frozen measured-plane planner on seed 47291. That seed varies endpoints and noise in the generated suite, also changing terrain geometry on generated map 20. In the atlas it varies noise alone. Each group includes the entire 500-tick budget unless the simulation terminates earlier. Every stop outside tolerance counts as a failure. A pass also requires at least 0.050 m clearance. Latency measures Navigator.act, excludes simulated scan generation, and uses wall time under concurrent workloads. Over-budget fractions are weighted by ticks.

Generated arenas 17 and 19 have gate openings of 0.18 m and 0.09 m. The circumscribed vehicle disc plus both 0.05 m margins requires 0.26155 m. The other 18 generated arenas have a geometric clearance witness. A feasible geometric path alone does not establish that the planner can find and track it from local scans.

## Completed evaluation

| Stage | Suite | Goals / runs | Final goal distance range (m) | Lowest clearance (m) | Ticks over 100 ms |
|---|---|---:|---:|---:|---:|
| base | original arenas | 9/10 | 0.0122–1.1893 | 0.0738 | 980/1341 (73.1%) |
| base | additional witness arenas | 5/8 | 0.0171–1.4001 | 0.0875 | 1284/1289 (99.6%) |
| base | infeasible slots | 0/2 | 1.1759–1.3306 | 0.0933 | 623/897 (69.5%) |
| base | atlas | 0/10 | 1.2345–2.0279 | -0.0507 | 538/538 (100.0%) |
| base | all | 14/30 | 0.0122–2.0279 | -0.0507 | 3425/4065 (84.3%) |
| short | original arenas | 9/10 | 0.0122–1.1893 | 0.0738 | 1327/1341 (99.0%) |
| short | additional witness arenas | 5/8 | 0.0171–1.4001 | 0.0861 | 1074/1079 (99.5%) |
| short | infeasible slots | 0/2 | 0.9789–1.0145 | 0.0635 | 745/745 (100.0%) |
| short | atlas | 0/10 | 1.1553–2.0092 | -0.0507 | 263/263 (100.0%) |
| short | all | 14/30 | 0.0122–2.0092 | -0.0507 | 3409/3428 (99.4%) |
| raw | original arenas | 10/10 | 0.0143–0.0289 | 0.0782 | 1442/1452 (99.3%) |
| raw | additional witness arenas | 6/8 | 0.0231–1.4001 | 0.0723 | 1388/1495 (92.8%) |
| raw | infeasible slots | 0/2 | 0.9754–0.9927 | 0.0651 | 808/923 (87.5%) |
| raw | atlas | 0/10 | 1.2315–2.0044 | -0.0507 | 1996/2046 (97.6%) |
| raw | all | 16/30 | 0.0143–2.0044 | -0.0507 | 5634/5916 (95.2%) |
| holdout | original arenas | 10/10 | 0.0190–0.0308 | 0.0734 | 1035/1454 (71.2%) |
| holdout | additional witness arenas | 5/8 | 0.0214–1.4382 | 0.0781 | 1390/1434 (96.9%) |
| holdout | infeasible slots | 0/2 | 1.4576–1.4854 | 0.0635 | 672/928 (72.4%) |
| holdout | atlas | 0/10 | 1.2278–2.0050 | -0.0507 | 2006/2053 (97.7%) |
| holdout | all | 15/30 | 0.0190–2.0050 | -0.0507 | 5103/5869 (86.9%) |
| isolated | isolated arena 4 | 1/1 | 0.0199–0.0199 | 0.0883 | 35/142 (24.6%) |

Held-out generated arena failures with geometric clearance witnesses were uphill pinch (15, tick limit), offset raised chicane (16, blocked retreat) and near-limit traverse (18, no feasible subgoal). For the negative atlas minima, check the supplied starting pose and driven distance in the CSV. Atlas clearance is an offline slope-mask proxy. Generated arena clearance is the analytic obstacle and boundary lower bound. The two measurements answer different questions.

An execution restart interrupted the matrix. Completed summary rows were retained and missing cases rerun with the same configuration. Python 3.12.16, NumPy 2.3.5, SciPy 1.17.0, one BLAS thread per run. The isolated timing replay started after all matrix jobs finished.
