# Can adaptive KL restore goal capture?

No method reached the goal. Simulation main was 405bda9b2d81d7ef59cb94c1255a79d4bb331834. To retain the MentorPi geometry and paper scheduler, the experiment branches from ab7b3a1d92be47283a27ce420a6073b9f24ed0cf. It makes no changes to hardware interfaces.

## Controls

The [original sensor-only replay](../mentorpi-paper/README.md) stopped on scan one in 60/60 cases. A first fit does not compare KL. On arenas 4 and 11 and atlas 12 at seed 7, accepting a completed laser sweep without intersections left all three with no feasible subgoal. Adding a registered launch observation and then bounding GP displacement still yielded three refusals. Grouping rays by their reach at the actual target distance allowed arena 11 to advance 6 cm at KL 375.

All five methods below use an **extra synthetic depth view from 80 cm above the start before robot placement**, static voxel memory, exact pose, a forward depth camera and a horizontal laser. This is a diagnostic assumption beyond the onboard pair. No unobserved cells are filled as free. A completed scan with zero hits contributes no obstacles. Missing packets and human placement errors are outside this simulation. The driving profile assumes a centered 21.2 by 17.1 cm body and a conservative 16 cm disc. Required clearance is 5 cm beyond this disc, goal radius 1/30 m, cap 500 ticks. Motion means path length over one micrometre. Every stop outside tolerance fails.

## Paired results

Each row uses 20 generated arenas and ten reconstructed panels per seed. D uses 7 and 82937. G uses 7 and a fresh 93721. Compare methods within a matrix. Only seed 7 is matched across matrices. Atlas seeds change sensor noise only. These are repeated simulations on known layouts.

| Matrix and archive | Goals | Moved | Mean final error, m | Minimum arena clearance, m | GP fits | Decisions over 100 ms |
|---|---:|---:|---:|---:|---:|---:|
| D [fixed 375](fixed.zip) | 0/60 | 19 | 1.5043 | 0.0713 | 60 | 42/278 |
| D [stationary](calibrated.zip) | 0/60 | 19 | 1.5071 | 0.0706 | 99 | 82/243 |
| D [online](online.zip) | 0/60 | 19 | 1.5078 | 0.0706 | 120 | 100/231 |
| G [reachable fixed](reachable_fixed.zip) | 0/60 | 43 | 1.4889 | 0.0748 | 63 | 105/433 |
| G [reachable online](reachable_online.zip) | 0/60 | 43 | 1.4588 | 0.0722 | 383 | 398/637 |

The stationary method fits a separate GP, then scores 16 independent stationary scans from a separate noise stream. It uses median plus 3 times 1.4826 times median absolute deviation, clipped to [0.000001,375]. Fewer than 12 valid scores or a nonfinite score falls back to 375. Estimated thresholds ranged from 0.00797 to 375 with median 117.42. The online method replaces the median with each fresh fit's post-fit score for subsequent comparisons, retaining the stationary spread with a small positive floor. This causal heuristic has no terrain labels, goal outcomes or learned terrain classifier. Variability alone does not identify an optimal threshold.

G adds steering-compatible sampling and separates passage width from inflated center reach. On seed 7 motion increased from 9 to 22 of 30 for both policies. The preliminary steering-only probes and width revision are in trial-e and trial-f respectively. On fresh seed 93721 mean goal-distance reduction increased from 3.11 to 5.56 cm with online calibration. Both moved in 21/30. Online ended with 16 no feasible subgoal, 12 terminal holds, one infeasible NMPC and one rejected motion. Fixed had 13 terminal holds, nine no feasible subgoal, seven rejected motions and one infeasible NMPC. Decision overruns were 182/297 versus 71/216. Wall time includes navigation under concurrent workloads, excluding sensing, initial survey, calibration and plotting. These timings do not predict Pi latency.

Arena 11 seed 7 illustrates the remaining problem. G online advanced 19.02 cm. At tick 26 the pre-fit score 3.42649 was below 3.44896. The stored sequence ran out inside the local terminal ball with 1.27361 m to the final goal. This is evidence for examining feasible continuation under the paper schedule. A KL change cannot create missing ground observations.

## Geometry and audit

The [independent geometry check](geometry.csv) found 15 generated clearance witnesses per seed. Both G methods failed all 30 witness cases. A witness checks geometry alone. Gates on arenas 15, 17 and 19 are 36, 18 and 9 cm wide against 42 cm required. The chosen paths for 14 and 16 are uncertified. No claim of impossibility follows from a planner stop. Atlas clearance uses a separate slope-mask proxy with a minimum of −0.1299 m already at a start in each method. All below-limit runs stayed stationary. No below-limit starting pose counts as a pass.

[Results](results.csv) lists every D and G run, including the 12 startup controls. [Probes](probes.zip) contains those controls and 27 exploratory runs from intermediate revisions, including duplicates, excluded from the method totals. Each folder contains an attempted trajectory, a plot and a summary. The threshold column in results is the initial calibration. The trajectory records actual comparison thresholds. launch_batch.py reproduces the two matrices and controls after the existing image suite reconstruction. Tests covered the paper, profile, shadow, trigger, support and reachability checks plus the simulator self-test and planar regression.
