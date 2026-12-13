# IIT-MANDI-MAPLESS-NAVIGATION

## Stage 1 · MentorPi with simulated 3D LiDAR

[Results and trajectory archives](review-evidence/stage1/README.md) · [Locked simulation profile](mentorpi_3d.py) · [Paper assumptions](PAPER_DIFFERENCES.md#stage-1)

The Stage 1 entry point is mentorpi_3d.py. It uses a 360° synthetic scanner with ideal attitude compensation. The historical CLI below has different defaults. No planar sensing, fusion or robot commands are involved. Terrain acceptance remains unmet.

## Where to start

| Branch | Purpose |
|---|---|
| `main` | Original miniature simulation and historical benchmarks |
| `simulation/mentorpi-3d-lidar` | Active Stage 1 work. MentorPi footprint, simulated 360° 3D LiDAR and paper controller |
| `simulation/guarded-short-strides` | Earlier recovery and shorter-stride experiments |
| `simulation/mentorpi-adaptive-kl` | Earlier adaptive-threshold study using different sensors |
| `mentorpi/planner-profile` | Previous vehicle profile, lab diagnostics and camera replay |
| `mentorpi-planar-lidar-depth` | Sensor integration work |

Keep Stage 1 results separate from planar obstacle avoidance, hardware runs and fusion. Earlier branches are retained for reproducibility.

## Original simulator

A one-file Python implementation of the navigation loop in *Adaptive Perception and Terrain-Aware Predictive Control for Mapless Navigation in Unstructured Environment* by Imran Ali, Shaurya Dhiman, Anshul Kashyap, Anuj Nandanwar and Narendra Kumar Dhar. The default run selects a random miniature 2.5D arena and reports a seed for replay. It works offline after dependency installation. The navigator receives sensor returns, pose and destination. The navigator has no access to the ground-truth map.

[Ongoing differences from the paper](PAPER_DIFFERENCES.md)

## Run locally

Python 3.12 was used for testing. From this directory in a terminal:

```sh
python -m venv .venv
source .venv/bin/activate
# On Windows PowerShell use .\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python iit_mandi_navigation.py --self-test
python iit_mandi_navigation.py --scene rolling --mode compare --output runs/comparison --plot
python iit_mandi_navigation.py --scene ditch --output runs/ditch
```

The full-size rolling scene starts at (0, 0) facing +x and aims for (16, 2) metres. Use `--goal X Y`, `--ticks N`, `--seed N`, `--scene flat|rolling|obstacle|ditch`, and `--mode adaptive|continuous|pid|compare`. Each summary reports the actual termination reason. `goal` means the commanded speed has reached zero inside the capture radius in the synthetic plant. `tick_limit`, `infeasible_nmpc`, `insufficient_scan`, `motion_rejected`, and `no_feasible_subgoal` are distinct outcomes. Each CSV logs the pre-action state, command, scan KL, update flag, solver call, selected goal, estimated footprint clearance, and wall-clock time spent on navigation. A blank first KL means no posterior existed. JSON also counts reused commands and solver failures. Reusing an output directory overwrites files for the same scene/mode.

## Twenty miniature terrain maps

The default simulation chooses one of twenty 2 m × 2 m height fields uniformly, draws a start and goal from clear approach zones at opposite ends, points the vehicle toward its goal and starts it at rest. Maps 1–19 have fixed geometry. On Map 20 the map seed also draws new gate openings and a hill. The map seed fixes the endpoints on that map and the random map draw. The separate LiDAR noise seed defaults to 7. Comparison mode gives every controller the same draw.

```sh
# Generate the twenty terrains and check their geometry before running a controller.
python iit_mandi_navigation.py --terrain-only --map-seed 7 --output runs/terrain --plot
# Pick a random map and drive. The JSON summary includes the map number and arena_seed.
python iit_mandi_navigation.py --output runs/random --plot
# Repeat a particular map, endpoints and sensor noise.
python iit_mandi_navigation.py --map 3 --map-seed 7 --seed 7 --output runs/map3 --plot
# Reproduce the miniature KL calibration.
python iit_mandi_navigation.py --terrain-only --calibrate-kl --map-seed 7001 --output runs/calibration
```

![Ten miniature height fields with seed-7 start and goal markers](docs/terrain_maps.png)

The preview above shows the original ten height fields. The blue dot marks the start and the star marks the goal. Each original course has smooth hills, a rolling surface, and one to three narrow crossings between rectangular ditches. The JSON reports the actual endpoint separation, minimum opening width, a slope bound on smooth ground, and the clearance along a geometric reference through the openings. Only the simulated sensor, renderer and independent evaluator can access the terrain geometry. The planner receives scans and a destination. A drivable opening can still be rejected when the scan provides insufficient support.

### Additional evaluation maps

![Ten additional terrains at seed 7](docs/additional_terrain.png)

Maps 11–20 exercise terrain and geometry beyond the ten layouts used for KL calibration. The 5 cm clearance requirement and KL threshold of 375 apply throughout. Difficulty labels describe the design challenge.

| ID | Terrain | Intended challenge |
|---:|---|---|
| 11 | Open rise | Easy control case, rolling ground without gates |
| 12 | Raised gateway | Easy, broad opening between positive steps |
| 13 | Cross-slope traverse | Moderate, 12.4° cross-slope with a ditch gate |
| 14 | Mixed banks | Moderate, two offset openings between raised and recessed banks |
| 15 | Uphill pinch | Hard, 15.1° ascent through a 36 cm gap |
| 16 | Offset raised chicane | Hard, two staggered gates with positive steps |
| 17 | Three-width slot | Clearance stress test, 18 cm opening |
| 18 | Near-limit traverse | Hard, 27.0° cross-slope against a 28.65° nominal limit |
| 19 | One-and-half-width slot | Clearance stress test, 9 cm opening |
| 20 | Seeded mixed terrain | Variable, two mixed gates and a hill drawn from the map seed |

The [paired validation report](review-evidence/terrain-validation/README.md) covers revised recovery, the GP correction ablation, pose drift, rolling scans and local elevation memory. Reproduce the matrix with `python terrain_validation.py --output runs/terrain-validation`.

For the separate delayed-drive experiments, run `python stress_navigation.py --map 11 --seed 7 --object moving --output runs/moving`. This entry point rate-limits the actuator, applies the commanded delay, and checks the swept stopping-distance speed cap. It accepts `--jitter-mm` in miniature millimetres, `--traction .65 --slip-patch` for a low-traction section, `--estimate-slip` for longitudinal feedback compensation and `--uncertainty-speed` for a directional GP variance speed cap. The last two switches are experimental. Object options are rock, grass, overhang and moving. The default benchmark entry point continues to use the original instantaneous plant. The stress runner records ground speed, command, speed cap, traction estimate, termination and sampled clearance.

The conservative disc footprint needs about 26.2 cm between banks including clearance on both sides. Maps 17 and 19 therefore test whether the vehicle stops before entering an inadmissible opening. A geometric witness on the other eight layouts checks space for that disc, without guaranteeing the path is observable or dynamically feasible. `--terrain-only --calibrate-kl` still uses maps 1–10 exclusively.

| Initial setting | Miniature arena value |
|---|---:|
| Body, wheelbase | 15 × 6 cm, 12.69 cm |
| Goal capture radius, required footprint clearance | 3.33 cm, 5 cm |
| Maximum permitted vertical step, generated ditch depth | 3.33 cm, 7.2–10 cm |
| Pitch and roll limits | 28.65° each |
| Sensor height, range ceiling, local grid spacing | 6 cm, 2 m, 1.5 cm |
| Local stride, maximum route preview | 12 cm, 40 cm |
| Sample interval, horizon, maximum forward speed | 0.1 s, 15 ticks, 0.333 m/s |
| Default controller, perception trigger | Adaptive NMPC with recovery, mean forward KL > 375 nats |

The simulator converts miniature lengths to the controller's reference units by multiplying by 30 and converts positions, speeds and distances back for the CSV, JSON and plots. Angles, time and KL stay in their original units. This preserves the existing numerical model and relative length scales. The simulations use an idealized bicycle and 3D LiDAR. A physical robot needs its own dimensions, sensor model and motion calibration. `--lookahead` and `--tolerance` take miniature metres on these maps. `--no-recovery` selects the base planner. `--scene rolling` selects the original full-size experiment.

The KL threshold controls when the GP refits. Every motion is still checked on the latest scan. For the calibration, fit at the start of each map, freeze that model and score new scans at 0, 0.005, 0.10 and 0.20 m forward, with sensor seed 101. With endpoint seed 7001 the largest score at the first two offsets was 353.38 nats. Rounding up to the next multiple of 25 gives 375. At that threshold the counts of triggers out of ten were 0, 0, 1 and 7. These observations measure sensitivity to viewpoint change on these fixtures. Ditch detection and generalization to another sensor need separate tests.

Repeating the probe with endpoint seed 7002 gave the same trigger counts and a nominal maximum of 345.61 nats. The two probes reuse the ten geometries.

### Miniature navigation results

One adaptive recovery run on every map with map seed 7 and sensor seed 7. Clearance is a conservative post-run lower bound from the vehicle footprint to the true ditch or boundary along the driven segments. The required clearance is 0.050 m. A blocked retreat ends the run when the current scan cannot verify a reverse step.

| Map | Outcome | Start–goal (m) | Final error (m) | Clearance (m) | KL triggers |
|---|---|---:|---:|---:|---:|
| 1 · High saddle | retreat_blocked | 1.412 | 0.512 | 0.133 | 22 |
| 2 · Offset pass | goal | 1.449 | 0.023 | 0.089 | 4 |
| 3 · Three narrows | goal | 1.458 | 0.022 | 0.089 | 4 |
| 4 · Low traverse | goal | 1.398 | 0.023 | 0.089 | 13 |
| 5 · Wide approach | goal | 1.502 | 0.032 | 0.151 | 60 |
| 6 · Switching banks | goal | 1.393 | 0.024 | 0.091 | 9 |
| 7 · Tapered valley | goal | 1.476 | 0.022 | 0.070 | 21 |
| 8 · Ridge gap | goal | 1.401 | 0.026 | 0.108 | 3 |
| 9 · Low saddle | goal | 1.409 | 0.030 | 0.121 | 29 |
| 10 · Rolling chicane | goal | 1.407 | 0.022 | 0.110 | 3 |

## Reproduce and compare controllers

The historical table reports a single run per layout. The archived multi-seed benchmark below gives one row per controller, layout and seed. Maps 1–10 were also used for KL calibration.

For the reference package versions use `python -m pip install -r requirements-reference.txt` in a Python 3.12 environment. To diagnose a replay, run `python compare_traces.py reference.csv candidate.csv`. It reports the earliest differing decision or motion value and ignores timing.

Run the paired benchmark from the project folder:

```powershell
.\.venv\Scripts\python.exe benchmark.py --maps 1 4 7 --seeds 7 8 9 --output runs/review
```

Each map and seed gets adaptive, continuous NMPC and PID with the same starting pose, goal, sensor seed and recovery setting. Each controller drives its own trajectory. Use a fresh output directory per experiment. Add `--no-recovery` for a paired recovery ablation, `--always-update` to isolate event scheduling while keeping adaptive GP memory, or `--dropout .3` or `--range-jitter .05` for separate sensor experiments. Range jitter uses internal full-scale metres, so .05 corresponds to 1.67 mm at miniature scale. Controller timing excludes scan generation. Compare p95 latency and missed tick budgets alongside goal rate and clearance. A stopped robot can have excellent clearance.

The [90-run benchmark report](review-evidence/multiseed-7-9/README.md) covers the original ten maps, seeds 7–9, and all three controllers. It includes every outcome and the raw tick logs.

### Paired Map 1 replay

Map 1, endpoint and sensor seeds both 7, guarded recovery, 500-tick cap, default sensor. All three modes ran locally against the same layout and endpoints. The [reference traces and summaries](review-evidence/map1-reference) include all three controllers.

| Controller | Outcome | Ticks | Minimum footprint clearance bound (m) |
|---|---|---:|---:|
| Adaptive | retreat_blocked | 92 | 0.133 |
| Continuous NMPC | goal | 142 | 0.100 |
| PID | goal | 100 | 0.094 |

Timing and tick counts depend on termination. Compare completion and clearance alongside compute time.

## From a scan to one control action

1. **Observe.** Convert XYZ returns to azimuth, elevation and range deficit, y = 60 − r. The synthetic sensor takes the first intersection of each ray with the terrain and adds seeded range jitter. Its beam pattern is chosen for the small experiment.
2. **Test novelty, Eq. 6.** At each return compare the observation Gaussian with the old predictive Gaussian, in that order. The latter variance includes both latent uncertainty and observation noise. Average the forward KL across returns. The first valid scan initializes the model. On a full-size scene, for the published threshold and final radius use `--kl 2500 --tolerance 7`; other demo settings still apply.
3. **Update the A-VSGP, Eqs. 3, 5 and 7.** Use an RBF in a periodic azimuth embedding, a robust terrain-plane range prior, and whitened inducing coordinates. For feature matrix A = L⁻¹ Kmn and diagonal W = diag(λ^age / σn²), the variational precision is I + A W Aᵀ and mean is its inverse times A W (y − prior). Two Cholesky solves give the predictive moments. Keep at most 100 inducing points through age-weighted farthest-point coverage, and at most four informative scans of 640 training returns each. Hyperparameters are fixed. Continuous and PID comparisons fit a single current scan each tick.
4. **Check terrain before ranking.** Reconstruct predicted ranges. Reject high variance, invalid ranges, large raw/predicted disagreement, missing support, and ill-conditioned plane fits. On supported returns, blend 80% measured and 20% modelled XYZ. Fit local planes to estimate pitch, roll and RMS roughness. Use raw local height spread for steps. A distance transform treats rejected and unknown cells as obstacles. A circumscribed disc covers the vehicle at any yaw. An additional allowance accounts for raster cells and interpolation. The hard slope screen is conservative over all orientations.
5. **Select a subgoal, Eqs. 8–10.** Segment a discretized angular ring by available width, then evaluate its midpoint and additional directions on wide segments. Reject candidates outside the Ackermann curvature limit and candidates whose sampled swept corridor crosses a hard limit. Maxima along each path enter the pitch, roll, roughness and step cost. Cap the clearance used in the soft cost at four times the minimum clearance, to limit sensitivity to distant unknown cells. Score progress, heading and switching. Select the final goal directly when it is ahead and within a verified local stride. If a longer goal-directed corridor is clear across the next two strides, advance one reachable stride along that bearing. The stride cap keeps the terminal constraint meaningful over the short prediction horizon.
6. **Optimize, Eqs. 11–14.** The SciPy SLSQP direct-shooting solver predicts all 15 states and uses three blocks of speed/steering increments. Its objective includes position, heading, control effort, control variation, terrain cost, terminal position and terminal speed. Constraints include absolute inputs, input increments, lateral acceleration, footprint clearance and a terminal position ball. Hard pitch/roll bounds are included through the clearance field's admissible terrain mask. Validate every returned constraint before accepting a solution. Inside the final capture region, ramp the speed command to zero. A rejected next motion or failed solve issues an immediate stop command; physical stopping distance is outside the kinematic demo.
7. **Compare.** Adaptive NMPC, continuously updated NMPC and a tuned two-loop PID baseline share observations, candidate generation, footprint checks and goal conditions. The PID gains are implementation choices. The base planner ends the run if it cannot find a reachable direction. The optional recovery experiment below adds rerouting and backtracking.

### Model parameters

| From the paper | Choices made for the runnable implementation |
|---|---|
| Ts = 0.1 s, Np = 15, L = 3.807 m, speed −5 to 10 m/s, steering ±40.11° | Three decision blocks, five stored inputs, acceleration 4 m/s², steering rate 1 rad/s, synthetic footprint 4.5 × 1.8 m. |
| roc = 60 m, σn = 0.10, Mmax = 100, λ = 0.95, δKL = 2500 | Demo KL = 5 nats; inspect CSV values before transferring it. Signal std 4 m, angular length scale 0.55, trusted std 3.8 m, nominal sensor height 1.8 m. |
| Pitch/roll 28.65°, roughness 2.50, step 1 m, clearance 1.5 m, final tolerance 7 m | Roughness measured as height RMS in metres. Grid spacing 0.45 m, direct stride 3.6 m, segment width margin 0.35 m, terminal radius 1.8 m, final demo capture radius 1 m. |
| Qp = 3I, qθ = 2, R = diag(1.50, 2.25), S = diag(2.70, 2.50), qt = 2.50 | Heading penalty has the same small-error quadratic scale away from the goal. Terminal cost is 15 times squared distance plus 2 times squared final speed. The terminal ball and braking policy have no proven invariance or Lyapunov-decrease guarantee. |
| Terrain weights (50, 20, 10, 100, 4); subgoal weights (5, 1, 0.2, 5) | Saturated soft clearance, signed-angle correction, raw-edge veto, near-field candidate ring and current-scan validation are implementation choices. |

## CARLA integration

The optional adapter uses the same Navigator class. On a dedicated CARLA server, load the intended map, place one stationary four-wheel ego vehicle with role `hero`, disable other controllers for it, and install the Python client matching that server. Run this command only when the world is prepared and this client owns simulation ticking:

```sh
python iit_mandi_navigation.py --carla-host localhost --carla-port 2000 --ego-role hero --goal -636.65 -33.14 --kl 2500 --tolerance 7 --ticks 5000 --output runs/carla
```

The command uses the paper's final coordinates; they are meaningful only on the authors' map. The reported start is (−1060.74, −418.64) m at 45.44°. The client attaches LiDAR, aligns two half-rotations using each packet's full sensor pose, issues Ackermann steering in radians and speed targets in m/s, and restores world settings on exit. It uses the measured bounding box and four-wheel wheelbase. Check the sensor mount, near-body blind region and LiDAR support on the chosen vehicle. If observations leave a hole under the footprint, the raster can reject the initial motion. The adapter sends a brake request on exit; it does not measure a full physical stop. Reset map, vehicle and initial state between baseline runs. The authors' custom CARLA map, exact vehicle, original trials and code were unavailable. The adapter has not been run against a live CARLA server. The synthetic comparisons do not reproduce Table I.

[CARLA Python API](https://carla.readthedocs.io/en/latest/python_api/) · [CARLA LiDAR reference](https://carla.readthedocs.io/en/latest/ref_sensors/)


## Verified runs

With seed 7 and goal (16, 2) m, the rolling scene produced the following results. Time here is simulated driving time. The CSV also records wall-clock computation separately.

| Controller | Outcome | Driving time | Final error | GP fits | NMPC calls | Reused commands |
|---|---|---:|---:|---:|---:|---:|
| Adaptive NMPC | Goal | 5.6 s | 0.95 m | 2 | 12 | 43 |
| Continuous NMPC | Goal | 5.8 s | 0.74 m | 58 | 55 | 0 |
| Continuous PID | Goal | 4.4 s | 0.62 m | 44 | 0 | 0 |

The adaptive controller reached the flat-ground goal within 0.74 m. It refused the cross-track ditch on the first scan and stopped after roughly 0.24 m in the obstacle scene when it could no longer verify a reachable corridor. The obstacle test demonstrates conservative rejection, and also exposes a limitation: the local planner did not find a detour. The safety screen is discretized and these trials do not establish physical collision avoidance or a real-time deadline.

For a comparison with the paper's control scheduling, run `--scene rolling --schedule paper --kl 2500`. The adaptive controller then holds input Nc−1 on non-novel scans through the prediction horizon and rechecks each motion. It terminates with `terminal_hold` at a local terminal ball or `horizon_expired` at exhaustion if the final goal has not been reached. This experiment isolates the hold rule; it does not supply the authors' unspecified invariant terminal controller. The default guarded scheduler keeps navigating by replanning before the buffer can run dry.

## Route switching and backtracking

Run the recovery experiments with the same adaptive NMPC and seed:

```sh
python iit_mandi_navigation.py --scene ditch-passage --recovery --seed 7 --output runs/passage --plot
python iit_mandi_navigation.py --scene dead-end --recovery --seed 7 --output runs/alley --plot
python iit_mandi_navigation.py --scene ditch --recovery --seed 7 --output runs/closed --plot
```

The finite ditch starts at x = 13 m and ends at y = 0.4 m on its upper side. Its goal is (30, 0). The dead end starts with an open approach to a walled lane, has a closed end at x = 30 m and a goal at (49, 0). It allows 500 ticks by default. The navigator receives only vehicle pose and simulated LiDAR. The plot overlays the physical hazard after the run; orange points show reverse motion and crosses show selected decision points.

In the CSV, `direct_clear_m` gives the contiguous verified distance along the goal bearing, limited by preview and sensing. `low_return_m` is the nearest forward distance of a raw point inside the goal corridor more than one step limit below the fitted plane. A blank cell means no such return was observed. Neither measure classifies a ditch. `goal_offset_deg` on a planning tick is the signed bearing difference between the selected target and the final goal. `departure_deg` is the selected arc's ending heading relative to current yaw. `solve` counts solver attempts in the tick. Search for `begin_retreat`, `backtrack`, `decision_reached` and `reranked_after_retreat` to follow recovery. All files from these runs have the suffix `_recovery`.

### Measured recovery outcomes

| Scene and seed | Outcome | Final error | Retreats / rerankings | Reverse distance |
|---|---|---:|---:|---:|
| Finite ditch, 7 | Reached goal via the upper opening | 0.77 m | 0 / 0 | 0 m |
| Finite ditch, 8 | Reached goal | 0.73 m | 0 / 0 | 0 m |
| Dead end, 7 | Reached goal via the outside passage | 0.74 m | 2 / 2 | 20.88 m |
| Dead end, 8 | Reached goal via the outside passage | 0.75 m | 1 / 1 | 17.63 m |
| Full-width ditch, 7 | No feasible subgoal on first scan | 16.12 m | 0 / 0 | 0 m |

In the seed-7 finite-ditch run, the first target was 8.56° off the goal bearing while the near edge was 13 m ahead. The first scan verified 8.25 m of the direct corridor. At x = 13.02 m the vehicle centre was at y = 5.27 m. No raw return inside the monitored goal corridor crossed the low-return diagnostic threshold during that run. The observation supports early avoidance of an unverified route, not an estimate of the ditch depth or a universal detection distance.

In the seed-7 alley, the first retreat began at x = 21.55 m. The first saved fork was near x = 3.66 m, and the first reranked target was about 22.6° off the goal bearing. A second shorter retreat was needed before the vehicle completed the detour. An independent post-run check sampled the driven centreline at intervals of at most 3 cm and subtracted the circumscribed vehicle radius from distance to the true hazard rectangles. Estimated minimum body clearance was 2.25 m in the finite ditch and 2.86 m in the alley (seed 7). No live CARLA or physical-vehicle validation has been performed.

## Supplied terrain atlas

The [image-based challenge](image_suite/README.md) evaluates ten separate terrains with the endpoints marked in the supplied figure and three LiDAR seeds each. Its panel numbers 11–20 refer to that figure.
