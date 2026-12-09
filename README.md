# IIT-MANDI-MAPLESS-NAVIGATION

Mapless Navigation of vehicle on unstructured terrain.

A one-file Python implementation of the navigation loop in *Adaptive Perception and Terrain-Aware Predictive Control for Mapless Navigation in Unstructured Environment* by Imran Ali, Shaurya Dhiman, Anshul Kashyap, Anuj Nandanwar and Narendra Kumar Dhar. The default run uses a seeded 2.5D simulator. It works offline after dependency installation. The navigator receives sensor returns, pose and destination. Only the synthetic LiDAR can read the simulated terrain.

[Ongoing differences from the paper](PAPER_DIFFERENCES.md)

## Run locally

Python 3.12 was used for testing. From this directory in a terminal:

```sh
python -m venv .venv
source .venv/bin/activate
# On Windows PowerShell use .\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python iit_mandi_navigation.py --self-test
python iit_mandi_navigation.py --mode compare --output runs/comparison --plot
python iit_mandi_navigation.py --scene ditch --output runs/ditch
```

The default starts at (0, 0) facing +x and aims for (16, 2) metres. Use `--goal X Y`, `--ticks N`, `--seed N`, `--scene flat|rolling|obstacle|ditch`, and `--mode adaptive|continuous|pid|compare`. Each summary reports the actual termination reason. `goal` means the commanded speed has reached zero inside the capture radius in the synthetic plant. `tick_limit`, `infeasible_nmpc`, `insufficient_scan`, `motion_rejected`, and `no_feasible_subgoal` are distinct outcomes. Each CSV logs the pre-action state, command, scan KL, update flag, solver call, selected goal, estimated footprint clearance, and wall-clock time spent on navigation. A blank first KL means no posterior existed. JSON also counts reused commands and solver failures. Reusing an output directory overwrites files for the same scene/mode.

## Revised implementation plan and audit of the Claude discussion

| Point raised | Check against the paper or calculation | Implementation decision |
|---|---|---|
| Eq. 23 has two dynamics errors | With the paper's definition of the heading increment, its y row omits speed and its yaw row multiplies the increment by the sample time again. Both fail the units check. | Use midpoint bicycle kinematics. The self-test includes zero speed, a northbound straight line, and multi-step steering. |
| Eq. 14 indexes beyond the sequence | Eq. 13 ends at index Nc−1. The article also describes a terminal controller and assumes a bound on inter-update time in the proof. | Store five validated controls in the demonstration. On exhaustion replan even if KL is small, without refitting the GP. Recheck each reused command against the newest scan. |
| Table I disagrees with the stated trigger | Table I lists 657 GP updates, 2,218 NMPC solutions and 94.25 seconds. If that duration is simulated time and the controller uses 0.10 s, there are about 943 ticks. Counting one solve per informative update cannot explain the entries. Solver iterations, retries, clocks and aggregation are unspecified. | Count every actual call, including failed calls. Count an update only after a model fit. Count a reuse only when the command is issued. |
| Heading cost is signed | The direction term preceding Eq. 9 is signed. Eq. 11 already squares the yaw tracking error. The bearing is undefined at zero displacement and flips when crossing the goal. The chat's explanation of the solver failure remains a hypothesis. | Use absolute wrapped heading in subgoal ranking and a smooth, distance-faded cosine penalty in NMPC. The paper's convergence proof does not establish convergence of this variant. |
| GPU, timing and turning limits | The 15-step horizon spans 1.5 s. At 10 m/s its upper travel bound is 15 m. The nominal bicycle radius at 40.11° is about 4.52 m and lateral acceleration at that speed is about 22.1 m/s². The chat's 4 ms median, 29 ms maximum, step-seven failure, and 0.63 m tracking result concern its separate first-stage script. The shared snapshot hides attachments. | The delivered system has independent tests. Use per-tick timings for this implementation. It adds a 3 m/s² lateral limit and input-rate bounds. Hardware and real-time performance must be measured on the intended machine. |
| Frame alignment and forgetting | Past angular returns depend on sensor pose. For fixed Gaussian observation noise, weighting log likelihood by λ^age gives the same variational optimizer as inflating observation variance by 1/λ^age, up to terms independent of the variational parameters. | Store bounded world-frame endpoints, reproject on a fit and use actual acquisition ticks. Score new returns in the frozen model's frame. A translated viewpoint can see different surfaces; the KL event rate therefore depends on visibility as well as terrain change. |
| Missing parameter values | Sec. V gives bounds, weights, GP noise, memory limit and decay, but leaves control horizon, terminal ingredients, kernel parameters, width margin, exact terrain estimators and inducing replacement underdetermined. | Collect choices in Config and below. Keep the manuscript's unspecified tuning distinct from reported settings. |

The implementation order is (1) check the vehicle model and constraints, (2) fit and test the sparse posterior, (3) score unseen scans before learning them, (4) establish trusted support and screen swept corridors, (5) join the planner to the solver, and (6) compare all three controllers on identical synthetic inputs before running the lab simulation.

## From a scan to one control action

1. **Observe.** Convert XYZ returns to azimuth, elevation and range deficit, y = 60 − r. The synthetic sensor takes the first intersection of each ray with the terrain and adds seeded range jitter. Its beam pattern is chosen for the small experiment.
2. **Test novelty, Eq. 6.** At each return compare the observation Gaussian with the old predictive Gaussian, in that order. The latter variance includes both latent uncertainty and observation noise. Average the forward KL across returns. The first valid scan initializes the model. For the published threshold and final radius, use `--kl 2500 --tolerance 7`; other demo settings still apply.
3. **Update the A-VSGP, Eqs. 3, 5 and 7.** Use an RBF in a periodic azimuth embedding, a robust terrain-plane range prior, and whitened inducing coordinates. For feature matrix A = L⁻¹ Kmn and diagonal W = diag(λ^age / σn²), the variational precision is I + A W Aᵀ and mean is its inverse times A W (y − prior). Two Cholesky solves give the predictive moments. Keep at most 100 inducing points through age-weighted farthest-point coverage, and at most four informative scans of 640 training returns each. Hyperparameters are fixed. Continuous and PID comparisons fit a single current scan each tick.
4. **Check terrain before ranking.** Reconstruct predicted ranges. Reject high variance, invalid ranges, large raw/predicted disagreement, missing support, and ill-conditioned plane fits. On supported returns, blend 80% measured and 20% modelled XYZ. Fit local planes to estimate pitch, roll and RMS roughness. Use raw local height spread for steps. A distance transform treats rejected and unknown cells as obstacles. A circumscribed disc covers the vehicle at any yaw. An additional allowance accounts for raster cells and interpolation. The hard slope screen is conservative over all orientations.
5. **Select a subgoal, Eqs. 8–10.** Segment a discretized angular ring by available width, then evaluate its midpoint and additional directions on wide segments. Reject candidates outside the Ackermann curvature limit and candidates whose sampled swept corridor crosses a hard limit. Maxima along each path enter the pitch, roll, roughness and step cost. Cap the clearance used in the soft cost at four times the minimum clearance, to limit sensitivity to distant unknown cells. Score progress, heading and switching. Select the final goal directly when it is ahead and within a verified local stride. If a longer goal-directed corridor is clear across the next two strides, advance one reachable stride along that bearing. The stride cap keeps the terminal constraint meaningful over the short prediction horizon.
6. **Optimize, Eqs. 11–14.** The SciPy SLSQP direct-shooting solver predicts all 15 states and uses three blocks of speed/steering increments. Its objective includes position, heading, control effort, control variation, terrain cost, terminal position and terminal speed. Constraints include absolute inputs, input increments, lateral acceleration, footprint clearance and a terminal position ball. Hard pitch/roll bounds are included through the clearance field's admissible terrain mask. Validate every returned constraint before accepting a solution. Inside the final capture region, ramp the speed command to zero. A rejected next motion or failed solve issues an immediate stop command; physical stopping distance is outside the kinematic demo.
7. **Compare.** Adaptive NMPC, continuously updated NMPC and a tuned two-loop PID baseline share observations, candidate generation, footprint checks and goal conditions. The PID gains are implementation choices. The base planner ends the run if it cannot find a reachable direction. The optional recovery experiment below adds rerouting and backtracking.

### Parameters to discuss with the lab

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

For a comparison with the paper's control scheduling, run `--schedule paper --kl 2500`. The adaptive controller then holds input Nc−1 on non-novel scans through the prediction horizon and rechecks each motion. It terminates with `terminal_hold` at a local terminal ball or `horizon_expired` at exhaustion if the final goal has not been reached. This experiment isolates the hold rule; it does not supply the authors' unspecified invariant terminal controller. The default guarded scheduler keeps navigating by replanning before the buffer can run dry.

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
