# Differences from the IIT Mandi mapless navigation paper

Reference: Imran Ali, Shaurya Dhiman, Anshul Kashyap, Anuj Nandanwar and Narendra Kumar Dhar, *Adaptive Perception and Terrain-Aware Predictive Control for Mapless Navigation in Unstructured Environment*, supplied eight-page manuscript. Equation numbering follows that copy. This is the ongoing record of corrections, unspecified choices and added behavior. A synthetic success is evidence for that particular trial. The custom CARLA experiment and the convergence assumptions in Section IV remain unverified.

## Corrections and implementation choices

| Paper location | What this implementation does and why | Evidence or open question |
|---|---|---|
| Eqs. 13–14, stored input index | Uses the last valid zero-based index Nc−1. Eq. 13 contains Nc inputs and the hold expression prints index Nc. | The CLI's paper schedule exercises that bounded hold. Confirm the intended terminal policy with the authors. |
| Eq. 23, bicycle model | Applies speed to both planar increments and adds the already time-scaled heading increment once. Uses the midpoint heading for both position increments. | Units, zero-speed, northbound motion and repeated-turn checks. |
| Eqs. 2–7, sparse GP | Fixed 4 m signal standard deviation and 0.55 angular length scale. Periodic chordal distance in azimuth avoids a discontinuity at ±π. A robust plane supplies the range prior. Analytic Gaussian variational updates use whitened inducing coordinates. Keeps four informative scans, up to 640 sampled training returns per scan and 100 inducing positions chosen by age-weighted farthest-point coverage. | Uses the reported noise 0.10 and forgetting factor 0.95. Kernel hyperparameters, prior and replacement policy are engineering choices. Small dense-GP comparison in self-test. |
| Eqs. 5–7, frames and KL | Stores world-frame observations and evaluates new returns in the last fitted sensor frame. Uses the mean forward KL over returns. Default threshold is 5 nats on the original full-size demo; Section V gives 2500. | Sensor movement and occlusion affect the score. The threshold still needs calibration with nominal and hazardous replay data. |
| Section III-B, terrain | A 0.45 m grid extends 13.5 m about the vehicle in x and y. Local planes give slope and RMS roughness. A five-position raw height spread estimates steps. The original demo uses an 80/20 measured/predicted blend after uncertainty (3.8 m standard deviation), raw/model disagreement (0.9 m), and spatial-support screening. Unknown cells reduce clearance. | The estimator can miss a ditch bottom hidden by the lip. Inspect direct observations and clearance independently. |
| Section III-B, footprint | Default simulated footprint 4.5 × 1.8 m and width margin 0.35 m. A circumscribed disc, raster allowances and a worst-orientation slope screen make checks tractable. | Conservative around tight corners. Clearance and sweep tests sample terrain at finite resolution. |
| Eqs. 8–10, base subgoals | Uses a forward angular ring with reachable short strides (3.6 m cap). Also tracks a verified direct-goal corridor in short increments. Uses absolute wrapped heading, sampled swept paths, curvature screening and a capped soft clearance cost. | The original terrain and subgoal weight values are in README.md. The cap prevents a distant edge of the sensing field from dominating soft cost. |
| Eqs. 11–12, controller | SciPy SLSQP direct shooting with three blocks of input increments. Adds 4 m/s² longitudinal acceleration, 1 rad/s steering rate, and 3 m/s² lateral acceleration limits. Uses a distance-faded cosine heading cost, 15 times terminal squared position error plus 2 times final squared speed, and a 1.8 m terminal ball. | The paper gives the stage weights and absolute input bounds. The terminal set, feedback law and invariance for these choices have no proof in this project. |
| Eqs. 6, 12–16, execution | Default guarded scheduler uses five stored commands and may replan on exhaustion without another GP fit. The optional paper schedule holds the fifth command through the prediction horizon, validates each motion and can terminate at the local terminal ball. | The optimized 15 inputs can differ from the held-input trajectory. In either mode, failure stops the synthetic kinematic plant immediately. Physical braking distance remains unmodelled. |
| Section V, sensor and evaluation | Small generated 2.5D terrain, 128 azimuth samples × 40 elevations per synthetic scan, 0.012 m jitter, 1 m goal tolerance. The paper reports a customized CARLA map, 128 LiDAR channels, 25 Hz, 100,000 points/s, 60 m range and 7 m final tolerance. Continuous NMPC and a separately tuned PID are comparison implementations. | Logs count actual GP fits, solver calls, reused commands and termination reason. Table I's 657 GP updates and 2,218 solutions cannot be reconciled without the authors' counting protocol. The CARLA adapter has not been validated against their setup. |

## 2026-12-09 · Route switching and dead-end recovery

Enable with `--recovery` under the guarded schedule. Omitting the option selects the earlier planner and its original terrain screening.

| Paper location | Added behavior and rationale | Validation or limitation |
|---|---|---|
| Section III-B, local subgoals | Evaluate reachable constant-curvature arcs followed by straight continuations up to a 12 m preview (configurable with `--lookahead`). Require a verified near stride. Rank using progress over the visible continuation, terrain cost, turning and low-clearance penalties. Try the next candidate if NMPC cannot solve for a preferred target. Refresh an invalidated stored command or near corridor. | A sensor range or preview distance gives no guaranteed detection distance. A short verified stride can still lead into a dead end. |
| Section III-B, terrain for recovery | Use locally supported raw XYZ where the GP disagrees or is uncertain. Where it agrees, allow the original 20% GP adjustment. Keep raw coverage, plane conditioning, hard slope, roughness, step and clearance checks. | This deliberately changes which observed cells pass the screen. Compare recovery with its own sensor diagnostics before attributing improvements purely to route search. |
| Sections III-B/C, branch memory | Save a pose on the driven trail when multiple feasible, visibly distinct continuations exist. If forward candidates fail, stop, choose the latest eligible decision point and track the trail backwards with a speed-limited steering controller. Each reverse step is checked on the latest scan. A blocked retreat, missing decision point or insufficient scan can terminate the run. | No planner access to the simulator's hazard coordinates. Recovery can require temporary motion away from the final goal, outside the finite-progress premise of Eq. 21. Emergency stop is a kinematic simplification. |
| Eqs. 8–10, route preference | Penalize similar departure headings near the failed decision and spatial overlap with the actual failed branch. At the returned pose, re-rank currently feasible candidates. Penalties expire 350 control ticks after return. No global cost weights or GP hyperparameters are retrained as a result of failure. | This is recent route history in world coordinates. It relies on localization and does not guarantee complete maze exploration. Tests cover reranking and expiry. |
| Section V, new fixtures | Finite ditch with an open end, a blind alley with an outside passage, and the original unbroken ditch as a negative control. CSVs distinguish verified direct distance, raw low returns, departures, retreat and reranking. Recovery plots show the true synthetic hazard for post-run interpretation only. | See the reproducible commands and measured outcomes in the README. A blank low-return field is meaningful even when the planner successfully detours. |

For future changes, revise the corresponding row and record the new evidence. Include a dated entry when a new policy or experiment changes what a run demonstrates.

## 2026-12-10 — Ten 2 m miniature terrain experiments

| Paper location | Project choice and reason | Validation and limits |
|---|---|---|
| Section V, world and vehicle | Ten finite 2 m square synthetic height fields with hills, negative steps and narrow passages. The footprint is 15 × 6 cm. Distances use a 1:30 geometric scale at the simulator boundary so the established optimizer, GP length units and cost weights retain their numerical interpretation. | Independent geometry checks bound the smooth slope, check that ditch depth exceeds the step limit, and certify a continuous route with footprint clearance along sampled line segments. They do not certify controller convergence or physical similarity. |
| Section V, initialization and observations | Uniform map draw, seeded start and goal in opposing approach zones, zero initial speed, initial heading toward goal, 3.33 cm capture radius. Synthetic LiDAR uses 192 azimuths, 72 downward elevations and 59 additional shallow/upward elevations for slope coverage. Rays outside the arena give no return. | Positions, speeds and distances in external logs use miniature SI units. Map seed and sensor seed permit replay. Geometry and a possible reference path are hidden from the controller. |
| Eq. 6 and Section V, perception trigger | The arena experiment uses a shared threshold of 375 nats and an unchanged mean forward-KL statistic. The threshold comes from stationary and 5 mm displaced scans on ten maps using endpoint seed 7001 and sensor seed 101. Full-size demo threshold is 5 and the manuscript reports 2500. | The largest nominal probe was 353.38. Seven of ten 20 cm displaced scans exceeded 375. The score depends on model fit, viewpoint, surface visibility and sensor sampling. These probes supply no ditch detection probability. |
| Sections III–V, navigation and evaluation | Recovery is enabled by default for the miniature guarded scheduler. The arena bounds and ditch rectangles are used after each run for an independent lower bound on driven footprint clearance. The navigation decision uses only its scan, pose, goal and route history. | The README records outcomes including stops. The known clearance bound covers the simulated centreline chords and circumscribed body; roughness, tire contact, grade dynamics and localization error require other experiments. |

With map and sensor seeds both 7, nine of ten navigation runs reached the goal. Map 1 stopped during retreat. All ten retained at least 0.070 m footprint clearance to the modeled hazards to three decimal places. The same geometry checks passed for 101 endpoint seeds per map. The independent endpoint-seed 7002 calibration probe also triggered on zero stationary and seven of ten 0.20 m scans.

## Paired evaluation and synthetic sensor faults (Sec. V, Table I)

The benchmark compares the three local implementations under matched endpoint and sensor seeds. It records non-goal outcomes and controller-only latency. Independent Bernoulli return dropout and configurable Gaussian range jitter are synthetic stress tests. Default jitter and the zero-dropout random stream are preserved. A paired local comparison cannot reproduce the paper's CARLA results. Layouts used to select 375 remain development data.

The --always-update ablation forces the Eq. 6 event on each eligible scan while preserving the adaptive controller’s inducing history and forgetting settings. The continuous baseline changes those settings as well.

## Additional evaluation terrain (Sec. V, simulated navigation experiments)

Maps 11–20 extend the miniature height-field evaluation with raised banks, smooth grades, tight slots and terrain that varies by seed. Positive and negative steps share the post-run footprint clearance check. The planner receives only simulated observations, pose and goal. Two deliberately inadmissible openings probe safe refusal under the conservative disc rule. Report them separately from the eight layouts with clearance witnesses. Synthetic slopes affect ray intersections; the vehicle still uses planar motion. The original ten calibration maps and KL threshold of 375 were frozen before these runs.

### Recovery and perception experiments

The revised retreat evaluates the commanded reverse increment against the current scan using five swept samples and half-sample-spacing reserve, as for forward motion. A trail waypoint behind the vehicle remains mandatory. A new scan checks the next increment. The original whole-waypoint guard is selectable for causal replay. The per-tick pose margin and swept surplus use miniature metres on arena outputs.

The displacement-only GP ablation retains Eq. 6 and GP fitting. An optional three-scan elevation history pools measured heights in local cells and vetoes high historical variance. Unknown cells still require current scan support. This adds short-term spatial memory beyond scan-only terrain gating. An opt-in horizontal odometry random walk perturbs the estimate given to the navigator. The simulator checks goal capture and geometric clearance against the true trajectory. Packetized scans simulate terrain-dependent pitch and roll at acquisition and compensate using ideal attitude and interpolated pose. The paired benchmark retains instantaneous actuation and ideal contact and inertial measurements.

### Delayed drive and object stress tests

This separate synthetic experiment extends the Sec. V comparisons. A command queue adds latency; the actuator slews toward wheel-speed and steering targets, including after a halt request. A scan-checked constant-steer corridor sets a speed cap from reaction and stopping distances. This cap is a heuristic under changing scans, curvature and queued controls. A longitudinal traction factor can vary by course section. A filtered ratio of measured ground displacement to wheel travel provides optional compensation; the experiment assumes accurate ground displacement and wheel feedback. The optional uncertainty cap scales speed by the 90th percentile of latent range uncertainty in the swept direction. These controls are isolated from the paired terrain benchmark.

First-return ray intersections add boxes representing rocks, low vegetation, an overhead obstacle or a moving obstacle. The evaluator samples body-to-object separation using a conservative horizontal disc and vertical envelope. Grass is modeled as passable; the controller gets only geometric returns. This simple model does not validate material recognition or dynamic-object prediction. Tilt tests use ideal IMU orientation and sector timestamps. Dedicated validation of realistic IMU error, lateral slip and motion prediction is still needed.

## Supplied atlas challenge

Separate image-derived height fields supply the simulated sensor for the additional challenge in image_suite. Source markers fix the endpoints. The local planner, KL threshold, body dimensions and safety settings match the frozen reference. Surface heights are quantized and inpainted from the supplied illustration. The independent clearance measure in this suite is a slope-mask proxy rather than an analytic distance to a known ditch. The results include a reconstruction sensitivity check and do not reproduce the paper's terrain.

## Heading-dependent pitch and roll

The optional --heading-aware variant applies pitch and roll limits in body coordinates to observed slope estimates. It retains the original footprint inflation, roughness, step, support and clearance criteria. A cached distance field per 5-degree heading bin bounds projected gradients over the bin. Predicted motion uses its yaw; straight candidate corridors use the corridor heading. Tilted synthetic scans in this variant use an attitude rotation whose local tangent matches the terrain gradient. This models attitude for sensing and traversability; the motion integrator remains planar. The paired atlas study isolates the heading mask from the change to four-sector, ideal-IMU scanning. See image_suite/heading-test.


## Stage 1

This entry supersedes the original simulator assumptions only for mentorpi_3d.py. Base main 405bda9b2d81d7ef59cb94c1255a79d4bb331834, with a README index added at aaaaa518ffb1eddb42e65fcadfe0a3c471033923. The paper schedule and footprint handling are ported from ab7b3a1d92be47283a27ce420a6073b9f24ed0cf. The new entry point fixes the profile without planner switches.

* Eqs. 2–7 retain the sparse variational RBF model, GP mean reconstruction, 100 inducing limit, forgetting 0.95, assumed noise 0.10, mean forward KL and strict threshold. The miniature threshold is 375 per project protocol. The manuscript reports 2500. No forced refresh, pre-placement survey or adaptive threshold. The robust plane prior, periodic embedding, training subsampling, raster and raw discontinuity screens are numerical choices.
* Eqs. 8–10 use contiguous angular segments with a width test, midpoint and wide-segment samples. The direction term is signed and wrapped. A verified direct goal takes precedence. A raster of measured and predicted support approximates the unfolded boundary. Numerical correction after the baseline replay caps reach before quantizing segments to match the 12 cm target cap. Width and swept-footprint tests remain active.
* Eqs. 11–14 use 15 prediction steps, five independent input increments with a held tail, squared wrapped yaw error, SLSQP, constrained motion and the corrected Nc−1 index. The manuscript names a terminal controller without specifying a unique feedback law. Inside the 6 cm terminal ball on non-update ticks, bounded pure pursuit with proportional longitudinal speed must reduce distance and pass the swept check. A local stall is a failure. Decreasing distance does not prove Eq. 16, recursive feasibility or convergence. There is no new subgoal merely because the local target was reached.
* Eq. 23 retains the unit-corrected midpoint virtual bicycle. Roll and pitch come from heading-resolved slopes with 28.65° limits. Yaw follows speed times tangent steering divided by wheelbase, with steering bounded by 40.11° and a lateral acceleration constraint. There is no arbitrary bound on absolute yaw. A post-run check samples center tangent attitude five times per step. This does not model suspension, wheel contact, braking during a fault or actual Mecanum dynamics.
* Section V uses internal distances scaled by 30. A centered 0.212 by 0.171 m body uses the larger 0.16 m planning radius and 0.05 m additional clearance. Goal tolerance is 1/30 m. The virtual wheelbase is 3.807/30 m. Steering, tilt and step limits remain assumptions. The 0.163 m scanner height, four sectors, ideal leveling, 192 azimuth samples and 131 elevation samples are a simulation fixture. The manuscript's CARLA sensor is different. Body occlusion and sensor latency are omitted.

[Stage 1 evidence](review-evidence/stage1/README.md) includes isolated corrections, independent checks, failures and flat controls. No hardware validation is claimed.

### Stage 1 opt-in corrections (`mentorpi_3d.py --fixed --kl 5`)

Off by default; without the flags all 32 seed-7 scenes reproduce the committed status and tick count.

| Paper location | Implemented behavior and reason | Validation and open question |
|---|---|---|
| S_k, Eqs. 2–7 | GP fit and KL use returns under the local raster only (`grid_extent`). Inducing points were spread over returns out to sensor range. | Main effect: scenes with a first-tick subgoal 2/20 → 17/20 (seed 7). |
| Eq. 2 kernel on z=[α,β] | RBF distance between unit ray directions. The previous embedding separated azimuths that coincide straight below the sensor. | With the local region: 18/20 first-tick subgoals on seeds 7 and 101; false rejection of safe cells 8.0% → 0.3% (seed 7). Kernel parameters, M=100, noise, forgetting unchanged. |
| Eqs. 21–22 | On reaching g* within the goal tolerance, or exhausting the horizon, select the next subgoal and solve NMPC with the existing GP. KL still alone gates GP fits. | Interpretation of "completed subgoal intervals"; Eq. 14 does not state it. Confirm with authors. |
| G^f, Eqs. 10–12 | Try candidates in J_SG order until NMPC solves. Segment width uses the segment's uncapped reach. | No change to costs, weights or constraints. |
| Eq. 6 δ_KL | 5 nats. Largest score for 0 and 5 mm displaced scans on maps 1–10 (seeds 7001/101) under this profile was 4.88. | 375 came from a different sensor profile and never triggered. |

Seed 7 result: **0/20 arena and 0/10 atlas goals.** Arena scenes that move: 2/20 → 18/20. Mean arena final distance 1.42 m → 1.18 m. No arena run went below 5 cm. **Atlas 12 reached −5.3 cm on the slope-mask proxy**, so these flags are not cleared for hardware. Remaining stop: `infeasible_nmpc` (16/20 arenas). Flat 130 cm also fails.
Tried and not adopted: footprint-scale slope window, other kernel length/variance, M=200/400, median reach, absolute heading in C_dir. Adding a goal-bearing candidate with median reach gave 1/20 (map 13); it is not in the paper and is not included.

### Mecanum platform, goal candidate and retrace (opt-in, 14 Dec)

| Switch | Behavior | Result, seed 7, with `--fixed --kl 5` |
|---|---|---|
| (none) | Previous patch. | Arenas 0/20, flat 1/2. |
| `--mecanum` | F_nu of Eq. 1 is a holonomic base, u=[vx, vy, yaw rate]. vy reuses the speed weights and yaw rate the steering weights. The terminal controller and retrace move sideways. | Arenas 0/20, flat 2/2. |
| `--goal-candidate` | One extra candidate on the goal bearing, checked by the same swept footprint and ranked by the same J_SG. Not in the paper. | Alone: arenas 0/20, flat 1/2. |
| `--mecanum --goal-candidate` | Best tested combination. | Arenas 2/20 (maps 1, 13), flat 2/2. Seed 5151 (unused before): the same. |
| `--retrace` | With no solvable subgoal, drive back along the trail and add 30*max(0, 1-distance/stride) to J_SG near the failed subgoal. KL still gates GP fits. | With mecanum: arenas 0/20; with both: 2/20. Many runs loop to the tick limit or are rejected while backing out. Not recommended. |

vy_max 5 and yaw_rate_max 2 rad/s, yaw acceleration 4 rad/s^2 (internal units) are placeholders, not measured MentorPi limits. No arena run went below 5 cm (analytic). Atlas runs still go below zero on the slope proxy (seed 7: -3.3 cm best combination, -11.2 cm with retrace). Not cleared for hardware.
