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

## Stage 2 · lab2d only

This branch retains the historical simulator unchanged. The planar controller is a separate research adaptation of the supplied eight-page Ali et al. manuscript. No Stage 1 calibration or results are transferred.

| Paper | Stage 2 implementation | Rationale and open question |
|---|---|---|
| III-A, Eqs. 5–7 | Azimuth on the unit circle, chord-distance RBF, 48 uniformly spaced inducing inputs, observations 2 − min(range, 2) in metres. Whitened H = K_nm L^(-T). For Gaussian likelihood the optimum whitened covariance is (I+A)^(-1), mean is covariance times b. Discount A and b by 0.35 raised to elapsed scans, then add HᵀH/σ² and Hᵀy/σ² respectively on accepted scans. Mean KL(observation ‖ predictive including noise) above 1.5 triggers update, σ = 0.045 m. | Short memory limits stale body-relative evidence. Fixed model parameters are engineering choices, without stationary MS200 calibration. This projects range risk onto one angular dimension. There is no inferred ground or terrain height. |
| III-B, Eqs. 8–10 | Test straight swept disks on 3° rays within ±105° of the goal bearing at 20, 38, 75 and 110 cm capped at goal range. Clearance from every relevant return uses point-to-segment projection. Disk erosion replaces explicit segment width tests. Rank feasible rays by distance, unsigned goal alignment, clearance, previous world subgoal displacement, GP lower range confidence and uncertainty. Prefer a fully visible direct goal. | A Mecanum chassis can translate sideways while holding yaw. A 16 cm disk plus 5 cm clearance, 2.6 cm hard reserve and normally larger approach reserve handle sampling and lag. Fresh raw returns always veto unsafe predictions. Finite angular sampling, occlusion and distorted scans still limit safety. |
| III-C, Eqs. 11–14 | Finite shooting over rate-limited body velocity sequences. 15 steps of 0.1 s integrate rotated planar velocity and yaw. Penalize translation error, launch yaw error, effort, increments, inverse clearance and terminal position error. Reject sampled disk violations. Refresh at novelty, short range or after at most three controls. Check every stored command against a fresh half-second motion preview. | Three velocity components replace Ackermann speed and steering. The restricted sequence family and terminal penalty omit a certified invariant terminal set. No transfer of the paper’s convergence guarantee. Safety stops override slew limits. Subgoal changes do not command a stop. |
| IV, evaluation | Static ray-cast rooms and seeded slip with independent disk clearance auditing, plus separate noisy sensor runs. | See lab2d/README.md and results. Real braking, timestamp alignment, scan coverage and Pi execution deadlines remain unverified. |

The post-stress fallback in III-B's planar adaptation allows at most 21 cm of travel with a fixed 25 cm center radius when the growing reserve rules out all candidates. See the two goal tolerance misses and initial entrance failures in the Stage 2 report.

### Stage 2 stationary MS200 replay (III-B and III-C)

The original controller rejects any return gap above 4 degrees. That prevented all 90 stationary scans from reaching subgoal selection. The new diagnostics separate the planner proposal from coverage screening so that rejected decisions can be studied offline. A directional experiment flags any such gap on the leading half of the translating disk, enlarged for the sensor offset. It neither imputes missing ranges nor authorizes motion. The ROS controller continues to require full coverage. See lab2d/SCAN_REPLAY.md for the scope, measured limitations and missing timing information.

### Wall recording, stationary validation of the III-B coverage diagnostic

The 0.30 m wall replay uses a stationary pose and a centered 16 cm disk. It measures distance to recorded endpoints along the entire proposed center segment. The 30 frames include two quality rejections, which are logged and reset the offline sequence. No physical clearance guarantee follows from a stationary scan. The live guard remains unchanged. See lab2d/SCAN_REPLAY.md.

The stationary readiness monitor adds an experimental three-scan confirmation rule for III-B/III-C diagnostic proposals after any interruption. No command is transmitted and the ROS actuator latch is unchanged. See lab2d/SCAN_REPLAY.md for four stationary recordings and the remaining need for live timing validation.

### Long laboratory runs and recovery experiments

- III-A and III-B. The long-run directional experiment checks unknown sectors against proposed and recent translations every scan, including cached commands. It never labels a no-return sector free. See LONG_RUNS.md for held starts in the recorded data. The strict main ROS adapter remains unchanged.
- III-B. The experimental recovery FSM retains recent odometry-transformed occupied endpoints, a chosen avoidance side, hit distance, failed subgoals and traversed breadcrumbs. This extends the paper's switching cost to handle local minima. It remains simulation-only. Four frames span 0.3 s in the simulator. Empty sectors cannot be cleared by history.
- III-C. Optional cautious shooting bounds lateral speed to 0.055 m/s and lateral changes to 0.014 m/s per 0.1 s. A second variant checks a rollout with 30% lateral loss as well as nominal motion and increases the approach reserve. No invariant terminal set or safety proof is claimed. Historical defaults are preserved.
- IV. See LONG_RUNS.md and long_results for the 7–10 m benchmark, slip sensitivity and failure cases. Synthetic scan gaps and odometry errors are controlled assumptions. Hardware timing and braking remain open.

### Stationary yaw diagnostic v2

The live launch preview previously treated a nonzero yaw rate above 1e-8 rad/s as rotation when angular gaps existed. A single stationary odometry sample showed zero translation and 9.206785118552939e-06 rad/s yaw. For the stationary preview only, zero both-axis translation and |yaw rate| at or below 1e-4 rad/s qualify as still. This provisional threshold requires live evaluation. Other nonzero motion holds the stationary test. Actual motor commands and the moving controller keep their original guards.

yaw_replay.py injects the sample into 120 stationary scans at a 0.30 m goal. The wall sequence gives 28 straight proposals and two quality holds. The side sequence gives 30 proposals. All open-room and frontal sequences hold for leading gaps. These are counterfactual tests. They cannot establish how many of the 17 live motion rejections shared that cause. Route preview v2 reports that count for new frames plus measured maxima and a leading gap diagnostic. The reported span is a chord at the outer local preview radius, not inferred free space. Coverage limits are unchanged.

### Stationary preview V3

The 1 m live preview reported 59 motion holds and one timing hold. The translation maximum was 1.225018287009227e-78 m/s and yaw peaked at 0.00014256876020462612 rad/s. V2 required exact zero translation and at most 0.0001 rad/s yaw. V3 treats finite planar speed up to 0.000001 m/s together with absolute yaw rate up to 0.0002 rad/s as stationary for this publisher-free diagnostic only. The new counter counts tracking proposals that V2 would have rejected for motion. This is a hardware diagnostic outside the paper's perception and NMPC stages. The moving controller, coverage and timing checks are unchanged.

25 unit tests passed. The 210 standard replay decisions were unchanged. Injecting both maxima together on all 120 saved scans for a 1 m preview matched zero velocity throughout. Side and wall yielded 30 and 28 tracking decisions respectively, with two wall quality holds. All 60 clear-path and front-obstacle frames held for leading gaps. These recordings lack synchronized odometry and cannot establish live tracking or physical clearance.

### Stationary preview V4

The box trial had 53 leading-gap holds and no straight-ahead gap summary. The coverage veto follows proposed translation, whereas V3 telemetry only summarized the forward sector. V4 records rejected proposal bearings and the widest blocking gap in the robot frame using the veto's own mask. A yaw proposal with missing sectors is labeled rotating. This diagnostic is outside the paper's planning and NMPC stages. No clearance or coverage threshold changed. Mirrored 30 degree proposals with gaps near plus or minus 120 degrees reproduce the discrepancy synthetically. All 26 tests passed and the 210 replay rows matched V3. The actual box trial's missing sectors remain unknown until measured.

### V5 stationary detour preview

In the two-bottle trial 52 initial proposals at +30 degrees failed coverage. The widest reported blocking gap was centered at +126.2 degrees with width 7.9 degrees. Its edge at 122.25 degrees is only 92.25 degrees from the proposed translation. The disk check includes approximately 8.4 degrees of mounting and heading margin beyond 90 degrees.

The stationary preview now retries a rejected lateral detour once when straight-ahead coverage passes. During the paper's subgoal ranking stage the retry excludes uncovered bearings, nonforward rays and targets closer than 0.35 m. It uses the same GP and reruns shooting NMPC. All 15 controls must pass directional coverage with no reverse and the first command must pass a braking preview. No gap interpolation, change to the moving controller or motor output. Initial veto counts include recovered frames. Independent launches may disagree on direction.

28 tests passed. All 210 historical replay rows matched V4, including 120 leading gap holds and two quality holds. Synthetic scene() sweep in test_detour.py with signs +/-1, distances 0.46 to 0.66 m by 0.04 m, offsets 0.01, 0.03, 0.05 m and nominal gap widths 6, 8, 10 degrees yielded 108/108 alternate proposals with one missing flank sector. With mirrored gaps on both sides 88 held and 20 still had a covered proposal. These are initial control decisions only. No complete route, measured clearance or hardware result follows from these counts.

### Straight commissioning trial

straight.py runs the persistent corridor controller through the ROS adapter for a fixed 0.30 m straight goal. The paper's GP, KL, subgoal selection and shooting NMPC remain unchanged. No detours or lateral commands are allowed in this commissioning mode. V5's alternate proposal logic remains preview-only. The adapter uses /odom_raw for command-integrated straight progress to avoid the platform EKF and checks /imu for unexpected yaw independently. Raw progress does not measure wheel travel or slip.

Three consecutive accepted frames precede the first proposal. The unchanged simulated ramp starts at 0.04, 0.08 and 0.10 m/s. No minimum speed is forced. A simulated command-integrated run entered the 3.5 cm tolerance at about 26.7 cm. Real travel can be shorter, particularly during deceleration. A 4 s trial timeout, tube clearance check, scan interval check, command limits, latching stops and independent watchdog bound the test. Both motor opt-ins default off. A dry trial with unchanged odometry should time out or stop earlier on a guard or stop request. Run from lab2d with python3 straight.py for dry mode.

34 tests passed including mocked callbacks for shutdown, stale input, conflicting /cmd_vel publishers, watchdog, stop service and estop topic. No ROS transport, wheel motion, independent motor watchdog or physical stopping distance verified here. Other driver inputs can bypass /cmd_vel. Isolate them before powered testing.

### Static coverage and continuous replay audit

coverage_audit.py and trial_replay.py take the scan archive and wall JSON as positional inputs. No runtime or paper algorithm changes. The first tests the straight trial's 0.27 m tube around a 0.38 m segment plus its original directional coverage check. Even pooling all 30 clear_path frames left insufficient coverage. All 30 front obstacle frames violated the tube. Side obstacle passed 30/30 and wall passed 28/30 with two invalid scans. Pooling assumes no motion and is offline only.

With ideal synthetic 10 Hz stamps, zero raw odometry and zero IMU yaw rate, the continuous trial stopped on frame one in clear_path (leading gap) and front_obstacle (corridor obstacle). Side obstacle gave 28 proposals after two confirmation frames. Wall stopped on frame ten for scan quality after seven proposals. No recorded motion or live ROS timing was available. This cannot predict a completed drive. No private lab scans are included.

### Supervised straight 7 degree experiment

The separate straight:supervised_lane entry point uses a 7 degree maximum leading gap only for the fixed 0.30 m straight commissioning trial. The normal controller and straight:main remain at 4 degrees. This engineering parameter is outside the paper's physical width criterion. No change to GP, KL, subgoals, NMPC, timing, tube or stop logic. Motor output remains off by default. For a supervised, physically inspected empty lane only. A missing 7 degree arc at the far end of the checked tube (0.662 m from scanner) spans about 8.1 cm and could hide a narrow object. Raw command odometry cannot establish physical clearance or distance. No use around people, moving objects, drop-offs or obstacles.

The 6.44 degree synthetic case passed, a 7.01 degree gap during motion stopped, and an observed obstacle vetoed the trial. Run trial_replay.py with the two recordings and --clear-lane. The old open path and front obstacle held on frame 1, side obstacle produced 28 proposals, and wall held at frame 10 for scan quality. No live 6.44 degree recording was available. One initial mock dry test failed to publish a decision and passed on retry. Mock receipt timing now follows the synthetic ROS time and watchdog tests assert stop before another timer callback. All 43 tests passed three consecutive runs. No hardware motion verified.

### Supervised lane time budget

The 7 degree straight trial now has a six-second maximum from its first tracking proposal. Both the control callback and watchdog use Trial.timeout_s. The ordinary straight trial retains four seconds. This commissioning limit is outside the paper's methodology. The target, early stops and speed limits are unchanged. A longer budget does not correct open-loop odometry or guarantee distance. Package and configuration verified without running a simulation or moving hardware.

### Ten-second supervised lane budget

The 7 degree lane trial now allows up to 10 s from the first tracking proposal, with an independent 10 s startup window. The final console line reports the latched reason and elapsed wall time since that proposal, including shutdown processing. This is a commissioning change outside the paper. The 0.30 m target, 0.035 m goal tolerance, speed cap and earlier stop checks remain unchanged. The ordinary straight trial remains at 4 s. Verified the packaged configuration and source without running a simulation or hardware. Command-integrated odometry cannot confirm wheel travel.

### Explicit operator start for the supervised lane

MentorPiReady.pyz uses straight:supervised_lane. The motor-enabled trial waits up to 60 s for three consecutive accepted scans and a local START line typed in the foreground terminal while READY. A fresh accepted scan must confirm within 180 ms. A coverage or transient timing rejection resets the streak and cancels the request. A detected corridor obstacle still aborts a powered trial. Motion faults latch and cannot automatically resume. A leading gap prints its center and width in degrees. The 10 s run budget starts at the first tracking proposal. Dry mode has no velocity publisher. No paper algorithm or clearance thresholds changed.

Tested the local terminal reader with a pseudo-terminal and five gate/adapter unit tests, including callback-level stop and readiness revocation checks. The test initially used inconsistent mock clocks and was corrected to use the same time in both modules. No hardware run or physical stop verification.

### Empty-lane straight commissioning only

The straight:empty_lane package entry point explicitly omits angular-gap vetoes before and during the supervised 0.30 m trial. The default and 7 degree controllers retain their existing checks. The paper's GP, KL, subgoal and shooting calculations are unchanged. Three accepted frames, a foreground START and a fresh confirmation scan are required with motor opt-in. The 90 percent scan quality check, detected obstacle tube, freshness, stop latch, 0.10 m/s ceiling and 10 second limit still apply. Missing topics are reported.

A missing sector can hide a whole object. READY indicates command readiness only. No physical clearance or measured travel is established. Use only on an independently inspected, isolated empty level floor, with physical power cutoff available. No obstacle avoidance demonstration in this mode. Six gate and mocked adapter tests passed, including a missing angular sector, detected obstacle, bad scan, stale inputs, command conflict, watchdog and stop callbacks. No physical trial verified.

### One-metre supervised box detour

MentorPiDetour.pyz runs avoid:main. Independent of straight commissioning, this uses the planar GP/KL update, subgoal scoring with side commitment, cautious shooting NMPC with a second lateral-loss rollout, and four scans of occupied endpoints. No reverse or yaw commands. The target is 1 m forward, with 5 cm estimated goal tolerance, speed cap 0.10 m/s, lateral cap 0.055 m/s and 25 s maximum. Stop limits also include 1.8 m estimated path and 0.60 m estimated lateral displacement. Only for a single supervised stationary soft cardboard obstacle in an otherwise clear indoor space. Start requires five returns in the central strip at 0.35 to 0.70 m. During travel three returns must remain within 0.20 m of the estimated initial reference. This heuristic can lose the box or confuse it with another object.

The detour mode removes the fixed 150 ms latest-message skew test. It selects recent raw odometry and IMU samples nearest each scan time, keeping the 250 ms freshness checks on stamps and receipts and the motor watchdog. There is no fixed per-gap veto. Overall scan quality remains checked. Blind sectors may hide hazards. Command-derived raw vx and vy are integrated at matched odometry timestamps because the driver raw pose omits lateral motion. IMU yaw rate acts only as an independent guard. No localization or fusion added. Side slip, actual clearance, endpoint and hardware stopping remain unverified. Publisher off by default. Powered mode requires enable_motors, confirm_detour and local START. Isolate other command sources first.

Ten input, gate and mocked callback tests passed after synchronizing mock clocks. Initial lateral proposal and stops on stale input, watchdog, quality, proximity, loss of reference and emergency stop were exercised. No physical trial or complete route demonstrated.

### General supervised one-metre run

MentorPiAuto.pyz uses avoid:main. Supersedes the fixed box trial. Both required box presence and reference persistence are removed. Ordinary forward and diagonal travel use the existing GP/KL, subgoal search and shooting NMPC. Missing angular sectors can conceal hazards. The operator must inspect and isolate the entire area, including behind the robot, and have physical cutoff access.

A frontal hit within 0.31 m of the base origin and within the central +/-0.21 m strip can trigger brake, short reverse, then lateral replanning. Hard proximity and buffered clearance stops take priority. Recovery uses a separate local controller outside the paper. Reverse is commanded at 0.06 m/s until about 0.08 m estimated displacement, sufficient front clearance or 1.4 seconds, with stop before each direction change. It checks the rear swept tube and current angular visibility at every step. The clearer observed side is selected and NMPC tracks a short lateral target before returning to goal tracking. Inadequate clearance, inability to recover or repeated failure stops the run. Fixed heading, no rotation. Travel is command-derived and cannot verify slip or 5 cm clearance.

14 input, adapter, operator-gate and recovery unit tests passed, including no initial obstacle, losing the box, missing rear observations, a new rear obstruction, reverse without clearance gain and right-side selection. No physical run, physical braking or completed detour verified. Existing operator START, freshness, watchdog, 25 second and velocity limits remain.


## 2026-12-16 — V5.2.9 and lab ablation archival checkpoint

Archived separately under lab2d/experimental/v529-lab-ablation. Existing Stage 1 and Stage 2 code is unchanged.

| Paper location | Experimental implementation and rationale | Evidence or open question |
|---|---|---|
| III-A, Eqs. 5–7 | Retains planar sparse GP and KL trigger; threshold 1.5 remains a commissioning assumption. | Stationary KL reported 4.93–5.49; no calibrated threshold. |
| III-B, Eqs. 8–10 | Restores alternative axis directions after overrestrictive direction preference; gap veto is an added coverage heuristic, not a paper requirement. Lab ablation logs angular-gap advisories rather than vetoing them, retains measured-obstacle checks and is bounded to an inspected empty lane. | 28/28 fresh stationary proposals on repositioned setup; unknown sectors may hide objects. No clearance proof. |
| III-C, Eqs. 11–14 | Finite shooting and mecanum rate limits, with separate proposed axis transition patch to prevent braking towards an infeasible target axis. IMU heading correction and independent relay/watchdog are engineering additions. | V5.2.9 exhibited lateral stop-start cycling and heading drift; patch validated only in stationary replay. Real braking and lateral speed calibration remain open. |
| IV–V, experimental validation | Command-derived raw odometry, limited supervised trials, no independent wheel displacement measurement. | Ablation estimated 0.351 m in 4.01 s but operator observed zero motion despite GUARD_ACTIVE; false goal detection. Motor execution chain unresolved. No physical navigation success claimed. |

See the checkpoint README for observed logs, provenance and next diagnostic. This commit archives artifacts without modifying their bytes or deploying them.
