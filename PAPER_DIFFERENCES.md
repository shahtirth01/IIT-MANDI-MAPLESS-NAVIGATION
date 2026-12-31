# Implementation notes

## Tile navigation and shadow comparison

- **III.B–C, equations 8–14.** The lab wrapper supplies successive absolute tile targets to test multi-leg navigation. The 0.15 m endpoint clearance check is separate from braking and trajectory checks. The planner registered both arrivals on the (10, 10) to (10, 18) trial. Physical endpoint accuracy remains unmeasured.
- **IV, evaluation.** A parallel scan matcher compares localization against the baseline without feeding corrections to the controller. This isolates estimator differences during extended dead reckoning. The two estimates ended about 0.93 m apart in the recorded shadow run. That separation measures disagreement, not absolute accuracy. Closed-loop validation remains open.

## Earlier profiles

The [simulation record](simulation/PAPER_DIFFERENCES.md) covers terrain generation, sensor models, recovery and evaluation against the supplied manuscript. The [Align development record](mentorpi/PAPER_DIFFERENCES.md) is preserved byte for byte with the lab archive. Later entries supersede earlier profiles. See the [current hardware limits](mentorpi/README.md) for the frozen configuration.

| Paper section | MentorPi implementation | Scope and evidence |
|---|---|---|
| II and III.A, equations 1–7 | A sparse Gaussian process models planar laser directions. KL divergence controls updates. | The 2D scanner cannot measure terrain elevation, pitch feasibility or drop-offs. |
| III.B, equations 8–10 | Candidate subgoals come from visible sectors. On sparse selection failure, Align searches the existing 2° bins within qualified sectors. | The fallback keeps clearance and visibility checks. Synthetic pose comparisons evaluate one decision at a time. |
| III.C and IV, equations 11–14 | A sampled predictive controller commands forward speed and yaw. It can reuse up to three controls from a solve. | Lateral commands are disabled on the Mecanum platform. Hardware evidence covers one successful box detour. |
| Platform integration | Align estimates translation from the initial scan and yaw from the IMU. When overlap fails it can retry registration with the last accepted angular correction. | The reference remains fixed. The successful run does not isolate which change enabled completion. |
| Lab evaluation | The relay enforces expiring commands. A bounded pause can restart automatically. Goal completion uses a 4 cm position tolerance. | The [trial](mentorpi/TRIAL.md) reports estimated position. It does not establish a stopping distance or safety guarantee. |

## Stage 2B experimental branch

See [Stage 2B experimental implementation notes](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b/PAPER_DIFFERENCES.md) for localized KL updates, raw subgoal invalidation, direct-path reopening, prior-command stopping-corridor protection, forward-only goal-region approach, bounded goal-blocking retries and the finite experimental runtime. The frozen Align files remain unchanged. Results are offline synthetic/mocked tests only; this is not evidence of multi-obstacle hardware performance.

## Stage 2B reversal follow-up (separate experiment)

[Reversal transition notes](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_reversal/PAPER_DIFFERENCES.md) document observed `target_blocked` and `no_progress` during a stationary-box hardware trial, the reconstructed NMPC yaw-rate zero-crossing, and a one-time bounded settled zero-command hold followed by fresh replanning. No general no-progress recovery or relaxation of protection is introduced. The prior Stage 2B and Align artifacts remain unchanged.

## Stage 2B reversal V2 (separate tuning experiment)

[Visibility reversal and tracking-weight notes](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_reversal_v2/PAPER_DIFFERENCES.md) document the bounded visibility-invalidation transition, diagnostic-only cached lookahead, fresh feasibility checks, and doubled subgoal tracking weights. The doubled-weight profile regressed in five synthetic multi-obstacle cases; it is not recommended for powered trials. Prior artifacts and safety constraints are unchanged.

The controlled ablation retained the original weights in a second archive (same visibility-reversal logic), passing all 51 acceptance cases. Running-position-only doubling reached 38/39 expected goals and all 12 required stops; one travel-limit stop remained. See the linked detailed comparison. 

## Stage 2B resilience experiment

[Resilience notes](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_resilient/PAPER_DIFFERENCES.md) compare bounded stopped motion re-verification, secondary qualified GP-sector searches, an observed-side congestion penalty, and one alternate constrained NMPC solve. Terminal-only subgoal pose-error doubling is preferred to running-only doubling in the tested scenarios. These are offline experiments, not a general hardware safety or convergence claim.

## Stage 2B side-commitment experiment

[Side-commitment notes](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_commitment/PAPER_DIFFERENCES.md) document a soft side-switch cost and bounded, freshly verified yaw zero-crossing holds after the reported multi-obstacle failure. The original safety limits and terminal-only doubled cost are retained. Offline: 51/51 ordinary cases, six approximate two-box goals, eight of nine stress goals; actual robot validation is still pending. The failed high-noise stress case still stops safely.

## Stage 2B LabAudit (18 December)

[LabAudit paper differences](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_audit/PAPER_DIFFERENCES.md) describe the per-module audit, raw-supported fallback, bounded stopped recovery, separation of extra planning cushion from hard physical safety, short anchored scan-registration bridge and direct motor topology gate. The 4x and 16x tracking cost ablations favor retaining 10/90 for reliability. Offline results: 51/51 acceptance, 6/6 added two-box, 9/9 stress, 17/18 lagged/noisy wider-room goals. Hardware validation remains pending.

## Stage 2B Fit convergence follow-up (18 December)

[Fit paper differences](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_fit/PAPER_DIFFERENCES.md) describe the reported update-only registration rejection after a single-box detour, previous accepted yaw-seed retry, and bounded zero-command convergence hold. No GP, KL, NMPC, hard safety or goal tolerance change. [Offline results](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_fit/results.json): 39/39 arrivals, 12/12 expected protective stops, 9/9 stress arrivals, 17/18 lagged/noisy arrivals (same scan-overlap exception as parent); all focused and seven inherited suites passed. The firmware and lab hardware replay are unverified.

## Stage 2B Heading recovery follow-up

[Heading recovery](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_heading/PAPER_DIFFERENCES.md) separates the nominal +/-80 deg planning envelope from the measured +/-85 deg hard excursion, allowing only bounded stopped inward correction outside the nominal envelope. Hard clearance, visibility, motor and emergency protections unchanged. Broad angular-tail tightening rejected (37/39 ordinary arrivals, 16/18 lagged). Selected candidate: 39/39 ordinary arrivals, 12/12 protective stops, 9/9 stress, 17/18 lagged/noisy, seven inherited tests and focused overshoot tests. No actual scan replay. See [results](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/blob/f0e56db9d54cbe22acb2c9ecc0ac45cc4a01e8e0/mentorpi/stage2b_heading/results.json).
