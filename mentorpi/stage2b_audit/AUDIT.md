# Executable source audit — 18 December 2026

Reviewed the actual Python archive, not just the previous source folders. All twelve executable modules in Commitment were compared with Align. Changes are isolated to this experimental branch; immutable archives are verified in build.py. The active code does not use Nav2, a global map or depth camera.

| Module | Finding / decision |
|---|---|
| __main__.py | Separate planner and guard entry points, dry default. Retained. |
| lab_limits.py | Consistent 0.20 m/s forward, no strafe, 0.35 rad/s yaw and ±80° signed envelope; retained for this controlled flat-floor trial. |
| planner.py | A-VSGP kernel, inducing relocation, discounted likelihood, global and local KL; force refresh on raw block/reopen. No change. |
| route.py | Repeated selection under KL refresh, unconditional start-point reserve, short infeasible prefixes and terminal zero proposals can cause oscillation or premature termination. Dwell, side preference, bounded reserve, supported raw-sector fallback, fresh recovery. |
| nmpc.py | Preserve full hard swept constraints. Separate intermediate physical validity from full terminal monotonicity. Add explicit turn-first recovery seeds; compare large tracking weights. |
| avoid.py | Enforce physical checks and command-integrated motion comparison; verified zero replan holds, bounded retry episodes, short fit-overlap pause, goal-scaled travel. Real stationary response is not a false positive by default. |
| progress.py | Fixed initial scan can lose overlap after translation/yaw. Bounded originally anchored keyframe; no unbounded rolling frame. |
| robot.py | Preserve stamped sensor admission, lease/watchdog, three valid proposals, physical command caps and emergency-stop path. Check direct motor publisher count before nonzero request. |
| route_guard.py | Preserve zero latching on lease expiry/alternate Twist. Add direct motor publisher topology gate and runtime check. No bypass of independent operator stop. |
| visibility.py | Swept rectangular support and unobserved wedges; retain. 8 cm feature assumption limits applicability. |
| escape.py | Preserve secondary leading-strip coverage checks. |
| arc.py | Restrict diagnostic yaw pulse to shared hardware command cap. |

The route remains forward-only because the confirmed hardware trial used that mode. Reversing, strafing, unbounded angles, long-range fixed-reference registration and arbitrary removal of collision/estimator gates are not validated. The 2 m requested-goal cap remains; this is deliberate, not a promise of 7–10 m operation. The planner's extra clearance cushion is distinct from hard collision and braking protection.

See PAPER_DIFFERENCES.md for algorithm and numeric changes; results.json has individual test outcomes. None of these simulated or injected tests certify physical braking, response, data quality, or an actual collision-free route.
