# Stage 2B reversal — separate experimental candidate

Parent: `experimental/mentorpi-stage2b`, commit `91bb79b219d00cf05fa21899bb9c3948834734de`. The original Stage 2B executable, source and evidence are unchanged. Align remains the verified baseline. This follow-up is an isolated attempt to correct the first physical single-box failure (left-to-right slew-limit zero crossing). See [paper differences and hardware observation](PAPER_DIFFERENCES.md).

## Reproduce offline

From the repository root:

```bash
python3 mentorpi/stage2b_reversal/build.py
bash mentorpi/stage2b_reversal/run_tests.sh
```

The transition unit test uses the reported pose/target, an assumed stationary box at the reported range, ideal synthetic LiDAR and a fixed selected target, then calls the actual NMPC. It tests the zero-transition branch and settled restart independently of subgoal selection. It does not replay the real scan or establish physical success. The additional layout sweep varies synthetic box width/offset and adds a fixed 10° left-side gap; the physical box dimensions and raw scan frames were not supplied. A safe stop is not a goal-reaching result.

## Hardware gate

Do not resume the terminated session. Reset to the original start with motors inhibited, stop previous planner and guard, verify independent physical stop, and use the new archive both for guard and planner. The package retains every Stage 2B speed, heading, scan, proximity, braking, time, travel and command lease limit. The only new automatic recovery is one qualified reversal pause of at most one second, after which fresh settled sensor checks and a fresh NMPC solve are required. Keep people outside the operating area. Run stationary dry preview first and verify the layout, then only consider a supervised low-speed trial with the same box once the stop mechanism is verified. A second unqualified zero remains terminal. Avoid sudden box tests until stationary-box navigation is physically validated.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 /tmp/MentorPiStage2BReversal.pyz --ros-args \
  -p mode:=dry_route -p enable_motors:=false -p goal_m:=1.40
```

`hold_replan:turn_transition` is the expected zero-command pause if a qualified slew-limit crossover occurs; `turn_transition_resume` is the fresh solve diagnostic. `turn_transition_timeout` is a terminal stop. No new claim of on-robot success follows from offline checks.

## Results

- All targeted reconstruction and stop-path tests passed.
- All 51 inherited acceptance runs passed (39 goal arrivals plus 12 expected protective stops); all seven inherited test scripts passed.
- The added nine approximate 0.678 m box layouts reached eight goals with the ninth producing a bounded `replan_exhausted:no_feasible_subgoal` stop. The dimensions and 10° dropout are synthetic assumptions, not lab measurements.
- See the [raw results](results.json). No claim that the real single-box run will now complete; verify experimentally.

Archive checksum:

```text
b40c6097420abde79765ac2f37f7cb82ce7a06fac22b82b87b15ddbb571236ec  MentorPiStage2BReversal.pyz
```
