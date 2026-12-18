# IIT Mandi · Mapless navigation

This project studies how a robot can reach a goal using local sensor readings without building a global map. The terrain simulator and the MentorPi lab implementation share a research question but use different sensors and motion models.

| Start here | What you will find |
|---|---|
| [MentorPi Align](mentorpi/) | ROS 2 Humble controller, frozen Python application, source and offline tests |
| [Hardware trial](mentorpi/TRIAL.md) | Single-obstacle setup, observed outcome and measurement limits |
| [Terrain simulation](simulation/) | Original simulator, twenty terrain maps, benchmarks and [archived evidence](simulation/review-evidence/) |
| [Paper comparison](PAPER_DIFFERENCES.md) | Method, adaptations and links to implementation details |

## Hardware result

In one supervised lab run, the MentorPi passed a box without contact and stopped inside its 4 cm estimated goal tolerance. The final LiDAR estimate was **(1.370, −0.022) m** for a **(1.400, 0) m** target. The estimated error was **3.72 cm** after **22.1 s**. The operator confirmed smooth motion back toward the goal line. Repeatability and independent endpoint accuracy remain unmeasured.

## Run offline

Use a separate Python environment for each project. Neither command sequence below starts ROS or drives motors.

**MentorPi checks** from the repository root in Bash with Python 3.10 or later

```bash
cd mentorpi
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
bash run_tests.sh
```

**Terrain simulator** from the repository root with Python 3.12

```bash
cd simulation
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 iit_mandi_navigation.py --self-test
python3 -m unittest discover -v
```

The original top-level simulator files now live together in `simulation/`. Run older commands from that directory. The [earlier MentorPi 3D simulation](https://github.com/shahtirth01/IIT-MANDI-MAPLESS-NAVIGATION/tree/simulation/mentorpi-3d-lidar) and experimental branches preserve their original layouts.

## Research reference

Imran Ali, Shaurya Dhiman, Anshul Kashyap, Anuj Nandanwar and Narendra Kumar Dhar, *Adaptive Perception and Terrain-Aware Predictive Control for Mapless Navigation in Unstructured Environment*. The planar lab controller adapts the method for a flat floor and a 2D laser scanner.

## Stage 2B (experimental branch only)

[Stage 2B multi-obstacle development](mentorpi/stage2b/) contains the separate `MentorPiStage2B.pyz`, explicit experimental source overlays, offline regression and scenario tests, and [paper differences](mentorpi/stage2b/PAPER_DIFFERENCES.md). This is not a new hardware result; Align remains the single-obstacle hardware baseline.

[Stage 2B reversal follow-up](mentorpi/stage2b_reversal/) is a separate experimental candidate for the observed slew-rate zero crossing; the prior Stage 2B package remains intact.

[Stage 2B reversal V2](mentorpi/stage2b_reversal_v2/) extends the qualified transition and tests doubled NMPC subgoal tracking costs. **Dry-route only**: offline results identify five previously successful goal cases that now safely stop.

The same V2 transition fix is also packaged with the original cost weights: `MentorPiStage2BReversalV2BaseWeights.pyz` passed the offline acceptance matrix (39 expected goal arrivals and 12 protective stops), and is preferred for the next stationary preview. Both profiles still require real-robot validation.

[Stage 2B resilience experiment](mentorpi/stage2b_resilient/) addresses low-positive motion discrepancy, qualified shorter subgoals, alternate NMPC target and observed outer-side congestion. All hard guards are retained; terminal-only weight doubling was selected by offline comparison.

[Stage 2B side-commitment experiment](mentorpi/stage2b_commitment/) addresses the reported repeated side changes and second verified zero-crossing. Offline candidate, with unchanged collision and emergency-stop protections; real robot performance is unverified.

[Stage 2B LabAudit — 18 December](mentorpi/stage2b_audit/) contains the audited experimental executable, [lab runbook](mentorpi/stage2b_audit/LAB_RUNBOOK.md), paper comparison, tests and results. No changes to the frozen Align baseline. Offline evidence only.
