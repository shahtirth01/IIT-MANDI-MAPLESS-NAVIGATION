# MentorPi V5.2.9 and lab ablation — experimental checkpoint

Archived on 2026-12-16 from the laboratory debugging session. These are exact copies of the artifacts used or supplied during the session, not a new controller release. Do not deploy as a validated navigation system.

## Contents
- MentorPiV529Local.pyz — regular V5.2.9.
- MentorPiLabAblation.pyz — bounded supervised angular-gap advisory experiment, not for obstacle-filled or unattended runs.
- mentorpi_local_guard_v527.py — independent command relay/watchdog.
- V529_axis_transition_fix.patch — separate proposed fix; not applied to the archived V5.2.9 executable.
- mentorpi_live_scans.json — original 30 stationary scans; Python JSON reader accepts the recorded NaN values. These are the earlier left-gap setup, not the later cardboard-repositioned recording.
- source/v529 and source/lab_ablation — exact extracted Python source of each archive.

## Open issues and evidence
- Original setup: about 16.49 degrees of missing returns at 89.56 degrees left; forward and left blocked by coverage. The candidate allowed rightward movement on all 28 fresh scans. Moving cardboard directly left in a subsequent stationary capture gave 28/28 fresh forward proposals. Neither test establishes physical clearance.
- V5.2.9 physical trial: lateral command repeatedly cycled -0.014, -0.007, 0 m/s; 20.1 s, estimated (0.013,-0.136) m, 0.2075 rad heading drift, 201 solves, zero reuse, time limit. Proposed patch checks target direction before accepting transition; stationary replay only.
- Stationary KL was reported 4.93–5.49 against threshold 1.5; threshold needs calibration.
- Lab ablation: forward commands 0.04, 0.08, 0.10 m/s, estimated (0.351,0.001) m, heading 0.0035 rad, 4.01 s, 41 solves, zero reuse, estimated_goal. Operator observed NO physical movement. Guard reported GUARD_ACTIVE. This does not establish physical command execution or real goal attainment.
- Raw odometry is command-derived, so the estimated position can advance without wheel motion.

## Next diagnostic
Investigate command delivery from planner through guard, /cmd_vel, controller, /ros_robot_controller/set_motor, STM32 and wheels. Check minimum effective speed and independent actual displacement; preserve known-obstacle stopping and watchdog protections. Do not modify manufacturer drivers without evidence. Do not conduct unattended or armed tests without verified stopping and physical cutoff.

No Nav2, SLAM, depth or laptop-side computation in this experiment. No new hardware test was conducted for this archival commit.
