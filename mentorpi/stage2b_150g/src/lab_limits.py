"""Shared nonholonomic limits for the Pi planner, adapter and relay."""
import math

# RELAXED: lab self-consistency stops (opposite yaw, IMU peaks, scan-fit
# rejection, motion mismatch, yaw-regulation pauses) become non-fatal.
# Collision stops (proximity_hard, braking_intrusion), guard relay, the
# 150 deg heading limit and timeouts are unchanged. False = original.
RELAXED = True

MAX_REVERSE = 0.06  # m/s, straight bounded retreat only
RETREAT_DISTANCE = 0.15  # m, scan-verified target
MAX_FORWARD = 0.20  # m/s
MAX_TURN_RATE = 0.35  # rad/s, controlled turn trial
FUNNEL_ANGLE = math.radians(80.)  # conservative return corridor, independent of yaw
MAX_HEADING = math.radians(145.0)  # begin inward recovery with 5 degrees remaining
HARD_HEADING = math.radians(150.0) # measured excursion incl. bounded coasting recovery

# One planner per process. Set once at ROS startup, before Route is built.
LATERAL_LIMIT = .65
def configure_corridor(wide):
    global LATERAL_LIMIT
    if type(wide) is not bool:
        raise ValueError('wide_corridor requires a boolean')
    LATERAL_LIMIT = .85 if wide else .65
    return LATERAL_LIMIT
