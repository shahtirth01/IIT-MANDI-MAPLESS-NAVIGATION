"""Shared nonholonomic limits for the Pi planner, adapter and relay."""
import math

MAX_FORWARD = 0.20  # m/s
MAX_TURN_RATE = 0.35  # rad/s, controlled turn trial
MAX_HEADING = math.radians(80.0)  # nominal planning and forward funnel
HARD_HEADING = math.radians(85.0) # measured excursion incl. bounded coasting recovery
