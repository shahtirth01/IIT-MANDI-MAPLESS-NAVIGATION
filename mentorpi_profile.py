"""MentorPi planning geometry in physical metres, centered at base_footprint."""
import math

WIDTH_M = .171
LENGTH_M = .212
PLANNING_RADIUS_M = .16
FLAT_FORWARD_MPS = .05
FLAT_YAW_RAD_S = .15
FLAT_MODEL = "bounded_detour_shadow_v6"


def planning_radius(width=WIDTH_M, length=LENGTH_M, configured_radius=PLANNING_RADIUS_M):
    if not all(math.isfinite(v) and v > 0 for v in (width, length, configured_radius)):
        raise ValueError("Footprint dimensions and planning radius must be finite and positive")
    return max(configured_radius, .5 * math.hypot(width, length))
