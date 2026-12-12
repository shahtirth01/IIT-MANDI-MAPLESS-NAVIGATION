"""Evaluate the existing gap-centre geometry witness for the MentorPi footprint."""
import argparse
import csv
import sys

from iit_mandi_navigation import ARENA_LAYOUTS, ARENA_SCALE, Config, MiniArena
from mentorpi_profile import planning_radius


def audit(seed):
    reference = Config()
    radius = planning_radius()
    clearance = reference.clearance / ARENA_SCALE
    for number in range(1, len(ARENA_LAYOUTS)+1):
        arena = MiniArena(number, seed)
        row = arena.validate(*arena.endpoints(seed), reference)
        # The existing sampled witness subtracts body radius once. Changing
        # only that radius preserves its path and half-spacing reserve.
        lower = row["witness_footprint_clearance_m"] + reference.body_radius / ARENA_SCALE - radius
        gap = row["min_gap_m"]
        status = "witness" if lower >= clearance else "witness_uncertified"
        if gap is not None and gap < 2*(radius+clearance):
            status = "slot_too_narrow"
        yield dict(map=number, name=arena.name, seed=seed, radius_m=radius,
                   required_clearance_m=clearance, min_gap_m=gap,
                   witness_clearance_m=lower, geometry=status)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    rows = list(audit(parser.parse_args().seed))
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0])
    writer.writeheader()
    writer.writerows(rows)
