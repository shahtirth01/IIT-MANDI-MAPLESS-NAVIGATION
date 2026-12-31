"""Tile coordinates are right, forward. Planner coordinates are forward, left."""
from dataclasses import dataclass
from math import atan2, cos, sin, isfinite, hypot

@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple

    @property
    def delta(self):
        return self.end[0]-self.start[0], self.end[1]-self.start[1]

    @property
    def length(self):
        return hypot(*self.delta)

    @property
    def yaw(self):
        return atan2(self.delta[1], self.delta[0])

    def project(self, position, heading):
        """Map the continuous start-frame pose into this leg's route frame."""
        x, y = position[0]-self.start[0], position[1]-self.start[1]
        c, s = cos(self.yaw), sin(self.yaw)
        angle = heading-self.yaw
        return (c*x+s*y, -s*x+c*y), atan2(sin(angle), cos(angle))

    def reached(self, position, tolerance):
        return hypot(position[0]-self.end[0],position[1]-self.end[1]) <= tolerance

def tile_legs(coords, tile_size=0.60):
    if not isfinite(tile_size) or tile_size <= 0 or not coords or len(coords)%2:
        raise ValueError("Expected a positive tile size and complete x,y pairs")
    start = (0.,0.)
    legs = []
    for right, forward in zip(coords[::2], coords[1::2]):
        end = (forward*tile_size, -right*tile_size)
        leg = Leg(start,end)
        if not isfinite(leg.length) or leg.length <= 0:
            raise ValueError("Invalid or repeated waypoint")
        legs.append(leg)
        start = end
    return tuple(legs)
