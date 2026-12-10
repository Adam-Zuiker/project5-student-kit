"""planning/space2d.py — The `/plan_path_2d` world: a point in a rectangle
among circular obstacles (spec/MOTION_API.md, "/plan_path_2d").

Validity (exact, from the spec):
  - a point p is valid when x_min ≤ p.x ≤ x_max, y_min ≤ p.y ≤ y_max, and
    ‖p − center‖ > radius for EVERY obstacle;
  - a segment is valid when every point on it is valid. The boundary is
    convex, so the segment is inside it exactly when both endpoints are;
    it touches a disc exactly when the distance from the disc's centre to
    the segment is ≤ radius.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import List, Sequence, Tuple

Point = Tuple[float, float]

def dotp(a, b):
    return sum(x * y for x, y in zip(a,b, strict=True))

def subtract(a, b):
    return tuple(x-y for x, y in zip(a,b, strict=True))

def add(a, b):
    return tuple(x+y for x, y in zip(a,b, strict=True))

def scale(a, scale):
    return tuple(scale*x for x in a)

@dataclass(frozen=True)
class Boundary2D:
    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def contains(self, p: Point) -> bool:
        return self.x_min <= p[0] <= self.x_max and self.y_min <= p[1] <= self.y_max


@dataclass(frozen=True)
class Circle:
    cx: float
    cy: float
    radius: float


def point_valid(p: Point, boundary: Boundary2D, obstacles: Sequence[Circle]) -> bool:
    if not boundary.contains(p):
        return False
    x, y = p
    for c in obstacles:
        if math.hypot(x - c.cx, y - c.cy) <= c.radius:
            return False
    return True


def segment_valid(a: Point, b: Point, boundary: Boundary2D, obstacles: Sequence[Circle]) -> bool:
    """True when every point of the segment a–b is valid.

    Exact, not sampled (handout, "The 2-D segment test"):
        d = b − a
        t = clamp(((c − a) · d) / (d · d), 0, 1)      (t = 0 if a = b)
        distance = ‖c − (a + t·d)‖     the segment touches the disc when distance ≤ radius
    """
    if not point_valid(a, boundary, obstacles) or not point_valid(b, boundary, obstacles):
        return False
    dir = subtract(b, a)
    for c in obstacles:
        c_t = (c.cx, c.cy)
        t = 0 if a == b else min(max(dotp(subtract(c_t, a), dir) / dotp(dir, dir), 0), 1)

        dist_coor = subtract(c_t, add(a, scale(dir,t)))
        dist = math.hypot(*dist_coor)

        if dist <= c.radius:
            return False
    return True

class Space2D:
    """`PlanningSpace` for a point in the plane (see planning/rrt_connect.py)."""

    def __init__(self, boundary: Boundary2D, obstacles: List[Circle]) -> None:
        self.boundary = boundary
        self.obstacles = obstacles

    def sample(self, rng: random.Random) -> Point:
        b = self.boundary
        return (rng.uniform(b.x_min, b.x_max), rng.uniform(b.y_min, b.y_max))

    def distance(self, a: Point, b: Point) -> float:
        return math.hypot(b[0] - a[0], b[1] - a[1])

    def steer(self, a: Point, b: Point, step: float) -> Point:
        d = self.distance(a, b)
        if d <= step:
            return b
        f = step / d
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))

    def motion_valid(self, a: Point, b: Point) -> bool:
        return segment_valid(a, b, self.boundary, self.obstacles)

    def valid(self, p: Point) -> bool:
        return point_valid(p, self.boundary, self.obstacles)
