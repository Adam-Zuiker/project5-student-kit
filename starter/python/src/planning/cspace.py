"""planning/cspace.py — `/plan_motion`'s configuration space.

A configuration is a tuple with one entry per planned `Coordinate`, in
`CSpace.coords` order: every movable joint, plus `base/x`, `base/y`,
`base/yaw` when `base_dofs` is true.

Two kinds of coordinate (handout, "Wrapped coordinates"):
  - LINEAR   (revolute, prismatic, base/x, base/y): ordinary numbers.
  - CIRCULAR (continuous, base/yaw): angles on a circle. Differences are
    taken the short way round, wrapped into [−π, π]. Values themselves are
    never wrapped: a path may drift to 3.2 or 7.0, that's fine, and its last
    point must be the goal's own value.

Revolute joints are NOT circular: their limits forbid going round.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Callable, Dict, List, Sequence, Tuple

Config = Tuple[float, ...]

BASE_X, BASE_Y, BASE_YAW = "base/x", "base/y", "base/yaw"
BASE_NAMES = (BASE_X, BASE_Y, BASE_YAW)

# The returned path must move ≤ 0.05 per coordinate per point. Edges are
# checked, and paths densified, a little finer so float rounding can never
# push a step over the bound.
MAX_PATH_STEP = 0.05
EDGE_RESOLUTION = 0.049


@dataclass(frozen=True)
class Coordinate:
    name: str
    circular: bool
    lo: float          # sampling range (for circular: −π)
    hi: float          # sampling range (for circular: π)
    bounded: bool      # True for base/x, base/y: every path point must lie in [lo, hi]
                       # (joint limits are checked by the collision checker instead)


# ---------------------------------------------------------------------------
# Your wrapped-coordinate math. tests/test_unit_cspace.py exercises these.
# ---------------------------------------------------------------------------


def difference(coords: Sequence[Coordinate], a: Config, b: Config) -> Config:
    """Per-coordinate `b − a`; for circular coordinates, wrapped into [−π, π]
    (3.1 → −3.1 is +0.083, not −6.2). Linear coordinates are NOT wrapped."""
    diff = []
    for i in range(len(a)):
        elem_diff = b[i] - a[i]
        if coords[i].circular == True:
            while elem_diff < -math.pi:
                elem_diff += 2 * math.pi
            while elem_diff > math.pi:
                elem_diff -= 2 * math.pi
        diff.append(elem_diff)
    return tuple(diff)

def subdivide(coords: Sequence[Coordinate], a: Config, b: Config, max_step: float) -> List[Config]:
    """The configurations from `a` (exclusive) to `b` (inclusive) along the
    short way, spaced so consecutive ones (and a → first) differ by at most
    `max_step` in every coordinate. The last element MUST be `b` itself,
    exactly (so the path ends on the goal's own value). If a == b, return [b].

    Used for BOTH checking an edge and densifying the returned path, so
    every point you return has already been checked.
    """
    divisions = []
    if a == b:
        return [b]
    d = difference(coords, a, b)
    n = math.ceil(max(abs(x) for x in d) / max_step)
    for k in range(1, n):
        divisions.append(tuple(x + (k/n) * y for x, y in zip(a,d, strict=True)))
    divisions.append(b)
    return divisions

# ---------------------------------------------------------------------------
# The space (glue around the functions above)
# ---------------------------------------------------------------------------


class CSpace:
    """`PlanningSpace` for a robot (see planning/rrt_connect.py).

    `is_valid(named)` is the collision checker: it takes `{name: value}` for
    every planned coordinate and returns `(valid, reason)`.
    """

    def __init__(self, coords: List[Coordinate],
                 is_valid: Callable[[Dict[str, float]], Tuple[bool, str]]) -> None:
        self.coords = coords
        self.names = [c.name for c in coords]
        self._is_valid = is_valid
        self._bounded = [(i, c.lo, c.hi) for i, c in enumerate(coords) if c.bounded]
        self.checks = 0  # validity checks run, for logging

    # -- conversions -------------------------------------------------------

    def to_named(self, q: Config) -> Dict[str, float]:
        return dict(zip(self.names, q))

    def from_named(self, named: Dict[str, float]) -> Config:
        """A coordinate `named` does not mention is 0 (spec, "Configuration")."""
        return tuple(float(named.get(n, 0.0)) for n in self.names)

    # -- validity ----------------------------------------------------------

    def check(self, q: Config) -> Tuple[bool, str]:
        self.checks += 1
        for i, lo, hi in self._bounded:
            if not lo <= q[i] <= hi:
                return False, "outside_boundary"
        return self._is_valid(self.to_named(q))

    def valid(self, q: Config) -> bool:
        return self.check(q)[0]

    # -- PlanningSpace -----------------------------------------------------

    def sample(self, rng: random.Random) -> Config:
        return tuple(rng.uniform(c.lo, c.hi) for c in self.coords)

    def distance(self, a: Config, b: Config) -> float:
        return math.sqrt(sum(d * d for d in difference(self.coords, a, b)))

    def steer(self, a: Config, b: Config, step: float) -> Config:
        """One step of size `step` in the LARGEST-changing coordinate (the
        spec's step, "the largest change of any one coordinate")."""
        d = difference(self.coords, a, b)
        m = max((abs(x) for x in d), default=0.0)
        if m <= step:
            return b
        f = step / m
        return tuple(ai + f * di for ai, di in zip(a, d))

    def motion_valid(self, a: Config, b: Config) -> bool:
        return all(self.valid(q) for q in subdivide(self.coords, a, b, EDGE_RESOLUTION))

    # -- the returned path -------------------------------------------------

    def densify(self, path: List[Config]) -> List[Config]:
        """Every vertex of `path`, with `subdivide` points between them."""
        if not path:
            return []
        out = [path[0]]
        for a, b in zip(path, path[1:]):
            out.extend(subdivide(self.coords, a, b, EDGE_RESOLUTION))
        return out

    def max_step(self, a: Config, b: Config) -> float:
        return max((abs(x) for x in difference(self.coords, a, b)), default=0.0)
