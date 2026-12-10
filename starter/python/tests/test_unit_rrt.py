"""Offline: RRT-Connect (planning/rrt_connect.py) on a 2-D world and a toy
circular C-space. Needs your segment_valid / difference / subdivide too.
No runtime needed."""

import math
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from planning.cspace import Coordinate, CSpace, difference  # noqa: E402
from planning.rrt_connect import rrt_connect  # noqa: E402
from planning.space2d import Boundary2D, Circle, Space2D  # noqa: E402


def _seg_dist(c, a, b):
    """Independent of your code: distance from c to segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((c[0] - a[0]) * dx + (c[1] - a[1]) * dy) / L2))
    return math.hypot(c[0] - (a[0] + t * dx), c[1] - (a[1] + t * dy))


def test_2d_path_around_an_obstacle():
    # A wall at x=2 with two 0.6-wide gaps (the spec promises passages >= 2 x step).
    obstacles = [Circle(2.0, 0.0, 0.4), Circle(2.0, 1.4, 0.4), Circle(2.0, -1.4, 0.4)]
    space = Space2D(Boundary2D(-1.0, -2.0, 5.0, 2.0), obstacles)
    start, goal = (0.0, 0.0), (4.0, 0.0)
    res = rrt_connect(space, start, goal, 0.25, 5000, random.Random(1), deadline=time.monotonic() + 10)
    assert res.path is not None, res
    assert res.path[0] == start and res.path[-1] == goal, (res.path[0], res.path[-1])
    for a, b in zip(res.path, res.path[1:]):
        for o in obstacles:
            assert _seg_dist((o.cx, o.cy), a, b) > o.radius, (a, b, o)


def test_2d_unreachable_goal_gives_up_in_time():
    ring = [Circle(4.0 + 0.8 * math.cos(k * math.pi / 6), 0.8 * math.sin(k * math.pi / 6), 0.35)
            for k in range(12)]
    space = Space2D(Boundary2D(-1.0, -2.0, 6.0, 2.0), ring)
    t0 = time.monotonic()
    res = rrt_connect(space, (0.0, 0.0), (4.0, 0.0), 0.25, 5000, random.Random(2), deadline=t0 + 5)
    assert res.path is None, "the goal is sealed inside a ring: there is no path"
    assert time.monotonic() - t0 < 6.0
    assert res.reason in ("budget", "deadline"), res.reason


def test_cspace_plan_goes_the_short_way_round():
    # One continuous joint; everything with |q| < 1 is "in collision", so the
    # only way from 2.0 to -2.0 is through ±π.
    coords = [Coordinate("spin", circular=True, lo=-math.pi, hi=math.pi, bounded=False)]

    def is_valid(named):
        q = math.remainder(named["spin"], 2 * math.pi)
        return (abs(q) >= 1.0, "valid" if abs(q) >= 1.0 else "collision")

    space = CSpace(coords, is_valid)
    start, goal = (2.0,), (-2.0,)
    res = rrt_connect(space, start, goal, 0.2, 2000, random.Random(3), deadline=time.monotonic() + 10)
    assert res.path is not None, res
    dense = space.densify(res.path)
    assert dense[0] == start and dense[-1] == goal, (dense[0], dense[-1])
    for a, b in zip(dense, dense[1:]):
        assert abs(difference(coords, a, b)[0]) <= 0.05, (a, b)
        assert space.valid(b), b
