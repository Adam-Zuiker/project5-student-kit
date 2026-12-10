"""Offline: wrapped differences and subdividing (planning/cspace.py). No runtime needed."""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from planning.cspace import Coordinate, difference, subdivide  # noqa: E402

REV = Coordinate("shoulder", circular=False, lo=-3.0, hi=3.0, bounded=False)
CONT = Coordinate("wrist", circular=True, lo=-math.pi, hi=math.pi, bounded=False)
COORDS = [REV, CONT]


def _close(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_difference_wraps_only_circular_coordinates():
    d = difference(COORDS, (3.1, 3.1), (-3.1, -3.1))
    assert _close(d, (-6.2, 2 * math.pi - 6.2)), d          # revolute: long way; continuous: short way
    d = difference(COORDS, (0.0, 0.0), (1.0, 7.0))
    assert _close(d, (1.0, 7.0 - 2 * math.pi)), d           # 7 rad is 0.717 rad the short way
    for x in (-10.0, -3.5, 0.3, 3.5, 10.0):
        w = difference([CONT], (0.0,), (x,))[0]
        assert -math.pi - 1e-12 <= w <= math.pi + 1e-12, (x, w)


def test_subdivide_spacing_and_exact_endpoint():
    a, b = (0.0, 0.0), (1.0, -0.3)
    pts = subdivide(COORDS, a, b, 0.049)
    assert pts[-1] == b, "the last point must be b itself, exactly"
    prev = a
    for q in pts:
        assert max(abs(x) for x in difference(COORDS, prev, q)) <= 0.049 + 1e-12, (prev, q)
        prev = q
    assert len(pts) == math.ceil(1.0 / 0.049), len(pts)    # not needlessly fine
    assert subdivide(COORDS, a, a, 0.049) == [a]
    # Moving BACKWARDS: the largest change is negative, and must still set the spacing.
    back = (0.0, 0.0), (-0.6, 0.05)
    prev = back[0]
    for q in subdivide(COORDS, *back, 0.049):
        assert max(abs(x) for x in difference(COORDS, prev, q)) <= 0.049 + 1e-12, (prev, q)
        prev = q


def test_subdivide_goes_the_short_way_round():
    a, b = (0.0, 3.1), (0.0, -3.1)
    pts = subdivide(COORDS, a, b, 0.049)
    assert pts[-1] == b
    assert len(pts) <= 3, f"3.1 -> -3.1 is a 0.083 rad move, got {len(pts)} points"
    for q in pts:  # stays near ±π (values may drift past π: that's fine, unwrapped)
        assert abs(q[1]) > 3.0, q
