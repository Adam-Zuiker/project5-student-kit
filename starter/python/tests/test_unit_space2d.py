"""Offline: the exact 2-D segment test (planning/space2d.py). No runtime needed."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from planning.space2d import Boundary2D, Circle, segment_valid  # noqa: E402

BOX = Boundary2D(-1.0, -2.0, 5.0, 2.0)
DISC = [Circle(2.0, 0.0, 0.5)]


def test_segment_through_disc_is_invalid_even_with_valid_endpoints():
    # Both endpoints are far from the disc; a point-sampled check with big
    # gaps could miss it. The exact test must not.
    assert segment_valid((0.0, 0.0), (4.0, 0.0), BOX, DISC) is False
    assert segment_valid((1.9, -1.0), (2.1, 1.0), BOX, DISC) is False


def test_segment_clear_of_disc_and_touching_counts_as_hit():
    assert segment_valid((0.0, 1.0), (4.0, 1.0), BOX, DISC) is True
    # Passes at distance exactly 0.5 + 1e-3: valid. At 0.5 - 1e-3: invalid.
    assert segment_valid((0.0, 0.501), (4.0, 0.501), BOX, DISC) is True
    assert segment_valid((0.0, 0.499), (4.0, 0.499), BOX, DISC) is False
    # The closest point is an endpoint (t clamps to 1), not the infinite line.
    assert segment_valid((0.0, 0.0), (1.4, 0.0), BOX, DISC) is True
    # Diagonal: the disc at (4, 0), r=1 is 2.83 from segment (0,0)->(4,4): clearly clear.
    # (A separate t per axis finds the nearest point of the segment's bounding BOX, (4, 0),
    # instead of the segment, and wrongly reports a hit.)
    assert segment_valid((0.0, 0.0), (4.0, 4.0), Boundary2D(-5.0, -5.0, 5.0, 5.0),
                         [Circle(4.0, 0.0, 1.0)]) is True


def test_boundary_and_degenerate_segment():
    assert segment_valid((0.0, 0.0), (5.5, 0.0 + 1.0), BOX, []) is False   # leaves the box
    assert segment_valid((-1.0, -2.0), (5.0, 2.0), BOX, []) is True       # corners: closed box
    assert segment_valid((1.0, 1.0), (1.0, 1.0), BOX, DISC) is True       # a == b, no divide by 0
    assert segment_valid((2.0, 0.2), (2.0, 0.2), BOX, DISC) is False
