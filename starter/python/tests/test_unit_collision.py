"""Offline: link boxes and state validity (planning/collision.py). No runtime needed."""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from fk.urdf import Origin, Visual, parse_robot_description  # noqa: E402
from planning.collision import (COLLISION, JOINT_LIMIT, OUTSIDE_BOUNDARY, VALID,  # noqa: E402
                                RobotGeometry, Scene, Sphere, check_state, link_hits_sphere,
                                shape_box)
from planning.rigid import POSE_IDENTITY  # noqa: E402


def _box_close(got, want, tol=1e-9):
    assert got is not None, "expected a box, got None"
    flat_got = list(got[0]) + list(got[1])
    flat_want = list(want[0]) + list(want[1])
    assert all(abs(a - b) <= tol for a, b in zip(flat_got, flat_want)), (got, want)


def test_shape_box_for_each_shape_and_rotated_origin():
    _box_close(shape_box(Visual("box", {"size": (0.2, 0.4, 0.6)})),
               ((-0.1, -0.2, -0.3), (0.1, 0.2, 0.3)))
    _box_close(shape_box(Visual("sphere", {"radius": 0.3})),
               ((-0.3, -0.3, -0.3), (0.3, 0.3, 0.3)))
    # Cylinder axis is z; pitch by 90° lays it along x; then shift by 0.25 on x.
    cyl = shape_box(Visual("cylinder", {"radius": 0.05, "length": 0.5},
                           Origin(xyz=(0.25, 0.0, 0.0), rpy=(0.0, math.pi / 2, 0.0))))
    _box_close(cyl, ((0.0, -0.05, -0.05), (0.5, 0.05, 0.05)))
    # A unit cube yawed 45° re-axis-aligns to a LARGER box: half-width √2/2.
    h = math.sqrt(2) / 2
    _box_close(shape_box(Visual("box", {"size": (1.0, 1.0, 1.0)}, Origin(rpy=(0.0, 0.0, math.pi / 4)))),
               ((-h, -h, -0.5), (h, h, 0.5)))
    assert shape_box(Visual("mesh", {"filename": "x.stl", "scale": (1, 1, 1)})) is None


def test_link_hits_sphere_inflated_and_inverse_pose():
    box = ((-0.5, -0.5, -0.5), (0.5, 0.5, 0.5))
    # The verdict flips exactly at half-size + radius.
    assert link_hits_sphere(POSE_IDENTITY, box, (0.699, 0.0, 0.0), 0.2) is True
    assert link_hits_sphere(POSE_IDENTITY, box, (0.701, 0.0, 0.0), 0.2) is False
    # Conservative near a corner: the real sphere misses (0.212 > 0.2), the inflated box hits.
    assert link_hits_sphere(POSE_IDENTITY, box, (0.65, 0.65, 0.0), 0.2) is True
    # Link at (1, 0, 0) yawed +90°: its x axis points along world +y.
    Rz90 = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    T = (Rz90, (1.0, 0.0, 0.0))
    rod = ((0.0, -0.05, -0.05), (1.0, 0.05, 0.05))
    assert link_hits_sphere(T, rod, (1.0, 0.8, 0.0), 0.1) is True    # along the rod
    assert link_hits_sphere(T, rod, (1.8, 0.0, 0.0), 0.1) is False   # beside it
    assert link_hits_sphere(T, rod, (1.0, -0.8, 0.0), 0.1) is False  # behind it (R instead of Rᵀ hits here)


MOBILE = """<robot name="mobile">
  <link name="chassis"><collision><geometry><box size="0.4 0.2 0.1"/></geometry></collision></link>
  <joint name="mount" type="fixed"><parent link="chassis"/><child link="bumper"/><origin xyz="0.3 0 0"/></joint>
  <link name="bumper"><collision><geometry><box size="0.1 0.2 0.1"/></geometry></collision></link>
  <joint name="arm_yaw" type="revolute"><parent link="chassis"/><child link="arm"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
  <link name="arm"><collision><origin xyz="0.5 0 0"/><geometry><box size="1.0 0.05 0.05"/></geometry></collision></link>
  <joint name="spin" type="continuous"><parent link="arm"/><child link="tool"/><origin xyz="1 0 0"/></joint>
  <link name="tool"/>
</robot>"""


def test_check_state_limits_boundary_and_collisions():
    geom = RobotGeometry(parse_robot_description(MOBILE))
    assert geom.base_links == {"chassis", "bumper"}
    empty = Scene(-1.0, -1.0, 1.0, 1.0, ())
    assert check_state(geom, {}, (0.0, 0.0, 0.0), empty) == (True, VALID)
    assert check_state(geom, {"arm_yaw": 1.2}, (0.0, 0.0, 0.0), empty) == (False, JOINT_LIMIT)
    assert check_state(geom, {"spin": 100.0}, (0.0, 0.0, 0.0), empty) == (True, VALID)
    # The arm may reach over the boundary; only base links are tested.
    assert check_state(geom, {}, (0.5, 0.0, 0.0), empty) == (True, VALID)
    # The fixed-mounted bumper is a base link: at x=0.7 it pokes out (0.7 + 0.35 > 1).
    assert check_state(geom, {}, (0.7, 0.0, 0.0), empty) == (False, OUTSIDE_BOUNDARY)
    # ...but yawed 90° the bumper swings to +y and fits.
    assert check_state(geom, {}, (0.7, 0.0, math.pi / 2), empty) == (True, VALID)


def test_check_state_spheres_follow_joints_and_base():
    geom = RobotGeometry(parse_robot_description(MOBILE))
    on_x = Scene(-2.0, -2.0, 2.0, 2.0, (Sphere((0.5, 0.0, 0.1), 0.05),))
    assert check_state(geom, {}, (0.0, 0.0, 0.0), on_x) == (False, COLLISION)
    assert check_state(geom, {"arm_yaw": 0.5}, (0.0, 0.0, 0.0), on_x) == (True, VALID)
    assert check_state(geom, {}, (0.0, 0.0, math.pi / 2), on_x) == (True, VALID)
    on_y = Scene(-2.0, -2.0, 2.0, 2.0, (Sphere((0.0, 0.5, 0.1), 0.05),))
    assert check_state(geom, {}, (0.0, 0.0, math.pi / 2), on_y) == (False, COLLISION)
