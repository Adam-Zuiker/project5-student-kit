"""planning/collision.py — State validity (spec/MOTION_API.md, "State validity").

A configuration is valid when all three hold:
  1. Joint limits: every revolute/prismatic joint within [lower, upper].
  2. Boundary: all 8 world-frame corners of every BASE link's box inside the
     scene boundary, on x and y only.
  3. Obstacles: no link's box, inflated by r, contains any sphere's centre
     carried into that link's frame.
Every comparison is inclusive.

`RobotGeometry` is built once per robot_description version: it caches the
FK walker, each link's box, the base links and the joint limits, so the
per-check work is just FK + a few comparisons.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Sequence, Set, Tuple

from fk.urdf import RobotModel, Visual
from planning.kinematic_tree import KinematicTree
from planning.rigid import Pose, Vec, base_pose, pose_apply, rot_from_rpy

Box = Tuple[Vec, Vec]   # (mins, maxs) in the link's own frame

VALID = "valid"
JOINT_LIMIT = "joint_limit"
OUTSIDE_BOUNDARY = "outside_boundary"
COLLISION = "collision"


@dataclass(frozen=True)
class Sphere:
    center: Vec
    radius: float


@dataclass(frozen=True)
class Scene:
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    spheres: Tuple[Sphere, ...]


def box_corners(box: Box) -> List[Vec]:
    """The 8 corners of an axis-aligned box."""
    (x0, y0, z0), (x1, y1, z1) = box
    return [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]


# ---------------------------------------------------------------------------
# Your collision checker. tests/test_unit_collision.py exercises these.
# ---------------------------------------------------------------------------


def shape_box(geometry: Visual) -> Optional[Box]:
    """A link's box, in the link's own frame, from its collision shape.

    1. The shape's own box, centred on the geometry frame's origin:
         box      size="a b c"        [−a/2, a/2] × [−b/2, b/2] × [−c/2, c/2]
         cylinder radius=r length=l   [−r, r] × [−r, r] × [−l/2, l/2]   (axis along z)
         sphere   radius=r            [−r, r]³
         mesh                         None (never sent; treat as no box)
    2. Transform its 8 corners by the geometry origin `Trans(xyz)·Rot(rpy)`
       and return the smallest axis-aligned box containing them.

    `geometry.shape` is "box" | "cylinder" | "sphere" | "mesh";
    `geometry.params` holds "size" (a 3-tuple) or "radius"/"length";
    `geometry.origin.xyz` / `.rpy` are 3-tuples.
    Helpers: `box_corners`, `rot_from_rpy`, `pose_apply` (planning/rigid.py).
    """
    # 1. Half-extents of the shape's own box, centred on the geometry frame.
    if geometry.shape == "box":
        a, b, c = geometry.params["size"]
        half = (a / 2, b / 2, c / 2)
    elif geometry.shape == "cylinder":
        r, length = geometry.params["radius"], geometry.params["length"]
        half = (r, r, length / 2)
    elif geometry.shape == "sphere":
        r = geometry.params["radius"]
        half = (r, r, r)
    else:
        return None  # mesh: never sent, never collides

    # 2. Carry its 8 corners into the link frame, then re-axis-align.
    T_link_geom = (rot_from_rpy(*geometry.origin.rpy), tuple(geometry.origin.xyz))
    corners = [pose_apply(T_link_geom, c) for c in box_corners(((-half[0], -half[1], -half[2]), half))]
    mins = (min(p[0] for p in corners), min(p[1] for p in corners), min(p[2] for p in corners))
    maxs = (max(p[0] for p in corners), max(p[1] for p in corners), max(p[2] for p in corners))
    return mins, maxs


def link_hits_sphere(T_world_link: Pose, box: Box, center: Vec, radius: float) -> bool:
    """True when the sphere's centre, carried into the link's frame, lies
    inside `box` inflated by `radius` on every axis:
        min_i − r ≤ c_i ≤ max_i + r   for i = x, y, z

    `T_world_link = (R, p)` maps link-frame points to the world. Carrying a
    world point INTO the link frame needs its inverse, and a rigid inverse
    needs no matrix inverse: `(R, p)⁻¹ = (Rᵀ, −Rᵀ·p)`, i.e. `c_link = Rᵀ·(c − p)`.
    `R` is a flat row-major 9-tuple (planning/rigid.py): row i is R[3i:3i+3].
    """
    R, p = T_world_link
    dx, dy, dz = center[0] - p[0], center[1] - p[1], center[2] - p[2]
    # c_link = Rᵀ · (c − p): row i of Rᵀ is COLUMN i of R, i.e. R[i], R[3+i], R[6+i].
    cx = R[0] * dx + R[3] * dy + R[6] * dz
    cy = R[1] * dx + R[4] * dy + R[7] * dz
    cz = R[2] * dx + R[5] * dy + R[8] * dz
    (x0, y0, z0), (x1, y1, z1) = box
    return (x0 - radius <= cx <= x1 + radius
            and y0 - radius <= cy <= y1 + radius
            and z0 - radius <= cz <= z1 + radius)


def check_state(geom: "RobotGeometry", joints: Mapping[str, float],
                base: Tuple[float, float, float], scene: Scene) -> Tuple[bool, str]:
    """Is the configuration valid? Returns `(True, VALID)` or `(False, reason)`
    with reason one of JOINT_LIMIT, OUTSIDE_BOUNDARY, COLLISION.

    - `joints`: {joint name: position}; a joint not named is at 0.
    - `base`:   (x, y, yaw) of the root link in the world.
    Cheapest test first is a good habit: limits need no FK at all.

    What `geom` gives you:
      geom.limits      [(joint name, lower, upper)] for revolute & prismatic joints
      geom.link_poses(joints, base) -> {link: world Pose}
      geom.boxes       {link: Box}, only links that have a box
      geom.base_links  set of base link names (test them, and only them, on the boundary)
    """
    # 1. Joint limits: no FK needed, so test first.
    for name, lower, upper in geom.limits:
        if not lower <= joints.get(name, 0.0) <= upper:
            return False, JOINT_LIMIT

    poses = geom.link_poses(joints, base)

    # 2. Boundary: every world-frame corner of every BASE link's box, x and y only.
    for link in geom.base_links:
        box = geom.boxes.get(link)
        if box is None or link not in poses:
            continue
        T = poses[link]
        for corner in box_corners(box):
            x, y, _ = pose_apply(T, corner)
            if not (scene.x_min <= x <= scene.x_max and scene.y_min <= y <= scene.y_max):
                return False, OUTSIDE_BOUNDARY

    # 3. Obstacles: every link with a box against every sphere.
    for link, box in geom.boxes.items():
        T = poses.get(link)
        if T is None:  # unreachable from the root (only in UNSPECIFIED robots)
            continue
        for s in scene.spheres:
            if link_hits_sphere(T, box, s.center, s.radius):
                return False, COLLISION

    return True, VALID


# ---------------------------------------------------------------------------
# Per-description cache
# ---------------------------------------------------------------------------


def find_base_links(model: RobotModel) -> Set[str]:
    """The root link plus every link reached from it through fixed joints only."""
    base = {model.root}
    stack = [model.root]
    while stack:
        link = stack.pop()
        for joint in model.children.get(link, []):
            if joint.type == "fixed" and joint.child not in base:
                base.add(joint.child)
                stack.append(joint.child)
    return base


class RobotGeometry:
    def __init__(self, model: RobotModel) -> None:
        self.model = model
        self.tree = KinematicTree(model)
        self.movable: List[Tuple[str, str]] = [(j.name, j.type) for j in model.joints if j.movable]
        self.limits: List[Tuple[str, float, float]] = [
            (j.name, j.lower, j.upper) for j in model.joints if j.type in ("revolute", "prismatic")
        ]
        self.base_links: Set[str] = find_base_links(model)
        self.boxes: Dict[str, Box] = {}
        for name, link in model.links.items():
            shape = link.collision_shape
            if shape is None:
                continue
            box = shape_box(shape)
            if box is not None:
                self.boxes[name] = box

    def link_poses(self, joints: Mapping[str, float], base: Tuple[float, float, float]) -> Dict[str, Pose]:
        return self.tree.link_poses(joints, base_pose(*base))

    def check(self, named: Mapping[str, float], scene: Scene) -> Tuple[bool, str]:
        """`named` may mix joints and base/x, base/y, base/yaw (missing = 0)."""
        base = (named.get("base/x", 0.0), named.get("base/y", 0.0), named.get("base/yaw", 0.0))
        return check_state(self, named, base, scene)
