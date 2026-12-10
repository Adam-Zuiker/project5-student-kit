"""planning/kinematic_tree.py — Forward kinematics for a whole configuration.

The same semantics as Project 3's `fk/kinematics.joint_transform`
(`T_joint(q) = T_origin · T_motion(q)`), but with everything that does not
depend on `q` computed once per description:

  - each joint's `T_origin` as an `(R, p)` pair,
  - each revolute/continuous axis normalized,
  - the joints in breadth-first order from the root, so one pass over a
    flat list gives every link's pose (a parent is always posed first).

`link_poses(joint_values, T_base)` is then one Rodrigues rotation and one
compose per movable joint. tests/test_unit_kinematics.py checks it against
Project 3's `joint_transform`.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Mapping

from fk.urdf import RobotModel
from planning.rigid import (POSE_IDENTITY, ROT_IDENTITY, VEC_ZERO, Pose, Vec, pose_compose,
                            rot_axis_angle, rot_from_rpy)


@dataclass(frozen=True)
class _Step:
    joint: str
    type: str
    parent: str
    child: str
    origin: Pose
    axis_unit: Vec   # revolute / continuous rotate about this
    axis_raw: Vec    # prismatic translates by q · this (NOT normalized)


class KinematicTree:
    def __init__(self, model: RobotModel) -> None:
        self.root = model.root
        self._steps: List[_Step] = []
        seen = {model.root}
        queue = deque([model.root])
        while queue:
            link = queue.popleft()
            for joint in model.children.get(link, []):
                if joint.child in seen:  # cycles are UNSPECIFIED: never loop on one
                    continue
                seen.add(joint.child)
                queue.append(joint.child)
                ax = joint.axis
                n = math.sqrt(ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2)
                unit = (ax[0] / n, ax[1] / n, ax[2] / n) if n > 0 else (1.0, 0.0, 0.0)
                self._steps.append(_Step(
                    joint=joint.name,
                    type=joint.type,
                    parent=joint.parent,
                    child=joint.child,
                    origin=(rot_from_rpy(*joint.origin.rpy), tuple(joint.origin.xyz)),
                    axis_unit=unit,
                    axis_raw=tuple(ax),
                ))

    def link_poses(self, joint_values: Mapping[str, float], T_base: Pose = POSE_IDENTITY) -> Dict[str, Pose]:
        """Every reachable link's world pose `T_base · T_root→link(q)`.
        A movable joint missing from `joint_values` is at 0."""
        poses: Dict[str, Pose] = {self.root: T_base}
        for s in self._steps:
            T = pose_compose(poses[s.parent], s.origin)
            if s.type == "revolute" or s.type == "continuous":
                q = joint_values.get(s.joint, 0.0)
                if q:
                    T = pose_compose(T, (rot_axis_angle(s.axis_unit, q), VEC_ZERO))
            elif s.type == "prismatic":
                q = joint_values.get(s.joint, 0.0)
                if q:
                    a = s.axis_raw
                    T = pose_compose(T, (ROT_IDENTITY, (q * a[0], q * a[1], q * a[2])))
            poses[s.child] = T
        return poses
