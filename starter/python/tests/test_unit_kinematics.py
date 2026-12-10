"""Offline: the fast FK walker (planning/kinematic_tree.py) agrees with
Project 3's joint_transform composed with 4x4 matrices. No runtime needed."""

import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from fk.kinematics import joint_transform  # noqa: E402
from fk.transforms import mat4_from_translation_quat, mat4_multiply  # noqa: E402
from fk.urdf import parse_robot_description  # noqa: E402
from planning.kinematic_tree import KinematicTree  # noqa: E402
from planning.rigid import base_pose  # noqa: E402

ROBOT = """<robot name="k">
  <link name="l3"/><link name="base"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0.1 0.2 0.3" rpy="0.3 -0.2 0.9"/><axis xyz="1 1 0"/><limit lower="-3" upper="3"/></joint>
  <link name="l1"/>
  <joint name="j2" type="prismatic"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.5" rpy="1.2 0 0"/><axis xyz="2 0 0"/><limit lower="-1" upper="1"/></joint>
  <link name="l2"/>
  <joint name="f" type="fixed"><parent link="l2"/><child link="l3"/><origin xyz="0.2 0 0" rpy="0 1.5707963 0"/></joint>
  <joint name="j3" type="continuous"><parent link="l3"/><child link="l4"/><origin xyz="0 0.4 0"/><axis xyz="0 0 3"/></joint>
  <link name="l4"/>
</robot>"""


def test_fast_fk_matches_project3_fk():
    model = parse_robot_description(ROBOT)
    tree = KinematicTree(model)
    joint_by_child = {j.child: j for j in model.joints}
    rng = random.Random(7)
    for _ in range(20):
        q = {"j1": rng.uniform(-3, 3), "j2": rng.uniform(-1, 1), "j3": rng.uniform(-10, 10)}
        bx, by, byaw = rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-4, 4)
        fast = tree.link_poses(q, base_pose(bx, by, byaw))
        Rb, pb = base_pose(bx, by, byaw)
        T_base = [[Rb[0], Rb[1], Rb[2], pb[0]], [Rb[3], Rb[4], Rb[5], pb[1]],
                  [Rb[6], Rb[7], Rb[8], pb[2]], [0.0, 0.0, 0.0, 1.0]]
        for link in model.links:
            chain, cur = [], link
            while cur in joint_by_child:
                chain.append(joint_by_child[cur])
                cur = joint_by_child[cur].parent
            M = T_base
            for j in reversed(chain):
                t, r = joint_transform(j, q.get(j.name, 0.0))
                M = mat4_multiply(M, mat4_from_translation_quat(t, r))
            R, p = fast[link]
            want = [M[0][0], M[0][1], M[0][2], M[1][0], M[1][1], M[1][2], M[2][0], M[2][1], M[2][2]]
            assert all(abs(a - b) < 1e-9 for a, b in zip(R, want)), (link, R, want)
            assert all(abs(p[i] - M[i][3]) < 1e-9 for i in range(3)), (link, p, M)
