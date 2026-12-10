"""planning/rigid.py — Rigid transforms as `(R, p)` pairs of flat tuples.

Project 3's `fk/transforms.py` works in quaternions and 4x4 nested lists,
which is clear but slow for a collision checker that runs FK thousands of
times per plan. Here:

  - `Rot`  is a 3x3 rotation, row-major, flattened to 9 floats:
           (r00, r01, r02, r10, r11, r12, r20, r21, r22)
  - `Vec`  is (x, y, z)
  - `Pose` is (R, p): the transform `x ↦ R·x + p`

There is deliberately no `invert` here: carrying a sphere centre into a
link's frame is part of the collision test you write (planning/collision.py).
"""

from __future__ import annotations

import math
from typing import Tuple

from fk.transforms import quat_from_rpy, quat_to_rotation_matrix

Vec = Tuple[float, float, float]
Rot = Tuple[float, float, float, float, float, float, float, float, float]
Pose = Tuple[Rot, Vec]

ROT_IDENTITY: Rot = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
VEC_ZERO: Vec = (0.0, 0.0, 0.0)
POSE_IDENTITY: Pose = (ROT_IDENTITY, VEC_ZERO)


def rot_from_rpy(roll: float, pitch: float, yaw: float) -> Rot:
    """URDF fixed-axis rpy, `Rz(yaw)·Ry(pitch)·Rx(roll)`, reusing Project 3's
    quaternion code (only ever called once per description, so speed is moot)."""
    M = quat_to_rotation_matrix(quat_from_rpy(roll, pitch, yaw))
    return (M[0][0], M[0][1], M[0][2], M[1][0], M[1][1], M[1][2], M[2][0], M[2][1], M[2][2])


def rot_z(yaw: float) -> Rot:
    c, s = math.cos(yaw), math.sin(yaw)
    return (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)


def rot_axis_angle(k: Vec, angle: float) -> Rot:
    """Rodrigues: `R = cosθ·I + sinθ·[k]× + (1 − cosθ)·k·kᵀ` for a UNIT axis k."""
    kx, ky, kz = k
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return (
        c + kx * kx * v,      kx * ky * v - kz * s, kx * kz * v + ky * s,
        ky * kx * v + kz * s, c + ky * ky * v,      ky * kz * v - kx * s,
        kz * kx * v - ky * s, kz * ky * v + kx * s, c + kz * kz * v,
    )


def rot_mul(A: Rot, B: Rot) -> Rot:
    a0, a1, a2, a3, a4, a5, a6, a7, a8 = A
    b0, b1, b2, b3, b4, b5, b6, b7, b8 = B
    return (
        a0 * b0 + a1 * b3 + a2 * b6, a0 * b1 + a1 * b4 + a2 * b7, a0 * b2 + a1 * b5 + a2 * b8,
        a3 * b0 + a4 * b3 + a5 * b6, a3 * b1 + a4 * b4 + a5 * b7, a3 * b2 + a4 * b5 + a5 * b8,
        a6 * b0 + a7 * b3 + a8 * b6, a6 * b1 + a7 * b4 + a8 * b7, a6 * b2 + a7 * b5 + a8 * b8,
    )


def rot_apply(R: Rot, v: Vec) -> Vec:
    """`R · v`."""
    x, y, z = v
    return (
        R[0] * x + R[1] * y + R[2] * z,
        R[3] * x + R[4] * y + R[5] * z,
        R[6] * x + R[7] * y + R[8] * z,
    )


def pose_apply(T: Pose, v: Vec) -> Vec:
    """`R · v + p`: a point in T's child frame, expressed in its parent frame."""
    R, p = T
    x, y, z = rot_apply(R, v)
    return (x + p[0], y + p[1], z + p[2])


def pose_compose(A: Pose, B: Pose) -> Pose:
    """`A · B` = `(R_A·R_B, R_A·p_B + p_A)`."""
    RA, pA = A
    RB, pB = B
    x, y, z = rot_apply(RA, pB)
    return rot_mul(RA, RB), (x + pA[0], y + pA[1], z + pA[2])


def base_pose(x: float, y: float, yaw: float) -> Pose:
    """`T_base = Trans(x, y, 0) · Rz(yaw)` (spec/MOTION_API.md, "Frames")."""
    return rot_z(yaw), (x, y, 0.0)
