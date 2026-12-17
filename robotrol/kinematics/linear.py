"""Cartesian linear-move planning (MoveL) for joint-space controllers.

FluidNC/GRBL interpolate every G1 linearly in *joint* space, so a single G1
between two TCP poses produces a curved TCP path.  This module splits a TCP
move into short Cartesian segments (position: linear, orientation: slerp) and
computes per-segment joint feed rates so the TCP moves at constant speed.

Pure math, no GUI dependency.  IK is done by the caller.
"""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple

Mat3 = List[List[float]]
Vec3 = List[float]

DEFAULT_SEG_LEN_MM = 2.0
DEFAULT_SEG_ROT_DEG = 1.0
MAX_SEGMENTS = 2000


# ── small SO(3) helpers ─────────────────────────────────────────────────────

def _mat3_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> Mat3:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mat3_T(a: Sequence[Sequence[float]]) -> Mat3:
    return [[a[c][r] for c in range(3)] for r in range(3)]


def so3_log(R: Sequence[Sequence[float]]) -> Vec3:
    """Rotation matrix -> rotation vector (axis * angle, rad)."""
    tr = R[0][0] + R[1][1] + R[2][2]
    cos_t = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    theta = math.acos(cos_t)
    if theta < 1e-9:
        return [0.0, 0.0, 0.0]
    if abs(math.pi - theta) < 1e-4:
        x = math.sqrt(max(0.0, (R[0][0] + 1.0) * 0.5))
        y = math.sqrt(max(0.0, (R[1][1] + 1.0) * 0.5))
        z = math.sqrt(max(0.0, (R[2][2] + 1.0) * 0.5))
        # Fix relative signs from off-diagonal terms (largest component positive)
        if x >= y and x >= z:
            y = math.copysign(y, R[0][1] + R[1][0])
            z = math.copysign(z, R[0][2] + R[2][0])
        elif y >= z:
            x = math.copysign(x, R[0][1] + R[1][0])
            z = math.copysign(z, R[1][2] + R[2][1])
        else:
            x = math.copysign(x, R[0][2] + R[2][0])
            y = math.copysign(y, R[1][2] + R[2][1])
        n = math.sqrt(x * x + y * y + z * z) or 1.0
        return [theta * x / n, theta * y / n, theta * z / n]
    s = 2.0 * math.sin(theta)
    return [
        theta * (R[2][1] - R[1][2]) / s,
        theta * (R[0][2] - R[2][0]) / s,
        theta * (R[1][0] - R[0][1]) / s,
    ]


def so3_exp(w: Sequence[float]) -> Mat3:
    """Rotation vector (rad) -> rotation matrix (Rodrigues)."""
    theta = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    if theta < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    kx, ky, kz = w[0] / theta, w[1] / theta, w[2] / theta
    c, s = math.cos(theta), math.sin(theta)
    v = 1.0 - c
    return [
        [c + kx * kx * v, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, c + ky * ky * v, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, c + kz * kz * v],
    ]


def rot_angle_deg(R0: Sequence[Sequence[float]], R1: Sequence[Sequence[float]]) -> float:
    """Angle (deg) of the relative rotation R0 -> R1."""
    w = so3_log(_mat3_mul(_mat3_T(R0), R1))
    return math.degrees(math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]))


def slerp_R(R0: Sequence[Sequence[float]], R1: Sequence[Sequence[float]], t: float) -> Mat3:
    """Geodesic interpolation between two rotations, t in [0, 1]."""
    w = so3_log(_mat3_mul(_mat3_T(R0), R1))
    return _mat3_mul(R0, so3_exp([w[0] * t, w[1] * t, w[2] * t]))


# ── planning ────────────────────────────────────────────────────────────────

def segment_count(
    dist_mm: float,
    rot_deg: float,
    seg_len_mm: float = DEFAULT_SEG_LEN_MM,
    seg_rot_deg: float = DEFAULT_SEG_ROT_DEG,
) -> int:
    """Number of segments so no segment exceeds seg_len_mm / seg_rot_deg."""
    seg_len_mm = max(0.1, float(seg_len_mm))
    seg_rot_deg = max(0.1, float(seg_rot_deg))
    n = max(
        1,
        int(math.ceil(dist_mm / seg_len_mm - 1e-9)),
        int(math.ceil(rot_deg / seg_rot_deg - 1e-9)),
    )
    if n > MAX_SEGMENTS:
        raise ValueError(f"Linear move needs {n} segments (max {MAX_SEGMENTS})")
    return n


def plan_linear(
    p0: Sequence[float], R0: Sequence[Sequence[float]],
    p1: Sequence[float], R1: Sequence[Sequence[float]],
    seg_len_mm: float = DEFAULT_SEG_LEN_MM,
    seg_rot_deg: float = DEFAULT_SEG_ROT_DEG,
) -> List[Tuple[Vec3, Mat3]]:
    """Intermediate TCP poses from start (exclusive) to target (inclusive)."""
    dist = math.dist(p0, p1)
    rot = rot_angle_deg(R0, R1)
    n = segment_count(dist, rot, seg_len_mm, seg_rot_deg)
    out: List[Tuple[Vec3, Mat3]] = []
    for i in range(1, n + 1):
        t = i / n
        p = [p0[k] + (p1[k] - p0[k]) * t for k in range(3)]
        out.append((p, slerp_R(R0, R1, t)))
    return out


def joint_feed(
    dq_deg: Sequence[float],
    dp_mm: float,
    drot_deg: float,
    tcp_feed_mm_min: float,
    rot_feed_deg_min: float,
    f_min: float = 1.0,
    f_max: float = 20000.0,
) -> float:
    """G1 F value (joint-space, deg/min) giving the requested TCP speed.

    FluidNC applies F to the Euclidean length of the joint delta vector.
    Segment duration = max(position time, rotation time).
    """
    dq = math.sqrt(sum(v * v for v in dq_deg))
    t_pos = dp_mm / tcp_feed_mm_min if tcp_feed_mm_min > 1e-9 else 0.0
    t_rot = drot_deg / rot_feed_deg_min if rot_feed_deg_min > 1e-9 else 0.0
    t = max(t_pos, t_rot)
    if t <= 1e-12 or dq <= 1e-12:
        return float(f_max)
    return float(max(f_min, min(f_max, dq / t)))
