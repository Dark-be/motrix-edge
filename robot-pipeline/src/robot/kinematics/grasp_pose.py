# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Product and Trade Secret source code contains trade secrets of Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""Radial, downward tool orientations for position-only Piper moves."""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from motrix_edge.geometry.transforms import matrix_to_rpy

from .ik import IkResult
from .tcp import from_tcp_block

# The button-press pose construction uses a radial vertical plane and a tangential jaw axis.
# Search several tilts rather than applying its button-specific radius/height ceiling table.
GRASP_TILTS_DEG = (85.0, 75.0, 65.0, 55.0, 45.0, 35.0)


def radial_grasp_rpy(target_xy: np.ndarray, tilt_deg: float, jaw_sign: int = 1) -> np.ndarray:
    """Orient tool +Z down toward the target, with jaws tangent to the radial plane."""
    xy = np.asarray(target_xy, dtype=np.float64).reshape(-1)
    radius = float(np.linalg.norm(xy))
    if xy.shape != (2,) or not np.all(np.isfinite(xy)) or radius <= 1e-9:
        raise ValueError("grasp target must have a finite, nonzero radial position")
    if not math.isfinite(tilt_deg) or not 0.0 < tilt_deg < 90.0 or jaw_sign not in (-1, 1):
        raise ValueError("invalid grasp tilt or jaw direction")
    horizontal = xy / radius
    tilt = math.radians(tilt_deg)
    tool_z = np.array([horizontal[0] * math.cos(tilt), horizontal[1] * math.cos(tilt), -math.sin(tilt)])
    tool_y = jaw_sign * np.array([-horizontal[1], horizontal[0], 0.0])
    tool_x = np.cross(tool_y, tool_z)
    return matrix_to_rpy(np.column_stack((tool_x, tool_y, tool_z)))


def normalized_joint_margin(joints: np.ndarray, limits: np.ndarray) -> float:
    """Smallest distance to either soft limit as a fraction of joint range."""
    q = np.asarray(joints, dtype=np.float64)
    bounds = np.asarray(limits, dtype=np.float64)
    width = bounds[:, 1] - bounds[:, 0]
    if q.shape != (6,) or bounds.shape != (6, 2) or np.any(width <= 0):
        raise ValueError("expected six joints and nondegenerate joint limits")
    return float(np.min(np.minimum(q - bounds[:, 0], bounds[:, 1] - q) / width))


def select_grasp_pose(
    target: np.ndarray,
    seed: np.ndarray,
    home: np.ndarray,
    tcp_offset: np.ndarray | None,
    joint_limits: np.ndarray,
    solve: Callable[[np.ndarray, np.ndarray, np.ndarray], IkResult],
) -> dict | None:
    """Search valid TCP poses and rank by soft-limit headroom, then travel.

    ``None`` means that every candidate failed IK. The callback uses the robot's
    configured solver, so this read-only preview has the same acceptance test as
    the subsequent pose action.
    """
    point = np.asarray(target, dtype=np.float64).reshape(-1)
    start = np.asarray(seed, dtype=np.float64).reshape(-1)
    if point.shape != (3,) or start.shape != (6,) or not np.all(np.isfinite(point)):
        raise ValueError("expected a finite three-dimensional target and six-joint seed")
    best = None
    for tilt in GRASP_TILTS_DEG:
        for jaw_sign in (1, -1):
            pose = np.r_[point, radial_grasp_rpy(point[:2], tilt, jaw_sign)]
            flange = from_tcp_block(pose, tcp_offset)
            result = solve(flange, start, home)
            if not result.ok:
                continue
            margin = normalized_joint_margin(result.q, joint_limits)
            travel = float(np.linalg.norm(result.q - start))
            score = (margin, -travel)
            if best is None or score > best[0]:
                best = (score, pose.tolist(), tilt, jaw_sign)
    if best is None:
        return None
    score, pose, tilt, jaw_sign = best
    return {"pose": pose, "joint_margin": score[0], "tilt_deg": tilt, "jaw_sign": jaw_sign}
