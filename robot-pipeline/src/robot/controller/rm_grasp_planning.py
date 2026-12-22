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

"""Search level, joint-limit-feasible RM grasp poses at a fixed TCP point."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from robot.kinematics.ik import solve_ik
from robot.kinematics.transforms import (
    pose7_to_pose6,
    quat_xyzw_multiply,
    quat_xyzw_to_matrix,
    rpy_to_quat_xyzw,
)

from .rm_tracking import roll_free_rpy

_MAX_CONE_RAD = 0.5
_MAX_PREGRASP_M = 0.25
_DEFAULT_CONE_RAD = 0.25
_DEFAULT_PREGRASP_M = 0.08
_LEVEL_TOL_RAD = 0.02


@dataclass(frozen=True)
class GraspCandidate:
    joint: np.ndarray
    pregrasp_joint: np.ndarray
    tcp_pose: np.ndarray
    pregrasp_pose: np.ndarray
    score: float
    joint_margin_rad: float
    approach_error_rad: float
    horizon_error_rad: float

    def as_dict(self) -> dict[str, Any]:
        return {
            "joint": self.joint.tolist(),
            "pregrasp_joint": self.pregrasp_joint.tolist(),
            "tcp_pose": self.tcp_pose.tolist(),
            "pregrasp_pose": self.pregrasp_pose.tolist(),
            "score": self.score,
            "joint_margin_rad": self.joint_margin_rad,
            "approach_error_rad": self.approach_error_rad,
            "horizon_error_rad": self.horizon_error_rad,
        }


def parse_grasp_target(target: Any) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Require an arm-base TCP point and a nominal tool +z approach direction."""
    if not isinstance(target, dict) or set(target) - {"point", "approach", "cone_angle_rad", "pregrasp_offset_m"}:
        raise ValueError("grasp target requires point, approach and optional cone_angle_rad/pregrasp_offset_m")
    if "point" not in target or "approach" not in target:
        raise ValueError("grasp target requires point and approach")
    try:
        point = np.asarray(target["point"], dtype=np.float64).reshape(-1)
        direction = np.asarray(target["approach"], dtype=np.float64).reshape(-1)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("grasp point and approach must be finite three-vectors") from exc
    if (
        point.shape != (3,)
        or direction.shape != (3,)
        or not np.all(np.isfinite(point))
        or not np.all(np.isfinite(direction))
    ):
        raise ValueError("grasp point and approach must be finite three-vectors")
    norm = float(np.linalg.norm(direction))
    if norm < 1e-9:
        raise ValueError("grasp approach must be nonzero")
    cone = target.get("cone_angle_rad", _DEFAULT_CONE_RAD)
    offset = target.get("pregrasp_offset_m", _DEFAULT_PREGRASP_M)
    if (
        type(cone) not in (int, float)
        or not math.isfinite(cone)
        or not 0 <= cone <= _MAX_CONE_RAD
        or type(offset) not in (int, float)
        or not math.isfinite(offset)
        or not 0 <= offset <= _MAX_PREGRASP_M
    ):
        raise ValueError("grasp cone_angle_rad must be within [0, 0.5] and pregrasp_offset_m within [0, 0.25]")
    return point, direction / norm, float(cone), float(offset)


def _approach_directions(nominal: np.ndarray, cone: float) -> list[tuple[np.ndarray, float]]:
    reference = np.eye(3)[int(np.argmin(np.abs(nominal)))]
    tangent = np.cross(nominal, reference)
    tangent /= np.linalg.norm(tangent)
    second = np.cross(nominal, tangent)
    directions = [(nominal, 0.0)]
    for angle in (cone / 2.0, cone):
        if angle == 0.0:
            continue
        for basis in (tangent, second):
            for sign in (-1.0, 1.0):
                directions.append((math.cos(angle) * nominal + sign * math.sin(angle) * basis, angle))
    return directions


def _level_orientations(
    direction: np.ndarray, flange_camera: np.ndarray, down: np.ndarray
) -> list[tuple[np.ndarray, float]]:
    base_quaternion = rpy_to_quat_xyzw(roll_free_rpy(direction)[0])
    base = quat_xyzw_to_matrix(base_quaternion)
    gx, gy, gz = base.T @ down
    cx = flange_camera[:3, 0]
    a = gx * cx[0] + gy * cx[1]
    b = gy * cx[0] - gx * cx[1]
    c = gz * cx[2]
    amplitude = math.hypot(a, b)
    if amplitude < 1e-8 or abs(c) > amplitude:
        return []
    phase = math.atan2(b, a)
    delta = math.acos(float(np.clip(-c / amplitude, -1.0, 1.0)))
    orientations = []
    for spin in (phase + delta, phase - delta):
        spin_quaternion = np.array([0.0, 0.0, math.sin(spin / 2.0), math.cos(spin / 2.0)])
        quaternion = quat_xyzw_multiply(base_quaternion, spin_quaternion)
        camera = quat_xyzw_to_matrix(quaternion) @ flange_camera[:3, :3]
        horizon = math.atan2(float(down @ camera[:, 0]), float(down @ camera[:, 1]))
        if abs(horizon) <= _LEVEL_TOL_RAD and float(down @ camera[:, 1]) > 0.0:
            orientations.append((quaternion, horizon))
    return orientations


def plan_rm_grasp(
    kinematics,
    target: Any,
    current_joint: np.ndarray,
    tcp_offset: np.ndarray,
    flange_camera: np.ndarray,
    gravity_down_arm: np.ndarray,
    *,
    ik_config: dict[str, Any] | None = None,
    initial_joint: np.ndarray | None = None,
) -> dict[str, Any]:
    """Return feasible grasp/pregrasp pairs without commanding hardware or claiming collision safety."""
    point, approach, cone, pregrasp_offset = parse_grasp_target(target)
    current = np.asarray(current_joint, dtype=np.float64)
    down = np.asarray(gravity_down_arm, dtype=np.float64).copy()
    down /= np.linalg.norm(down)
    limits = np.asarray(kinematics.joint_limits, dtype=np.float64)
    midpoint = limits.mean(axis=1)
    seeds = [current]
    if initial_joint is not None:
        configured = np.asarray(initial_joint, dtype=np.float64)
        if not np.allclose(configured, current, atol=1e-6):
            seeds.append(configured)
    if not any(np.allclose(midpoint, seed, atol=1e-6) for seed in seeds):
        seeds.append(midpoint)
    solutions: list[tuple[float, np.ndarray, np.ndarray, np.ndarray, float, float, float]] = []
    attempts = 0
    for direction, deviation in _approach_directions(approach, cone):
        for quaternion, horizon in _level_orientations(direction, flange_camera, down):
            rotation = quat_xyzw_to_matrix(quaternion)
            flange = np.concatenate((point - rotation @ tcp_offset, quaternion))
            for seed in seeds:
                attempts += 1
                result = solve_ik(kinematics, flange, seed, **(ik_config or {}))
                if not result.ok or result.q is None:
                    continue
                joint = result.q
                margin = float(np.min(np.minimum(joint - limits[:, 0], limits[:, 1] - joint)))
                joint_ranges = np.maximum(limits[:, 1] - limits[:, 0], 1e-6)
                travel = float(np.linalg.norm((joint - current) / joint_ranges))
                singular = float(np.linalg.svd(kinematics.jacobian(joint), compute_uv=False)[-1])
                score = travel + 0.12 / (margin + 0.05) + 0.02 / (singular + 0.02) + deviation
                solutions.append((score, joint, flange, direction, margin, deviation, horizon))
    solutions.sort(key=lambda item: item[0])
    candidates: list[GraspCandidate] = []
    for score, joint, flange, direction, margin, deviation, horizon in solutions:
        pregrasp_point = point - pregrasp_offset * direction
        pregrasp_flange = flange.copy()
        pregrasp_flange[:3] = pregrasp_point - quat_xyzw_to_matrix(flange[3:]) @ tcp_offset
        pregrasp = solve_ik(kinematics, pregrasp_flange, joint, **(ik_config or {}))
        if not pregrasp.ok or pregrasp.q is None:
            continue
        if any(np.linalg.norm(joint - candidate.joint) < 0.05 for candidate in candidates):
            continue
        joint_ranges = np.maximum(limits[:, 1] - limits[:, 0], 1e-6)
        pregrasp_margin = float(np.min(np.minimum(pregrasp.q - limits[:, 0], limits[:, 1] - pregrasp.q)))
        margin = min(margin, pregrasp_margin)
        score += (
            0.25 * float(np.linalg.norm((pregrasp.q - current) / joint_ranges))
            + 0.15 * float(np.linalg.norm((joint - pregrasp.q) / joint_ranges))
            + 0.12 / (pregrasp_margin + 0.05)
        )
        tcp_pose = np.concatenate((point, flange[3:]))
        pregrasp_pose = np.concatenate((pregrasp_point, flange[3:]))
        candidates.append(
            GraspCandidate(
                joint=joint,
                pregrasp_joint=pregrasp.q,
                tcp_pose=pose7_to_pose6(tcp_pose),
                pregrasp_pose=pose7_to_pose6(pregrasp_pose),
                score=score,
                joint_margin_rad=margin,
                approach_error_rad=deviation,
                horizon_error_rad=horizon,
            )
        )
    candidates.sort(key=lambda item: item.score)
    return {
        "state": "feasible" if candidates else "unreachable",
        "reason": None if candidates else "no_feasible_level_grasp",
        "frame": "arm_base",
        "point": point.tolist(),
        "approach": approach.tolist(),
        "attempted_ik": attempts,
        "collision_checked": False,
        "path_checked": False,
        "candidates": [candidate.as_dict() for candidate in candidates[:3]],
    }
