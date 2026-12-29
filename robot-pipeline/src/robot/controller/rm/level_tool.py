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

"""Prepare a level tool at target height while leaving planar reach to the base."""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np

from robot.kinematics.transforms import quat_xyzw_multiply, quat_xyzw_to_matrix


class LevelToolUnreachable(ValueError):
    """No bounded wrist-height motion exists at the current posture."""


_MAX_JOINT_CHANGE_RAD = 1.2
_MAX_RETRACTION_M = 0.4
_MAX_EXTENSION_M = 0.2
_HEIGHT_TOL_M = 0.005
_LEVEL_TOL_RAD = math.radians(15)


def plan_level_tool(
    kinematics,
    target: np.ndarray,
    joint: np.ndarray,
    tcp: np.ndarray,
    tcp_offset: np.ndarray,
    down: np.ndarray,
    grip_center: Callable,
    solve_flange: Callable,
) -> dict[str, Any]:
    """Search bounded planar reach at target height, preferring a horizontal tool.

    Target planar distance is reported for base approach, not used as an IK
    endpoint. The caller owns stationary-base checks and motion submission.
    """
    center, _, _ = grip_center(joint)
    axis = quat_xyzw_to_matrix(tcp[3:])[:, 2]
    horizontal = axis - np.dot(axis, down) * down
    length = np.linalg.norm(horizontal)
    if length < 1e-6:
        raise ValueError("level tool posture requires a defined horizontal tool heading")
    horizontal /= length
    turn_axis = np.cross(axis, horizontal)
    angle = float(np.arccos(np.clip(np.dot(axis, horizontal), -1.0, 1.0)))
    if angle > 1e-6:
        turn_axis /= np.linalg.norm(turn_axis)
    height_m = float(np.dot(target - center, -down))
    desired = tcp.copy()
    desired[:3] -= down * height_m
    # Prefer level orientation; use the existing near-level allowance only
    # if no level candidate can satisfy the joint and height constraints.
    for adjustment in dict.fromkeys((angle, max(0.0, angle - math.radians(12)))):
        orientation = tcp[3:]
        if adjustment > 1e-6:
            rotation = np.r_[turn_axis * np.sin(adjustment / 2), np.cos(adjustment / 2)]
            orientation = quat_xyzw_multiply(rotation, orientation)
        best = None
        for retreat in np.linspace(-_MAX_EXTENSION_M, _MAX_RETRACTION_M, 25):
            pose = desired.copy()
            pose[:3] -= horizontal * retreat
            pose[3:] = orientation
            flange = pose.copy()
            flange[:3] -= quat_xyzw_to_matrix(pose[3:]) @ tcp_offset
            try:
                candidate = solve_flange(flange, joint, tolerance={"pos_tol": 0.005, "rot_tol": 0.01})
            except ValueError:
                continue
            planned_center, _, _ = grip_center(candidate)
            actual_axis = quat_xyzw_to_matrix(kinematics.pose(candidate)[3:])[:, 2]
            joint_change = float(np.max(np.abs(candidate - joint)))
            forward = float(np.dot(target - planned_center, horizontal))
            if (
                abs(np.dot(target - planned_center, down)) > _HEIGHT_TOL_M
                or abs(np.dot(actual_axis, down)) > math.sin(_LEVEL_TOL_RAD)
                or joint_change > _MAX_JOINT_CHANGE_RAD
                or forward < -0.01
                or (retreat < -1e-6 and forward < 0.05)
            ):
                continue
            score = (joint_change, abs(retreat))
            if best is None or score < best[0]:
                best = (score, candidate, planned_center, forward, retreat)
        if best is not None:
            _, candidate, planned_center, forward, retreat = best
            return {
                "joint": candidate.tolist(),
                "height_adjustment_m": height_m,
                "tool_level_adjustment_rad": adjustment,
                "planned_grip_center": planned_center.tolist(),
                "planar_retraction_m": max(0.0, float(retreat)),
                "planar_extension_m": max(0.0, -float(retreat)),
                "estimated_base_forward_m": forward,
            }
    try:
        candidate, _, _, wrist_delta = wrist_height_target(kinematics, joint, tcp, tcp_offset, down, height_m)
    except LevelToolUnreachable:
        pass
    else:
        planned_center, _, _ = grip_center(candidate)
        forward = float(np.dot(target - planned_center, horizontal))
        if abs(np.dot(target - planned_center, down)) <= _HEIGHT_TOL_M and forward >= -0.01:
            return {
                "joint": candidate.tolist(),
                "height_adjustment_m": height_m,
                "tool_level_adjustment_rad": 0.0,
                "wrist_height_adjustment_rad": wrist_delta,
                "planned_grip_center": planned_center.tolist(),
                "planar_retraction_m": max(0.0, float(np.dot(center - planned_center, horizontal))),
                "estimated_base_forward_m": forward,
            }
    raise ValueError(
        "no reachable level tool posture at the measured height within preparation limits; "
        "target planar position is not an arm IK endpoint. Remeasure target height or adjust the lift; "
        "do not drive closer solely to retry this height"
    )


def wrist_height_target(kinematics, current, tcp_pose7, tcp_offset, gravity_down, height_m):
    """Find a small joint-5 motion that changes the TCP height by ``height_m``."""
    down = np.asarray(gravity_down, dtype=float)
    down /= np.linalg.norm(down)
    start = np.asarray(tcp_pose7, dtype=float)
    joint = np.asarray(current, dtype=float)
    best = None
    for delta in np.linspace(-0.2, 0.2, 81):
        candidate = joint.copy()
        candidate[4] += delta
        if not kinematics.within_limits(candidate):
            continue
        pose = np.asarray(kinematics.pose(candidate), dtype=float)
        pose[:3] += quat_xyzw_to_matrix(pose[3:]) @ tcp_offset
        displacement = pose[:3] - start[:3]
        rise = float(np.dot(displacement, -down))
        lateral = float(np.linalg.norm(displacement + rise * down))
        vertical_deviation = math.asin(float(np.clip(abs(np.dot(quat_xyzw_to_matrix(pose[3:])[:, 2], down)), 0, 1)))
        if lateral > 0.01 or vertical_deviation > math.pi / 12:
            continue
        score = (abs(rise - height_m), abs(float(delta)))
        if best is None or score < best[0]:
            best = (score, candidate, pose, rise, float(delta))
    if best is None or best[0][0] > 0.002:
        raise LevelToolUnreachable("joint-5 height adjustment is unavailable at this posture")
    return best[1:]
