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

"""Short straight chassis handoff from a measured point to a fixed tool."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from .map_tracking import _base_arm_transform


def target_center_from_surface(target: Any, tool_axis: Any) -> np.ndarray:
    """Offset a measured surface point along the tool axis."""
    if not isinstance(target, dict) or set(target) - {"point", "surface_offset_m"} or "point" not in target:
        raise ValueError("tool target requires point and optional surface_offset_m")
    point = np.asarray(target["point"], dtype=float)
    offset = target.get("surface_offset_m", 0.0)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("tool point requires three finite arm_base coordinates")
    if type(offset) not in (int, float) or not math.isfinite(offset) or not 0 <= offset <= 0.03:
        raise ValueError("surface_offset_m must be within [0, 0.03]")
    axis = np.asarray(tool_axis, dtype=float)
    axis /= np.linalg.norm(axis)
    return point + offset * axis


def base_tool_delta(point: Any, grip_center: Any, tool_axis: Any, mount: Any) -> dict[str, Any]:
    """Return a relative chassis pose that brings the tool axis to a target point.

    The target and current gripper are in the same arm-base snapshot. The arm
    remains fixed during this move; the result does not depend on a map goal.
    """
    transform = _base_arm_transform(mount)
    point = np.asarray(point, dtype=float)
    center = np.asarray(grip_center, dtype=float)
    axis = np.asarray(tool_axis, dtype=float)
    if any(value.shape != (3,) or not np.all(np.isfinite(value)) for value in (point, center, axis)):
        raise ValueError("base tool alignment requires finite arm_base point, center and axis")
    rotation = transform[:3, :3]
    target_base = rotation @ point + transform[:3, 3]
    center_base = rotation @ center + transform[:3, 3]
    axis_base = rotation @ axis
    planar_axis = axis_base[:2]
    axis_length = float(np.linalg.norm(planar_axis))
    if axis_length < math.cos(math.pi / 12):
        return {"state": "reposition_required", "reason": "tool_not_horizontal"}
    gap = target_base[:2] - center_base[:2]
    distance = float(np.linalg.norm(gap))
    if abs(float(target_base[2] - center_base[2])) > 0.02:
        return {"state": "reposition_required", "reason": "height_mismatch"}
    if distance > 0.35:
        return {"state": "reposition_required", "reason": "target_too_far"}
    # A differential drive must turn to realize a lateral displacement. With
    # the arm extended, that turn sweeps the gripper across the shelf.
    forward, left = (float(value) for value in gap)
    if forward > 0.22 or forward < -0.01:
        return {"state": "reposition_required", "reason": "base_stance_required", "forward_m": forward}
    # Judge the residual after a straight move using the closure tolerances.
    # The bearing of a centimetre-scale gap is not a chassis rotation command.
    residual = target_base - center_base
    residual[0] -= max(0.0, forward)
    if float(np.linalg.norm(residual)) > 0.015:
        if abs(residual[2]) >= abs(left):
            return {"state": "reposition_required", "reason": "height_mismatch"}
        return {"state": "reposition_required", "reason": "lateral_route_required", "left_m": left}
    if abs(float(np.dot(residual, axis_base))) > 0.006:
        return {"state": "reposition_required", "reason": "tool_axis_mismatch"}
    return {
        "state": "ready"
        if np.linalg.norm(target_base - center_base) <= 0.015
        and abs(float(np.dot(target_base - center_base, axis_base))) <= 0.006
        else "move",
        "target_error_m": distance,
        "height_error_m": float(target_base[2] - center_base[2]),
        "delta": {"forward_m": max(0.0, forward), "left_m": 0.0, "turn_rad": 0.0},
    }
