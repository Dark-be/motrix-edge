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

"""Aim the tool horizontally toward a target and level the calibrated camera image."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from robot.kinematics.rm65 import RM65_WRIST_TO_FLANGE_M
from robot.kinematics.transforms import quat_xyzw_to_matrix

from .horizontal_geometry import horizontal_direction
from .tracking import TRACK_CONVERGED_RAD, TRACK_MAX_DT_S, TRACK_MIN_TARGET_DISTANCE_M

DEFAULT_GRAVITY_DOWN_ARM = np.array([0.0, 0.0, -1.0])
_MIN_LEVEL_PROJECTION = 0.05
_BASE_DAMPING = 1e-3
_SINGULAR_THRESHOLD = 0.08
_MIN_IMPROVEMENT_RAD = 1e-5
TRACK_TARGET_NEAR_ARM_M = 1.0
TRACK_TARGET_FAR_ARM_M = 1.5
TRACK_CAMERA_NEAR_STANDOFF_M = 0.1
TRACK_CAMERA_FAR_STANDOFF_M = 0.5
TRACK_CAMERA_NEAR_CLEARANCE_M = 0.05
TRACK_CAMERA_FAR_CLEARANCE_M = 0.25
TRACK_MAX_TOOL_VERTICAL_RAD = math.radians(25)
TRACK_MAX_OPTICAL_ERROR_RAD = math.radians(35)


@dataclass(frozen=True)
class CameraTrackingMetrics:
    target_distance_m: float
    camera_distance_m: float
    pointing_error_rad: float | None
    target_pointing_error_rad: float | None
    tool_vertical_deviation_rad: float | None
    optical_error_rad: float | None
    horizon_error_rad: float | None
    orientation_error_rad: float | None
    reason: str | None


@dataclass(frozen=True)
class CameraTrackingStep:
    joint: np.ndarray
    wrist_ref: np.ndarray | None
    reason: str | None


def _camera_state(kinematics, joint: np.ndarray, flange_camera: np.ndarray):
    pose = np.asarray(kinematics.pose(joint), dtype=np.float64)
    rotation = quat_xyzw_to_matrix(pose[3:])
    camera_rotation = rotation @ flange_camera[:3, :3]
    center = pose[:3] - RM65_WRIST_TO_FLANGE_M * rotation[:, 2]
    camera_position = pose[:3] + rotation @ flange_camera[:3, 3]
    return center, rotation, camera_rotation, camera_position


def _gravity_down(value: np.ndarray) -> np.ndarray:
    down = np.asarray(value, dtype=np.float64).reshape(-1)
    if down.shape != (3,) or not np.all(np.isfinite(down)):
        raise ValueError("gravity_down_arm must contain three finite values")
    length = float(np.linalg.norm(down))
    if length < 1e-9:
        raise ValueError("gravity_down_arm must be nonzero")
    return down / length


def _camera_distance_goals(target: np.ndarray) -> tuple[float, float]:
    """Relax camera standoff as a target approaches the arm base."""
    arm_distance = float(np.linalg.norm(target))
    progress = float(
        np.clip((arm_distance - TRACK_TARGET_NEAR_ARM_M) / (TRACK_TARGET_FAR_ARM_M - TRACK_TARGET_NEAR_ARM_M), 0.0, 1.0)
    )
    blend = progress * progress * (3.0 - 2.0 * progress)
    standoff = TRACK_CAMERA_NEAR_STANDOFF_M + blend * (TRACK_CAMERA_FAR_STANDOFF_M - TRACK_CAMERA_NEAR_STANDOFF_M)
    clearance = TRACK_CAMERA_NEAR_CLEARANCE_M + blend * (TRACK_CAMERA_FAR_CLEARANCE_M - TRACK_CAMERA_NEAR_CLEARANCE_M)
    return standoff, clearance


def _preferred_direction(delta: np.ndarray, down: np.ndarray):
    """Aim at the point where possible, limiting excessive tool pitch for grasp handoff."""
    horizontal, horizontal_length = horizontal_direction(delta, down)
    if horizontal is None:
        return None, None
    vertical = float(np.dot(delta, down))
    distance = float(np.linalg.norm(delta))
    tilt = math.atan2(vertical, horizontal_length)
    if abs(tilt) <= TRACK_MAX_TOOL_VERTICAL_RAD:
        direction = delta / distance
        derivative = (np.eye(3) - np.outer(direction, direction)) / distance
    else:
        direction = (
            math.cos(TRACK_MAX_TOOL_VERTICAL_RAD) * horizontal
            + math.copysign(math.sin(TRACK_MAX_TOOL_VERTICAL_RAD), tilt) * down
        )
        derivative = (
            math.cos(TRACK_MAX_TOOL_VERTICAL_RAD)
            * (np.eye(3) - np.outer(horizontal, horizontal))
            @ (np.eye(3) - np.outer(down, down))
            / horizontal_length
        )
    return direction, derivative


def camera_tracking_metrics(
    kinematics,
    joint: np.ndarray,
    target: np.ndarray,
    flange_camera: np.ndarray,
    *,
    gravity_down_arm: np.ndarray = DEFAULT_GRAVITY_DOWN_ARM,
) -> CameraTrackingMetrics:
    down = _gravity_down(gravity_down_arm)
    point = np.asarray(target, dtype=np.float64).reshape(-1)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("camera target must contain three finite values")
    center, flange_rotation, rotation, camera_position = _camera_state(kinematics, joint, flange_camera)
    delta = point - center
    distance = float(np.linalg.norm(delta))
    camera_distance = float(np.linalg.norm(point - camera_position))
    if distance < TRACK_MIN_TARGET_DISTANCE_M:
        return CameraTrackingMetrics(distance, camera_distance, None, None, None, None, None, None, "target_too_close")
    direction, _ = _preferred_direction(delta, down)
    axis = flange_rotation[:, 2]
    vertical_deviation = math.asin(float(np.clip(abs(np.dot(axis, down)), 0.0, 1.0)))
    target_pointing = math.acos(float(np.clip(np.dot(axis, delta / distance), -1.0, 1.0)))
    optical_direction = (point - camera_position) / camera_distance if camera_distance > 1e-9 else None
    optical_error = (
        math.acos(float(np.clip(np.dot(rotation[:, 2], optical_direction), -1.0, 1.0)))
        if optical_direction is not None
        else None
    )
    if direction is None:
        return CameraTrackingMetrics(
            distance,
            camera_distance,
            None,
            target_pointing,
            vertical_deviation,
            optical_error,
            None,
            None,
            "horizontal_target_too_close",
        )
    pointing = math.acos(float(np.clip(np.dot(axis, direction), -1.0, 1.0)))
    optical_axis = rotation[:, 2]
    down_projection = down - np.dot(down, optical_axis) * optical_axis
    if float(np.linalg.norm(down_projection)) < _MIN_LEVEL_PROJECTION:
        return CameraTrackingMetrics(
            distance,
            camera_distance,
            pointing,
            target_pointing,
            vertical_deviation,
            optical_error,
            None,
            pointing,
            "horizon_undefined",
        )
    horizon = math.atan2(float(np.dot(down, rotation[:, 0])), float(np.dot(down, rotation[:, 1])))
    return CameraTrackingMetrics(
        distance,
        camera_distance,
        pointing,
        target_pointing,
        vertical_deviation,
        optical_error,
        horizon,
        math.hypot(pointing, horizon),
        None,
    )


def _pseudoinverse(matrix: np.ndarray, damping: float = 0.0) -> np.ndarray:
    if matrix.size == 0:
        return np.zeros((matrix.shape[1], matrix.shape[0]))
    u, singular, vh = np.linalg.svd(matrix, full_matrices=False)
    if not singular.size:
        return np.zeros((matrix.shape[1], matrix.shape[0]))
    threshold = max(float(singular[0]) * 1e-5, 1e-8)
    weights = np.zeros_like(singular)
    valid = singular > threshold
    weights[valid] = singular[valid] / (singular[valid] * singular[valid] + damping * damping)
    return (vh.T * weights) @ u.T


def camera_tracking_step(
    kinematics,
    joint: np.ndarray,
    target: np.ndarray,
    flange_camera: np.ndarray,
    *,
    wrist_ref: np.ndarray | None,
    max_joint_speed_rad_s: float,
    dt: float,
    gravity_down_arm: np.ndarray = DEFAULT_GRAVITY_DOWN_ARM,
) -> CameraTrackingStep:
    down = _gravity_down(gravity_down_arm)
    q = np.asarray(joint, dtype=np.float64).reshape(-1)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        raise ValueError("joint must contain six finite values")
    point = np.asarray(target, dtype=np.float64).reshape(-1)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("camera target must contain three finite values")
    standoff, clearance = _camera_distance_goals(point)
    speed = float(max_joint_speed_rad_s)
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError("max_joint_speed_rad_s must be positive and finite")
    if not math.isfinite(dt) or dt <= 0:
        return CameraTrackingStep(q.copy(), wrist_ref, None)

    center, flange_rotation, rotation, _ = _camera_state(kinematics, q, flange_camera)
    delta = point - center
    distance = float(np.linalg.norm(delta))
    if distance < TRACK_MIN_TARGET_DISTANCE_M:
        return CameraTrackingStep(q.copy(), wrist_ref, "target_too_close")
    direction, direction_derivative = _preferred_direction(delta, down)
    if direction is None:
        return CameraTrackingStep(q.copy(), wrist_ref, "horizontal_target_too_close")
    axis = flange_rotation[:, 2]
    before = camera_tracking_metrics(kinematics, q, point, flange_camera, gravity_down_arm=down)
    seeking_view = before.optical_error_rad is not None and before.optical_error_rad > TRACK_MAX_OPTICAL_ERROR_RAD
    if seeking_view:
        direction = delta / distance
        direction_derivative = (np.eye(3) - np.outer(direction, direction)) / distance
    if (
        not seeking_view
        and before.pointing_error_rad <= TRACK_CONVERGED_RAD
        and (before.horizon_error_rad is None or abs(before.horizon_error_rad) <= TRACK_CONVERGED_RAD)
    ):
        return CameraTrackingStep(q.copy(), wrist_ref, before.reason)
    max_step = speed * min(dt, TRACK_MAX_DT_S)
    jacobian = np.asarray(kinematics.jacobian(q), dtype=np.float64)
    angular_jacobian = jacobian[:3]
    wrist_jacobian = jacobian[3:] + RM65_WRIST_TO_FLANGE_M * (_skew(axis) @ angular_jacobian)
    cross = np.cross(axis, direction)
    cross_norm = float(np.linalg.norm(cross))
    angle = math.atan2(cross_norm, float(np.dot(axis, direction)))
    rotation_error = flange_rotation[:, 0] * angle if cross_norm < 1e-8 else cross * (angle / cross_norm)
    pointing_error = flange_rotation[:, :2].T @ rotation_error
    pointing_jacobian = flange_rotation[:, :2].T @ (
        angular_jacobian + _skew(axis) @ direction_derivative @ wrist_jacobian
    )
    error_norm = float(np.linalg.norm(pointing_error))
    if error_norm > max_step:
        pointing_error *= max_step / error_norm
    singular = np.linalg.svd(pointing_jacobian, compute_uv=False)
    damping = _BASE_DAMPING + max(0.0, _SINGULAR_THRESHOLD - float(singular[-1]))
    limits = np.asarray(kinematics.joint_limits, dtype=np.float64)
    free = np.ones(6, dtype=bool)
    primary = np.zeros(6)
    for _ in range(6):
        if not np.any(free):
            break
        candidate = _pseudoinverse(pointing_jacobian[:, free], damping) @ pointing_error
        primary.fill(0.0)
        primary[free] = candidate
        outward = ((q + primary < limits[:, 0]) & (primary < 0)) | ((q + primary > limits[:, 1]) & (primary > 0))
        outward &= free
        if not np.any(outward):
            break
        free[outward] = False
    primary[~free] = 0.0
    primary_projector = np.zeros((6, 6))
    if np.any(free):
        free_jacobian = pointing_jacobian[:, free]
        primary_projector[np.ix_(free, free)] = (
            np.eye(int(np.sum(free))) - _pseudoinverse(free_jacobian) @ free_jacobian
        )

    correction = primary.copy()
    available = primary_projector
    optical_axis = rotation[:, 2]
    down_projection = down - np.dot(down, optical_axis) * optical_axis
    if float(np.linalg.norm(down_projection)) >= _MIN_LEVEL_PROJECTION:
        horizon = math.atan2(float(np.dot(down, rotation[:, 0])), float(np.dot(down, rotation[:, 1])))
        gx = float(np.dot(down, rotation[:, 0]))
        gy = float(np.dot(down, rotation[:, 1]))
        horizon_gradient = (gy * np.cross(rotation[:, 0], down) - gx * np.cross(rotation[:, 1], down)) / (
            gx * gx + gy * gy
        )
        level_jacobian = horizon_gradient @ angular_jacobian
        level_row = level_jacobian @ available
        if float(np.linalg.norm(level_row)) > 1e-8:
            level_error = float(np.clip(-horizon, -max_step, max_step))
            level_inverse = _pseudoinverse(level_row.reshape(1, -1))[:, 0]
            correction += available @ (level_inverse * (level_error - level_jacobian @ correction))

    max_joint_step = float(np.max(np.abs(correction)))
    if max_joint_step > max_step:
        correction *= max_step / max_joint_step
    for scale in (1.0, 0.5, 0.25, 0.125, 0.0625):
        next_joint = np.clip(q + scale * correction, limits[:, 0], limits[:, 1])
        after = camera_tracking_metrics(kinematics, next_joint, point, flange_camera, gravity_down_arm=down)
        if after.pointing_error_rad is None:
            continue
        if after.camera_distance_m < clearance and (
            before.camera_distance_m >= clearance or after.camera_distance_m < before.camera_distance_m - 1e-5
        ):
            continue
        if (
            not seeking_view
            and after.optical_error_rad is not None
            and after.optical_error_rad > TRACK_MAX_OPTICAL_ERROR_RAD
        ):
            continue
        if (
            seeking_view
            and before.optical_error_rad is not None
            and after.optical_error_rad is not None
            and after.optical_error_rad > before.optical_error_rad + 1e-5
        ):
            continue
        before_pointing = before.target_pointing_error_rad if seeking_view else before.pointing_error_rad
        after_pointing = after.target_pointing_error_rad if seeking_view else after.pointing_error_rad
        pointing_improved = after_pointing < before_pointing - _MIN_IMPROVEMENT_RAD
        pointing_held = before_pointing <= TRACK_CONVERGED_RAD and after_pointing <= TRACK_CONVERGED_RAD
        leveling_improved = (
            before.horizon_error_rad is not None
            and after.horizon_error_rad is not None
            and abs(after.horizon_error_rad) < abs(before.horizon_error_rad) - _MIN_IMPROVEMENT_RAD
        )
        # Standoff is a soft resistance to approaching, never a goal that drives retreat.
        closing_penalty = max(0.0, min(standoff, before.camera_distance_m) - after.camera_distance_m)
        useful_gain = before_pointing - after_pointing
        if before.horizon_error_rad is not None and after.horizon_error_rad is not None:
            useful_gain += max(0.0, abs(before.horizon_error_rad) - abs(after.horizon_error_rad))
        if (pointing_improved or (pointing_held and leveling_improved)) and useful_gain > 0.5 * closing_penalty:
            return CameraTrackingStep(next_joint, wrist_ref, None)
    return CameraTrackingStep(q.copy(), wrist_ref, "tracking_stalled")


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = vector
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)
