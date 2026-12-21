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

"""RM65 roll-free orientation tracking in the arm base frame.

The tracked target is an ``arm_base`` point. The tool shaft, flange, and TCP are
collinear along the tool ``+z`` axis, so the controller aims the shaft from the
joint 4/5 wrist center toward the target while leaving the TCP position free.
Only the three orientation constraints are solved; wrist-center motion is a
nullspace regularizer, and joint limits plus per-tick step limits keep the motion
continuous.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from robot.kinematics.rm65 import RM65_WRIST_TO_FLANGE_M
from robot.kinematics.transforms import (
    quat_xyzw_conjugate,
    quat_xyzw_multiply,
    quat_xyzw_to_matrix,
    quat_xyzw_to_rotvec,
    rpy_to_quat_xyzw,
)

TRACK_MIN_TARGET_DISTANCE_M = 0.05
TRACK_POLE_EPS = 1e-2
TRACK_Z_ALIGN_PRIORITY_RAD = 0.12
TRACK_ORIENTATION_DAMPING = 1e-3
TRACK_POSITION_GAIN = 0.05
TRACK_POSITION_MAX_SPEED_M_S = 0.1
TRACK_POSITION_DAMPING_M = 0.05
TRACK_CONVERGED_RAD = 0.02
TRACK_MAX_DT_S = 0.1


@dataclass(frozen=True)
class TrackingStep:
    joint: np.ndarray
    yaw: float | None
    wrist_ref: np.ndarray | None
    reason: str | None
    orientation_error_rad: float | None


@dataclass(frozen=True)
class TrackingMetrics:
    target_distance_m: float
    desired_rpy: np.ndarray | None
    yaw: float | None
    pointing_error_rad: float | None
    orientation_error_rad: float | None
    reason: str | None


def roll_free_rpy(direction: np.ndarray, previous_yaw: float | None = None) -> tuple[np.ndarray, float]:
    """Return ``[0, pitch, yaw]`` with tool ``+z`` along ``direction``."""
    unit = _unit_direction(direction)
    pitch = math.acos(float(np.clip(unit[2], -1.0, 1.0)))
    horizontal = math.hypot(float(unit[0]), float(unit[1]))
    if horizontal < TRACK_POLE_EPS:
        yaw = float(previous_yaw) if previous_yaw is not None else 0.0
    else:
        yaw = math.atan2(float(unit[1]), float(unit[0]))
    return np.array([0.0, pitch, yaw], dtype=np.float64), yaw


def wrist_center(kinematics, joint: np.ndarray) -> np.ndarray:
    """Joint 4/5 wrist center in ``arm_base`` for a joint configuration."""
    pose = np.asarray(kinematics.pose(np.asarray(joint, dtype=np.float64)), dtype=np.float64)
    rotation = quat_xyzw_to_matrix(pose[3:])
    return pose[:3] - RM65_WRIST_TO_FLANGE_M * rotation[:, 2]


def tracking_metrics(
    kinematics,
    joint: np.ndarray,
    target: np.ndarray,
    *,
    previous_yaw: float | None = None,
) -> TrackingMetrics:
    """Measured pointing error and roll-free desired RPY for a tracked point."""
    point = _target_values(target)
    pose = np.asarray(kinematics.pose(np.asarray(joint, dtype=np.float64)), dtype=np.float64)
    rotation = quat_xyzw_to_matrix(pose[3:])
    tool_axis = rotation[:, 2]
    center = pose[:3] - RM65_WRIST_TO_FLANGE_M * tool_axis
    delta = point - center
    distance = float(np.linalg.norm(delta))
    if distance < TRACK_MIN_TARGET_DISTANCE_M:
        return TrackingMetrics(distance, None, previous_yaw, None, None, "target_too_close")
    unit = delta / distance
    rpy, yaw = roll_free_rpy(unit, previous_yaw)
    pointing_error = math.acos(float(np.clip(np.dot(tool_axis, unit), -1.0, 1.0)))
    orientation_error = float(np.linalg.norm(_orientation_error_vector(pose, rpy)))
    return TrackingMetrics(distance, rpy, yaw, pointing_error, orientation_error, None)


def tracking_step(
    kinematics,
    joint: np.ndarray,
    target: np.ndarray,
    *,
    wrist_ref: np.ndarray | None = None,
    previous_yaw: float | None = None,
    max_joint_speed_rad_s: float,
    dt: float,
) -> TrackingStep:
    """Advance one smooth orientation-only tracking step from ``joint``."""
    q = np.asarray(joint, dtype=np.float64).reshape(-1).copy()
    if q.shape != (6,):
        raise ValueError("joint must contain six values")
    speed = float(max_joint_speed_rad_s)
    if not math.isfinite(speed) or speed <= 0.0:
        raise ValueError("max_joint_speed_rad_s must be positive and finite")
    dt = float(dt)
    if not math.isfinite(dt) or dt <= 0.0:
        return TrackingStep(q, previous_yaw, None if wrist_ref is None else wrist_ref.copy(), None, None)

    point = _target_values(target)
    pose = np.asarray(kinematics.pose(q), dtype=np.float64)
    rotation = quat_xyzw_to_matrix(pose[3:])
    tool_axis = rotation[:, 2]
    center = pose[:3] - RM65_WRIST_TO_FLANGE_M * tool_axis
    delta = point - center
    distance = float(np.linalg.norm(delta))
    if distance < TRACK_MIN_TARGET_DISTANCE_M:
        return TrackingStep(q, previous_yaw, None if wrist_ref is None else wrist_ref.copy(), "target_too_close", None)

    unit = delta / distance
    rpy, yaw = roll_free_rpy(unit, previous_yaw)
    orientation_vector = _orientation_error_vector(pose, rpy)
    orientation_error = float(np.linalg.norm(orientation_vector))
    if orientation_error <= TRACK_CONVERGED_RAD:
        return TrackingStep(q, yaw, center.copy(), None, orientation_error)

    z_angle = math.acos(float(np.clip(np.dot(tool_axis, unit), -1.0, 1.0)))
    if z_angle > TRACK_Z_ALIGN_PRIORITY_RAD:
        cross = np.cross(tool_axis, unit)
        cross_norm = float(np.linalg.norm(cross))
        axis = cross / cross_norm if cross_norm > 1e-4 else rotation[:, 0]
        error_vector = axis * z_angle
    else:
        error_vector = orientation_vector

    step_dt = min(dt, TRACK_MAX_DT_S)
    max_step = speed * step_dt
    error_norm = float(np.linalg.norm(error_vector))
    if error_norm > max_step:
        error_vector *= max_step / error_norm

    jacobian = np.asarray(kinematics.jacobian(q), dtype=np.float64)
    angular_jacobian = jacobian[:3]
    linear_jacobian = jacobian[3:]
    wrist_jacobian = linear_jacobian + RM65_WRIST_TO_FLANGE_M * (_skew(tool_axis) @ angular_jacobian)
    limits = np.asarray(kinematics.joint_limits, dtype=np.float64)
    step, free = _active_dls(angular_jacobian, error_vector, q, limits)

    reference = center if wrist_ref is None else np.asarray(wrist_ref, dtype=np.float64)
    if reference.shape != (3,) or not np.all(np.isfinite(reference)):
        reference = center
    wrist_error = TRACK_POSITION_GAIN * (reference - center)
    wrist_error_norm = float(np.linalg.norm(wrist_error))
    if wrist_error_norm > TRACK_POSITION_MAX_SPEED_M_S:
        wrist_error *= TRACK_POSITION_MAX_SPEED_M_S / wrist_error_norm
    if np.any(free):
        angular_free = angular_jacobian[:, free]
        angular_pinv = _damped_pinv(angular_free, TRACK_ORIENTATION_DAMPING)
        nullspace = np.eye(int(np.sum(free))) - angular_pinv @ angular_free
        wrist_pinv = _damped_pinv(wrist_jacobian[:, free], TRACK_POSITION_DAMPING_M)
        step[free] += nullspace @ (wrist_pinv @ wrist_error)

    max_delta = float(np.max(np.abs(step)))
    if max_delta > max_step:
        step *= max_step / max_delta
    next_joint = np.clip(q + step, limits[:, 0], limits[:, 1])
    next_ref = center.copy() if orientation_error <= TRACK_CONVERGED_RAD else None
    if next_ref is None and wrist_ref is not None:
        next_ref = reference.copy()
    return TrackingStep(next_joint, yaw, next_ref, None, orientation_error)


def _orientation_error_vector(pose: np.ndarray, desired_rpy: np.ndarray) -> np.ndarray:
    desired_quaternion = rpy_to_quat_xyzw(desired_rpy)
    return quat_xyzw_to_rotvec(quat_xyzw_multiply(desired_quaternion, quat_xyzw_conjugate(pose[3:])))


def _active_dls(
    jacobian: np.ndarray,
    error: np.ndarray,
    joint: np.ndarray,
    limits: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Damped least-squares step with outward joint-limit directions removed."""
    count = int(jacobian.shape[1])
    free = np.ones(count, dtype=bool)
    step = np.zeros(count, dtype=np.float64)
    for _ in range(count):
        if not np.any(free):
            return np.zeros(count, dtype=np.float64), free
        free_jacobian = jacobian[:, free]
        free_step = _damped_pinv(free_jacobian, TRACK_ORIENTATION_DAMPING) @ error
        step.fill(0.0)
        step[free] = free_step
        proposed = joint + step
        violating = ((proposed < limits[:, 0]) & (step < 0.0)) | ((proposed > limits[:, 1]) & (step > 0.0))
        violating &= free
        if not np.any(violating):
            return step, free
        free &= ~violating
    return np.zeros(count, dtype=np.float64), free


def _damped_pinv(jacobian: np.ndarray, damping: float) -> np.ndarray:
    gram = jacobian @ jacobian.T + (damping**2) * np.eye(jacobian.shape[0])
    return np.linalg.solve(gram, jacobian).T


def _skew(vector: np.ndarray) -> np.ndarray:
    x, y, z = (float(value) for value in vector)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def _unit_direction(direction: np.ndarray) -> np.ndarray:
    values = np.asarray(direction, dtype=np.float64).reshape(-1)
    if values.shape != (3,) or not np.all(np.isfinite(values)):
        raise ValueError("direction must contain three finite values")
    norm = float(np.linalg.norm(values))
    if norm < 1e-9:
        raise ValueError("direction must be non-zero")
    return values / norm


def _target_values(target: np.ndarray) -> np.ndarray:
    values = np.asarray(target, dtype=np.float64).reshape(-1)
    if values.shape != (3,) or not np.all(np.isfinite(values)):
        raise ValueError("target must contain three finite values")
    return values
