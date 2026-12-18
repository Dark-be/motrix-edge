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

"""Edge Pose6/RPY 与 MotrixSim Pose7 的控制器边界换算。"""

from __future__ import annotations

import numpy as np


def make_transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    """``4×4`` 齐次变换：``[R | t; 0 0 0 1]``（重力标定要逐连杆的基座系位姿）。"""
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    transform[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return transform


def rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    """Edge RPY (``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``) → 3×3 rotation matrix."""
    return quat_xyzw_to_matrix(rpy_to_quat_xyzw(np.asarray(rpy, dtype=np.float64)))


def quat_xyzw_to_matrix(quaternion: np.ndarray) -> np.ndarray:
    """Quaternion ``[x, y, z, w]`` → 3×3 rotation matrix."""
    x, y, z, w = _quat_xyzw_values(quaternion)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def quat_xyzw_multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """Hamilton product of two ``[x, y, z, w]`` quaternions."""
    x1, y1, z1, w1 = _quat_xyzw_values(left)
    x2, y2, z2, w2 = _quat_xyzw_values(right)
    result = np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        dtype=np.float64,
    )
    return result / np.linalg.norm(result)


def quat_xyzw_conjugate(quaternion: np.ndarray) -> np.ndarray:
    """Conjugate of a unit ``[x, y, z, w]`` quaternion."""
    x, y, z, w = _quat_xyzw_values(quaternion)
    return np.array([-x, -y, -z, w], dtype=np.float64)


def quat_xyzw_to_rotvec(quaternion: np.ndarray) -> np.ndarray:
    """Shortest rotation vector ``axis * angle`` for a unit ``[x, y, z, w]`` quaternion."""
    x, y, z, w = _quat_xyzw_values(quaternion)
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    vector = np.array([x, y, z], dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * float(np.arctan2(norm, w))
    return vector * (angle / norm)


def pose7_to_transform(pose: np.ndarray) -> np.ndarray:
    """MotrixSim ``xyz + quat(xyzw)`` → 4×4 homogeneous transform."""
    values = _pose7_values(pose)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = quat_xyzw_to_matrix(values[3:])
    transform[:3, 3] = values[:3]
    return transform


def pose6_to_transform(pose: np.ndarray) -> np.ndarray:
    """Edge ``xyz + rpy`` → 4×4 homogeneous transform."""
    values = np.asarray(pose, dtype=np.float64).reshape(-1)
    if values.shape != (6,) or not np.all(np.isfinite(values)):
        raise ValueError("pose must contain exactly six finite values")
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rpy_to_matrix(values[3:])
    transform[:3, 3] = values[:3]
    return transform


def transform_point(transform: np.ndarray, point: np.ndarray) -> np.ndarray:
    """Apply a 4×4 transform to one 3-vector or an ``(N, 3)`` array of points."""
    matrix = np.asarray(transform, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError("transform must be a finite 4×4 matrix")
    points = np.asarray(point, dtype=np.float64)
    if points.shape == (3,):
        return matrix[:3, :3] @ points + matrix[:3, 3]
    if points.ndim == 2 and points.shape[1] == 3:
        return points @ matrix[:3, :3].T + matrix[:3, 3]
    raise ValueError("point must be a 3-vector or an (N, 3) array")


def back_project_pixel(u: float, v: float, depth_m: float, intrinsics: dict) -> np.ndarray:
    """Back-project one pixel with depth (metres) using pinhole intrinsics ``fx/fy/cx/cy``."""
    fx, fy, cx, cy = (float(intrinsics[key]) for key in ("fx", "fy", "cx", "cy"))
    if not all(np.isfinite(value) for value in (fx, fy, cx, cy)) or fx <= 0.0 or fy <= 0.0:
        raise ValueError("intrinsics require finite positive fx and fy")
    z = float(depth_m)
    if not np.isfinite(z) or z <= 0.0:
        raise ValueError("depth_m must be finite and positive")
    return np.array([(float(u) - cx) * z / fx, (float(v) - cy) * z / fy, z], dtype=np.float64)


def wrap_angles(angles: np.ndarray) -> np.ndarray:
    """将 Edge RPY 角度归一化到 ``[-pi, pi)``。"""
    values = np.asarray(angles, dtype=np.float64)
    return (values + np.pi) % (2.0 * np.pi) - np.pi


def _pose7_values(pose: np.ndarray) -> np.ndarray:
    values = np.asarray(pose, dtype=np.float64).reshape(-1)
    if values.shape != (7,) or not np.all(np.isfinite(values)):
        raise ValueError("pose must contain exactly seven finite values")
    quaternion_norm = float(np.linalg.norm(values[3:]))
    if not np.isclose(quaternion_norm, 1.0, atol=1e-6, rtol=0.0):
        raise ValueError("pose quaternion must be normalized")
    values = values.copy()
    values[3:] /= quaternion_norm
    return values


def _quat_xyzw_values(quaternion: np.ndarray) -> np.ndarray:
    values = np.asarray(quaternion, dtype=np.float64).reshape(-1)
    if values.shape != (4,) or not np.all(np.isfinite(values)):
        raise ValueError("quaternion must contain exactly four finite values")
    norm = float(np.linalg.norm(values))
    if not np.isclose(norm, 1.0, atol=1e-6, rtol=0.0):
        raise ValueError("quaternion must be normalized")
    return values / norm


def rpy_to_quat_xyzw(rpy: np.ndarray) -> np.ndarray:
    """Edge RPY → MotrixSim 四元数 ``[x, y, z, w]``。"""
    roll, pitch, yaw = np.asarray(rpy, dtype=np.float64) / 2.0
    sr, cr = np.sin(roll), np.cos(roll)
    sp, cp = np.sin(pitch), np.cos(pitch)
    sy, cy = np.sin(yaw), np.cos(yaw)
    return np.array(
        [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ],
        dtype=np.float64,
    )


def quat_xyzw_to_rpy(quaternion: np.ndarray) -> np.ndarray:
    """MotrixSim 四元数 ``[x, y, z, w]`` → Edge RPY。"""
    x, y, z, w = np.asarray(quaternion, dtype=np.float64)
    sin_pitch = float(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    if abs(sin_pitch) >= 1.0 - 1e-12:
        sign = 1.0 if sin_pitch >= 0.0 else -1.0
        roll = np.arctan2(sign * 2.0 * (x * y - z * w), sign * 2.0 * (x * z + y * w))
        return np.array([roll, np.copysign(np.pi / 2.0, sin_pitch), 0.0], dtype=np.float64)
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(sin_pitch)
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array([roll, pitch, yaw], dtype=np.float64)


def pose6_to_pose7(pose: np.ndarray) -> np.ndarray:
    """Edge ``xyz+rpy`` Pose6 → MotrixSim ``xyz+xyzw`` Pose7。"""
    values = np.asarray(pose, dtype=np.float64).reshape(-1)
    if values.shape != (6,) or not np.all(np.isfinite(values)):
        raise ValueError("pose must contain exactly six finite values")
    return np.concatenate([values[:3], rpy_to_quat_xyzw(values[3:])])


def pose7_to_pose6(pose: np.ndarray) -> np.ndarray:
    """MotrixSim ``xyz+xyzw`` Pose7 → Edge ``xyz+rpy`` Pose6。"""
    values = _pose7_values(pose)
    return np.concatenate([values[:3], quat_xyzw_to_rpy(values[3:])])


def validate_pose7(pose: np.ndarray) -> np.ndarray:
    """校验并返回 MotrixSim Pose7。"""
    return _pose7_values(pose)
