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

"""Load and validate per-machine calibration frame transforms."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

SUPPORTED_VERSION = 1
SUPPORTED_RPY_ORDER = "zyx"
SUPPORTED_LENGTH_UNIT = "m"
SUPPORTED_ANGLE_UNIT = "rad"


@dataclass(frozen=True)
class FrameCalibration:
    """Validated calibration frames for one robot model."""

    source: str
    version: int
    world: str
    rpy_order: str
    length_unit: str
    angle_unit: str
    calibrated_at: str | None
    tool: str | None
    arms: dict[str, np.ndarray]
    cameras: dict[str, dict[str, Any]]

    def arm_transform(self, arm_name: str) -> np.ndarray:
        try:
            return self.arms[arm_name].copy()
        except KeyError as exc:
            raise ValueError(f"calibration has no arm {arm_name!r}") from exc

    def camera_metadata(self, camera_name: str) -> dict[str, Any]:
        try:
            entry = self.cameras[camera_name]
        except KeyError as exc:
            raise ValueError(f"calibration has no camera {camera_name!r}") from exc
        metadata = {"mount": entry["mount"]}
        if entry.get("arm") is not None:
            metadata["arm"] = entry["arm"]
        if entry.get("rms_m") is not None:
            metadata["rms_m"] = entry["rms_m"]
        return metadata

    def flange_camera(self, camera_name: str) -> np.ndarray:
        try:
            entry = self.cameras[camera_name]
        except KeyError as exc:
            raise ValueError(f"calibration has no camera {camera_name!r}") from exc
        matrix = entry.get("T_flange_cam")
        if entry.get("mount") != "wrist" or matrix is None:
            raise ValueError(f"camera {camera_name!r} does not define a wrist T_flange_cam transform")
        return matrix.copy()


def _matrix4(value: Any, label: str) -> np.ndarray:
    try:
        matrix = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be a numeric 4×4 transform") from exc
    if matrix.size != 16:
        raise ValueError(f"{label} must contain 16 values, got shape {matrix.shape}")
    matrix = matrix.reshape(4, 4)
    if not np.all(np.isfinite(matrix)):
        raise ValueError(f"{label} must contain finite values")
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6, rtol=0.0):
        raise ValueError(f"{label} homogeneous bottom row must be [0, 0, 0, 1]")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3, rtol=0.0):
        raise ValueError(f"{label} rotation must be orthonormal")
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-3, rtol=0.0):
        raise ValueError(f"{label} rotation determinant must be +1")
    return matrix


def load_frames(path: str | Path) -> FrameCalibration:
    """Load a ``*_frames.json`` calibration file and validate its coordinate contract."""
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except OSError as exc:
        raise FileNotFoundError(f"找不到标定文件：{source}") from exc
    except ValueError as exc:
        raise ValueError(f"{source}: 标定文件不是合法 JSON：{exc}") from exc
    if not isinstance(payload, dict):
        raise ValueError(f"{source}: 标定文件顶层必须是对象")

    version = payload.get("version")
    if type(version) is not int or version != SUPPORTED_VERSION:
        raise ValueError(f"{source}: 不支持的标定版本 {version!r}（当前只支持 {SUPPORTED_VERSION}）")
    world = payload.get("world")
    if not isinstance(world, str) or not world.strip():
        raise ValueError(f"{source}: world 必须是非空字符串")
    rpy_order = payload.get("rpy_order")
    if rpy_order != SUPPORTED_RPY_ORDER:
        raise ValueError(f"{source}: rpy_order 只支持 {SUPPORTED_RPY_ORDER!r}，实际为 {rpy_order!r}")
    length_unit = payload.get("length_unit")
    if length_unit != SUPPORTED_LENGTH_UNIT:
        raise ValueError(f"{source}: length_unit 只支持 {SUPPORTED_LENGTH_UNIT!r}，实际为 {length_unit!r}")
    angle_unit = payload.get("angle_unit")
    if angle_unit != SUPPORTED_ANGLE_UNIT:
        raise ValueError(f"{source}: angle_unit 只支持 {SUPPORTED_ANGLE_UNIT!r}，实际为 {angle_unit!r}")

    calibrated_at = payload.get("calibrated_at")
    if calibrated_at is not None and not isinstance(calibrated_at, str):
        raise ValueError(f"{source}: calibrated_at 必须是字符串或 null")
    tool = payload.get("tool")
    if tool is not None and not isinstance(tool, str):
        raise ValueError(f"{source}: tool 必须是字符串或 null")

    raw_arms = payload.get("arms")
    if not isinstance(raw_arms, dict) or not raw_arms:
        raise ValueError(f"{source}: arms 必须是非空对象")
    arms: dict[str, np.ndarray] = {}
    for arm_name, entry in raw_arms.items():
        if not isinstance(arm_name, str) or not arm_name.strip():
            raise ValueError(f"{source}: arms 的键必须是非空字符串")
        if not isinstance(entry, dict):
            raise ValueError(f"{source}: arms.{arm_name} 必须是对象")
        arms[arm_name] = _matrix4(entry.get("T_world_base"), f"{source}: arms.{arm_name}.T_world_base")

    raw_cameras = payload.get("cameras")
    if not isinstance(raw_cameras, dict):
        raise ValueError(f"{source}: cameras 必须是对象")
    cameras: dict[str, dict[str, Any]] = {}
    for camera_name, entry in raw_cameras.items():
        if not isinstance(camera_name, str) or not camera_name.strip():
            raise ValueError(f"{source}: cameras 的键必须是非空字符串")
        if not isinstance(entry, dict):
            raise ValueError(f"{source}: cameras.{camera_name} 必须是对象")
        mount = entry.get("mount")
        if mount not in {"wrist", "fixed"}:
            raise ValueError(f"{source}: cameras.{camera_name}.mount 必须是 wrist 或 fixed")
        parsed: dict[str, Any] = {"mount": mount}
        if mount == "wrist":
            arm_name = entry.get("arm")
            if not isinstance(arm_name, str) or arm_name not in arms:
                raise ValueError(f"{source}: cameras.{camera_name}.arm 必须引用已定义的机械臂")
            parsed["arm"] = arm_name
            parsed["T_flange_cam"] = _matrix4(
                entry.get("T_flange_cam"), f"{source}: cameras.{camera_name}.T_flange_cam"
            )
        else:
            parsed["T_world_cam"] = _matrix4(entry.get("T_world_cam"), f"{source}: cameras.{camera_name}.T_world_cam")
        if "rms_m" in entry and entry["rms_m"] is not None:
            rms = entry["rms_m"]
            if type(rms) not in (int, float) or not np.isfinite(rms) or rms < 0:
                raise ValueError(f"{source}: cameras.{camera_name}.rms_m 必须是非负有限数")
            parsed["rms_m"] = float(rms)
        cameras[camera_name] = parsed

    return FrameCalibration(
        source=str(source),
        version=version,
        world=world,
        rpy_order=rpy_order,
        length_unit=length_unit,
        angle_unit=angle_unit,
        calibrated_at=calibrated_at,
        tool=tool,
        arms=arms,
        cameras=cameras,
    )


__all__ = ["FrameCalibration", "load_frames"]
