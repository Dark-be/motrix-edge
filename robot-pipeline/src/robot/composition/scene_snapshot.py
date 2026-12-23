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

"""Robot-level RGB-D, arm FK, hand-eye, and base-pose snapshot composition."""

from __future__ import annotations

import base64
import threading
import time
from typing import Any, Protocol

import numpy as np

from robot.calibration.frames import FrameCalibration
from robot.sensor.sensor import Sensor

ARM_MOVING_TOL_RAD = 0.01


class SnapshotArm(Protocol):
    """Only arm state and local FK are needed to compose a snapshot."""

    def read(self, observation: str) -> Any: ...
    def flange_transform(self, joint: np.ndarray) -> np.ndarray: ...
    def tcp_offset_transform(self) -> np.ndarray: ...


class SnapshotBase(Protocol):
    def read(self, observation: str) -> Any: ...


class SnapshotCamera(Protocol):
    @property
    def name(self) -> str: ...
    @property
    def depth_alignment(self) -> str: ...
    def read(self, observation: str) -> Any: ...
    def encode_frame(self, frame: dict[str, Any], channel: str) -> tuple[bytes, str, dict[str, str]]: ...


class SceneSnapshot(Sensor):
    """Computed observation with acquisition timestamps; devices are not hardware-synchronized."""

    KIND = "scene"
    OBSERVATIONS = ("snapshot",)

    def __init__(
        self,
        name: str,
        *,
        arm: SnapshotArm,
        base: SnapshotBase,
        camera: SnapshotCamera,
        calibration: FrameCalibration,
        camera_name: str,
    ):
        super().__init__(name)
        if not isinstance(camera_name, str) or not camera_name.strip():
            raise ValueError("scene camera_name must be a nonempty string")
        self.arm = arm
        self.base = base
        self.camera = camera
        self.calibration = calibration
        self.camera_name = camera_name
        self._lock = threading.RLock()
        self._connected = False
        # Validate the calibration entry at construction, before any hardware lookup.
        self.calibration.flange_camera(camera_name)

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def read(self, observation: str) -> Any:
        if observation != "snapshot":
            raise ValueError(f"unknown scene observation {observation!r}")
        if not self._connected:
            raise RuntimeError(f"{self.name}: scene sensor is not connected")
        with self._lock:
            return self._snapshot()

    def _snapshot(self) -> dict[str, Any]:
        started_ns = time.time_ns()
        joint_before = self._joint()
        frame = self.camera.read("frame")
        captured_at_ns = time.time_ns()
        joint_after = self._joint()
        arm_observed_ns = time.time_ns()

        if joint_after.shape != joint_before.shape:
            raise RuntimeError(f"{self.name}: arm joint vector changed shape during capture")
        joint_delta = float(np.max(np.abs(joint_after - joint_before)))
        intrinsics = self.camera.read("intrinsics")
        base_pose = self.base.read("map_pose")
        base_observed_ns = time.time_ns()

        T_arm_flange = np.asarray(self.arm.flange_transform(joint_after), dtype=np.float64)
        if T_arm_flange.shape != (4, 4) or not np.all(np.isfinite(T_arm_flange)):
            raise RuntimeError(f"{self.name}: invalid T_arm_flange from arm")
        T_flange_tcp = np.asarray(self.arm.tcp_offset_transform(), dtype=np.float64)
        if T_flange_tcp.shape != (4, 4) or not np.all(np.isfinite(T_flange_tcp)):
            raise RuntimeError(f"{self.name}: invalid T_flange_tcp from arm")
        T_arm_tcp = T_arm_flange @ T_flange_tcp
        T_flange_cam = self.calibration.flange_camera(self.camera_name)
        T_arm_cam = T_arm_flange @ T_flange_cam

        color = frame["color"]
        if not isinstance(color, np.ndarray) or color.ndim != 3:
            raise RuntimeError(f"{self.name}: camera color frame is invalid")
        color_bytes, color_mime, _ = self.camera.encode_frame(frame, "color")
        images: dict[str, Any] = {
            "color": {
                "mime": color_mime,
                "encoding": "rgb8",
                "width": int(color.shape[1]),
                "height": int(color.shape[0]),
                "timestamp_ns": self._timestamp_ns(frame, "color"),
                "data_base64": base64.b64encode(color_bytes).decode("ascii"),
            }
        }
        depth = frame.get("depth")
        if isinstance(depth, np.ndarray):
            depth_bytes, depth_mime, _ = self.camera.encode_frame(frame, "depth")
            images["depth"] = {
                "mime": depth_mime,
                "encoding": "16UC1",
                "width": int(depth.shape[1]),
                "height": int(depth.shape[0]),
                "timestamp_ns": self._timestamp_ns(frame, "depth"),
                "depth_alignment": self.camera.depth_alignment,
                "data_base64": base64.b64encode(depth_bytes).decode("ascii"),
            }

        color_ts = images["color"]["timestamp_ns"]
        depth_ts = images.get("depth", {}).get("timestamp_ns")
        color_depth_delta_ns = int(depth_ts) - int(color_ts) if color_ts is not None and depth_ts is not None else None
        camera_metadata = self.calibration.camera_metadata(self.camera_name)
        return {
            "capture_started_ns": started_ns,
            "captured_at_ns": captured_at_ns,
            "camera": {
                "component": self.camera.name,
                "name": self.camera_name,
                "depth_alignment": self.camera.depth_alignment,
                "intrinsics": intrinsics,
            },
            "images": images,
            "arm": {
                "joint": joint_after.tolist(),
                "T_arm_flange": T_arm_flange.tolist(),
                "T_flange_tcp": T_flange_tcp.tolist(),
                "T_arm_tcp": T_arm_tcp.tolist(),
                "observed_at_ns": arm_observed_ns,
            },
            "base": {
                "map_pose": base_pose,
                "observed_at_ns": base_observed_ns,
            },
            "calibration": {
                "source": self.calibration.source,
                "world": self.calibration.world,
                "rpy_order": self.calibration.rpy_order,
                "length_unit": self.calibration.length_unit,
                "angle_unit": self.calibration.angle_unit,
                "calibrated_at": self.calibration.calibrated_at,
                "tool": self.calibration.tool,
                "camera": self.camera_name,
                "camera_metadata": camera_metadata,
                "T_flange_cam": T_flange_cam.tolist(),
                "T_arm_cam": T_arm_cam.tolist(),
            },
            "sync": {
                "color_depth_delta_ns": color_depth_delta_ns,
                "arm_joint_delta_max_rad": joint_delta,
                "arm_moved_during_capture": joint_delta > ARM_MOVING_TOL_RAD,
                "arm_observed_at_ns": arm_observed_ns,
                "base_observed_at_ns": base_observed_ns,
            },
        }

    def _joint(self) -> np.ndarray:
        joint = np.asarray(self.arm.read("joint"), dtype=np.float64).reshape(-1)
        if not np.all(np.isfinite(joint)):
            raise RuntimeError(f"{self.name}: arm joint contains non-finite values")
        return joint

    @staticmethod
    def _timestamp_ns(frame: dict[str, Any], channel: str) -> int | None:
        value = frame.get("timestamps_ns", {}).get(channel, frame.get("timestamp_ns"))
        return int(value) if value is not None else None


__all__ = ["SceneSnapshot"]
