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
import copy
import threading
import time
import uuid
from collections import OrderedDict
from typing import Any, Protocol

import cv2
import numpy as np

from robot.calibration.frames import FrameCalibration
from robot.kinematics.transforms import back_project_pixel, transform_point
from robot.sensor.depth_samples import DepthSamples
from robot.sensor.sensor import Sensor

ARM_MOVING_TOL_RAD = 0.01

_INVERSE_BROWN_CONRADY_ITERATIONS = 10


def _undistort_pixel_xy(u: int, v: int, intrinsics: dict, model: str, coeffs: np.ndarray) -> np.ndarray:
    """Undistort a pixel into normalized camera coordinates for a supported distortion model."""
    if model == "brown_conrady":
        k = intrinsics
        matrix = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1]], dtype=float)
        return cv2.undistortPoints(np.array([[[u, v]]], dtype=float), matrix, coeffs)[0, 0]
    fx, fy, cx, cy = (float(intrinsics[key]) for key in ("fx", "fy", "cx", "cy"))
    x = (float(u) - cx) / fx
    y = (float(v) - cy) / fy
    x0, y0 = x, y
    k1, k2, p1, p2, k3 = (float(value) for value in coeffs)
    for _ in range(_INVERSE_BROWN_CONRADY_ITERATIONS):
        r2 = x * x + y * y
        radial = 1.0 + ((k3 * r2 + k2) * r2 + k1) * r2
        if radial == 0.0 or not np.isfinite(radial):
            raise ValueError("invalid distortion coefficients")
        icdist = 1.0 / radial
        xq = x / icdist
        yq = y / icdist
        delta_x = 2.0 * p1 * xq * yq + p2 * (r2 + 2.0 * xq * xq)
        delta_y = 2.0 * p2 * xq * yq + p1 * (r2 + 2.0 * yq * yq)
        x = (x0 - delta_x) * icdist
        y = (y0 - delta_y) * icdist
    if not (np.isfinite(x) and np.isfinite(y)):
        raise ValueError("invalid distortion coefficients")
    return np.array([x, y], dtype=float)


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
    CACHE_SIZE = 8
    CACHE_TTL_S = 30.0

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
        self._snapshots = OrderedDict()
        # Validate the calibration entry at construction, before any hardware lookup.
        self.calibration.flange_camera(camera_name)

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False
            self._snapshots.clear()

    def pixel_to_point(self, target: dict) -> dict:
        """Read-only projection of a color pixel using an immutable RGB-D snapshot."""
        if not isinstance(target, dict) or set(target) != {"snapshot_id", "u", "v", "frame"}:
            raise ValueError("pixel_to_point requires snapshot_id, u, v and frame")
        snapshot_id, u, v, frame = (target[k] for k in ("snapshot_id", "u", "v", "frame"))
        if not isinstance(snapshot_id, str) or type(u) is not int or type(v) is not int:
            raise ValueError("snapshot_id must be a string; u and v must be integer pixels")
        if frame not in ("camera", "arm_base"):
            raise ValueError("frame must be camera or arm_base")
        with self._lock:
            if not self._connected:
                raise RuntimeError("scene sensor is not connected")
            self._expire_snapshots()
            cached = self._snapshots.get(snapshot_id)
            if cached is None:
                raise ValueError("unknown or expired snapshot_id; capture a new scene snapshot")
            _, depth, snapshot = cached
            if depth is None or snapshot["camera"]["depth_alignment"] != "aligned_to_color":
                raise ValueError("pixel_to_point requires depth aligned_to_color")
            if snapshot["sync"]["arm_moved_during_capture"]:
                raise ValueError("arm moved during capture; stop and capture again")
            delta = snapshot["sync"]["color_depth_delta_ns"]
            if delta is None or abs(delta) > 50_000_000:
                raise ValueError("color/depth timestamps must be within 50 ms")
            scale = snapshot["camera"]["intrinsics"].get("depth_scale_m")
            if type(scale) not in (float, int) or not np.isfinite(scale) or scale <= 0:
                raise ValueError("snapshot has no valid depth_scale_m")
            intrinsics = snapshot["camera"]["intrinsics"]["color"]
            if (
                not isinstance(depth, (np.ndarray, DepthSamples))
                or (isinstance(depth, np.ndarray) and depth.dtype != np.uint16)
                or depth.shape != (intrinsics["height"], intrinsics["width"])
            ):
                raise ValueError("depth must be uint16 and match color dimensions")
            if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
                raise ValueError("pixel is outside the snapshot image")
            z = int(depth.sample(u, v) if isinstance(depth, DepthSamples) else depth[v, u]) * scale
            if z <= 0:
                raise ValueError("pixel has invalid depth")
            # Validate the pinhole calibration even when distortion is present.
            point = back_project_pixel(u, v, z, intrinsics)
            model = intrinsics.get("model", "none")
            coeffs = np.asarray(intrinsics.get("coeffs", [0] * 5), dtype=float)
            if coeffs.shape != (5,) or not np.all(np.isfinite(coeffs)):
                raise ValueError("invalid distortion coefficients")
            if model not in ("none", "brown_conrady", "inverse_brown_conrady"):
                raise ValueError(f"unsupported distortion model {model!r}")
            if model == "none" and np.any(coeffs):
                raise ValueError("nonzero distortion with model none")
            if np.any(coeffs):
                xy = _undistort_pixel_xy(u, v, intrinsics, model, coeffs)
                point = np.array([xy[0] * z, xy[1] * z, z])
            if frame == "arm_base":
                point = transform_point(np.asarray(snapshot["calibration"]["T_arm_cam"]), point)
            return {
                "snapshot_id": snapshot_id,
                "pixel": [u, v],
                "frame": frame,
                "point": point.tolist(),
                "depth_m": float(z),
                "length_unit": "m",
                "timestamp_ns": snapshot["camera"]["depth_query"]["timestamp_ns"],
            }

    def pixels_to_points(self, target: dict) -> dict:
        """Project a bounded selection, keeping invalid depth local to each pixel."""
        if not isinstance(target, dict) or set(target) != {"snapshot_id", "pixels", "frame"}:
            raise ValueError("pixels_to_points requires snapshot_id, pixels and frame")
        pixels = target["pixels"]
        if (
            not isinstance(pixels, list)
            or not 1 <= len(pixels) <= 64
            or any(not isinstance(p, list) or len(p) != 2 or any(type(v) is not int for v in p) for p in pixels)
        ):
            raise ValueError("pixels requires 1 to 64 integer [u, v] pairs")
        samples = []
        with self._lock:
            for u, v in pixels:
                try:
                    samples.append(
                        self.pixel_to_point(
                            {"snapshot_id": target["snapshot_id"], "u": u, "v": v, "frame": target["frame"]}
                        )
                    )
                except ValueError as exc:
                    if str(exc) != "pixel has invalid depth":
                        raise
                    samples.append({"snapshot_id": target["snapshot_id"], "pixel": [u, v], "error": str(exc)})
        return {"snapshot_id": target["snapshot_id"], "samples": samples}

    def _expire_snapshots(self):
        now = time.monotonic()
        while self._snapshots and now - next(iter(self._snapshots.values()))[0] > self.CACHE_TTL_S:
            self._snapshots.popitem(last=False)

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
        read_snapshot = getattr(self.camera, "read_snapshot", None)
        frame = read_snapshot() if read_snapshot is not None else self.camera.read("frame")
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
                "depth_scale_m": intrinsics.get("depth_scale_m"),
                "invalid_value": 0,
                "data_base64": base64.b64encode(depth_bytes).decode("ascii"),
            }

        color_ts = images["color"]["timestamp_ns"]
        depth_ts = self._timestamp_ns(frame, "depth") if depth is not None else None
        color_depth_delta_ns = int(depth_ts) - int(color_ts) if color_ts is not None and depth_ts is not None else None
        camera_metadata = self.calibration.camera_metadata(self.camera_name)
        snapshot = {
            "snapshot_id": uuid.uuid4().hex,
            "capture_started_ns": started_ns,
            "captured_at_ns": captured_at_ns,
            "camera": {
                "component": self.camera.name,
                "name": self.camera_name,
                "depth_alignment": self.camera.depth_alignment,
                "intrinsics": intrinsics,
                "depth_query": {
                    "mode": "on_demand" if isinstance(depth, DepthSamples) else "image",
                    "timestamp_ns": depth_ts,
                }
                if depth is not None
                else None,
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
        self._expire_snapshots()
        # Cache only metadata and the depth source; do not duplicate encoded image payloads.
        metadata = copy.deepcopy(snapshot)
        for image in metadata["images"].values():
            image.pop("data_base64", None)
        self._snapshots[snapshot["snapshot_id"]] = (
            time.monotonic(),
            depth.copy() if isinstance(depth, np.ndarray) else depth,
            metadata,
        )
        while len(self._snapshots) > self.CACHE_SIZE:
            self._snapshots.popitem(last=False)
        return snapshot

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
