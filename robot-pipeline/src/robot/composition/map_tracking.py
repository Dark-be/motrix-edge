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

"""Map-anchored target tracking for the single RM mobile robot.

The target is stored in the WATER map frame. The arm consumes an ``arm_base`` point; this layer
converts between the two with the base map pose ``(x, y, theta)`` and a calibrated
``T_base_arm`` mounting transform.

The map pose is read by a background poller so the 30 Hz arm control loop never performs a
synchronous chassis API call. The tracker is intended for the current map; it checks the current
floor label, holds the last converted arm target on stale or invalid map poses, and exposes the
reason in ``map_tracking.status``. A map switch requires re-anchoring the target.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Mapping
from typing import Any

import numpy as np

from robot.sensor.sensor import Sensor

MAP_POSE_POLL_HZ = 10.0
MAP_POSE_MAX_AGE_S = 1.0


def map_pose_xytheta(state: Mapping[str, Any]) -> tuple[float, float, float]:
    """Validate a WATER map pose and return ``(x, y, theta)`` in metres/radians."""
    if not isinstance(state, Mapping):
        raise ValueError("map pose must be a mapping")
    frame_id = state.get("frame_id")
    if frame_id not in (None, "map"):
        raise ValueError(f"map pose frame_id must be 'map', got {frame_id!r}")
    if state.get("valid") is not True:
        raise ValueError("map localization is invalid")
    pose = state.get("pose")
    if not isinstance(pose, Mapping):
        raise ValueError("map pose is missing")
    values = (pose.get("x"), pose.get("y"), pose.get("theta"))
    if any(type(value) not in (int, float) or not math.isfinite(float(value)) for value in values):
        raise ValueError("map pose requires finite x, y and theta")
    return float(values[0]), float(values[1]), float(values[2])


def map_pose_floor(state: Mapping[str, Any] | None) -> str | None:
    """Return the normalized floor label from a map-pose state, if present."""
    if not isinstance(state, Mapping):
        return None
    floor = state.get("current_floor")
    if floor is None:
        return None
    return str(floor).strip()


def _base_arm_transform(value: Any) -> np.ndarray:
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape == (16,):
        matrix = matrix.reshape(4, 4)
    if (
        matrix.shape != (4, 4)
        or not np.all(np.isfinite(matrix))
        or not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6)
        or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-3)
        or not np.isclose(np.linalg.det(matrix[:3, :3]), 1.0, atol=1e-3)
    ):
        raise ValueError("T_base_arm must be a finite rigid 4x4 transform")
    return matrix.copy()


def _map_arm_transform(map_pose: Mapping[str, Any], base_arm_transform: np.ndarray) -> np.ndarray:
    x, y, theta = map_pose_xytheta(map_pose)
    c, s = math.cos(theta), math.sin(theta)
    map_base = np.array(
        [[c, -s, 0.0, x], [s, c, 0.0, y], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    return map_base @ base_arm_transform


def arm_point_to_map(point_arm: Any, map_pose: Mapping[str, Any], base_arm_transform: Any) -> np.ndarray:
    """Convert an ``arm_base`` point to the map frame using the arm mounting transform."""
    point = _point3(point_arm, "arm_base point")
    transform = _map_arm_transform(map_pose, _base_arm_transform(base_arm_transform))
    return transform[:3, :3] @ point + transform[:3, 3]


def map_point_to_arm(point_map: Any, map_pose: Mapping[str, Any], base_arm_transform: Any) -> np.ndarray:
    """Convert a map point to ``arm_base`` using the arm mounting transform."""
    point = _point3(point_map, "map point")
    transform = _map_arm_transform(map_pose, _base_arm_transform(base_arm_transform))
    return transform[:3, :3].T @ (point - transform[:3, 3])


class MapTargetTracker:
    """Feed a map target to the arm; the mount may be a matrix or a live-transform callback."""

    def __init__(
        self,
        *,
        read_map_pose: Callable[[], dict[str, Any]],
        set_arm_target: Callable[[np.ndarray | None], None],
        base_arm_transform: Any = None,
        poll_hz: float | None = MAP_POSE_POLL_HZ,
        max_age_s: float = MAP_POSE_MAX_AGE_S,
        clock: Callable[[], float] = time.monotonic,
    ):
        if not callable(read_map_pose) or not callable(set_arm_target):
            raise ValueError("map tracker requires read_map_pose and set_arm_target callbacks")
        if poll_hz is not None and (not math.isfinite(float(poll_hz)) or float(poll_hz) <= 0.0):
            raise ValueError("poll_hz must be positive and finite or None")
        if not math.isfinite(float(max_age_s)) or float(max_age_s) <= 0.0:
            raise ValueError("max_age_s must be positive and finite")
        self._read_map_pose = read_map_pose
        self._set_arm_target = set_arm_target
        self._read_mount = base_arm_transform if callable(base_arm_transform) else None
        self._base_arm_transform = (
            None if base_arm_transform is None or self._read_mount else _base_arm_transform(base_arm_transform)
        )
        self._poll_interval = None if poll_hz is None else 1.0 / float(poll_hz)
        self._max_age_s = float(max_age_s)
        self._clock = clock
        self._lock = threading.RLock()
        self._target_map: np.ndarray | None = None
        self._map_pose: dict[str, Any] | None = None
        self._map_pose_at: float | None = None
        self._last_pose_error: str | None = None
        self._anchor_floor: str | None = None
        self._last_target_arm: np.ndarray | None = None
        self._last_reason: str | None = None
        self._thread: threading.Thread | None = None
        self._stop_event: threading.Event | None = None
        self._wake_event: threading.Event | None = None

    def _mount_transform(self) -> np.ndarray:
        if self._read_mount is not None:
            return _base_arm_transform(self._read_mount())
        return self._base_arm_transform

    def refresh_pose(self) -> dict[str, Any]:
        """Read and validate one map pose synchronously, updating the cache."""
        state = self._read_map_pose()
        map_pose_xytheta(state)
        with self._lock:
            self._map_pose = state
            self._map_pose_at = self._clock()
            self._last_pose_error = None
        return state

    def execute(self, target: Any) -> dict[str, Any]:
        """Anchor or update a map target from a map or arm-base point."""
        if target is None:
            self.cancel(clear_arm=True)
            return {"state": "accepted"}
        if self._base_arm_transform is None and self._read_mount is None:
            raise RuntimeError("map tracking requires calibrated T_base_arm")
        frame, point = _parse_target(target)
        try:
            state = self.refresh_pose()
        except Exception as exc:  # noqa: BLE001 - report the chassis failure as an actionable rejection
            raise RuntimeError(f"map pose unavailable: {exc}") from exc
        if frame == "arm_base":
            point_map = arm_point_to_map(point, state, self._mount_transform())
            point_arm = point.copy()
        else:
            point_map = point.copy()
            point_arm = map_point_to_arm(point_map, state, self._mount_transform())
        with self._lock:
            self._target_map = point_map
            self._last_target_arm = point_arm
            self._anchor_floor = map_pose_floor(state)
            self._last_reason = None
        self._ensure_poller()
        try:
            self._set_arm_target(point_arm)
        except Exception:
            self.cancel(clear_arm=False)
            raise
        return {
            "state": "accepted",
            "frame": "map",
            "target_map": point_map.tolist(),
            "target_arm_base": point_arm.tolist(),
            "map_pose": state,
        }

    def tick(self) -> None:
        """Convert the stored map target with the latest cache and update the arm."""
        with self._lock:
            if self._target_map is None:
                return
            state, reason = self._pose_for_tracking_locked(self._clock())
            if state is None:
                self._last_reason = reason
                return
            target_map = self._target_map.copy()
        point_arm = map_point_to_arm(target_map, state, self._mount_transform())
        self._set_arm_target(point_arm)
        with self._lock:
            self._last_target_arm = point_arm
            self._last_reason = None

    def status(self) -> dict[str, Any]:
        """Return map-tracking state, converted target and cache freshness."""
        with self._lock:
            if self._target_map is None:
                return {
                    "enabled": False,
                    "frame": "map",
                    "target_map": None,
                    "target_arm_base": None,
                    "map_pose": None,
                    "map_pose_age_s": None,
                    "map_pose_valid": False,
                    "reason": "mount_transform_unconfigured"
                    if self._base_arm_transform is None and self._read_mount is None
                    else None,
                    "map_pose_error": None,
                }
            now = self._clock()
            _, reason = self._pose_for_tracking_locked(now)
            age = self._map_pose_age_locked(now)
            return {
                "enabled": True,
                "frame": "map",
                "target_map": self._target_map.tolist(),
                "target_arm_base": None if self._last_target_arm is None else self._last_target_arm.tolist(),
                "map_pose": None if self._map_pose is None else dict(self._map_pose),
                "map_pose_age_s": age,
                "map_pose_valid": reason is None,
                "reason": reason,
                "map_pose_error": self._last_pose_error,
            }

    def cancel(self, *, clear_arm: bool = True) -> None:
        """Clear the map target; optionally clear the inner arm tracking target too."""
        with self._lock:
            was_active = self._target_map is not None
            self._target_map = None
            self._last_target_arm = None
            self._anchor_floor = None
            self._last_reason = None
            self._map_pose = None
            self._map_pose_at = None
            self._last_pose_error = None
        if clear_arm and was_active:
            self._set_arm_target(None)

    def close(self) -> None:
        """Stop the background poller and clear the tracked target."""
        self._stop_poller()
        self.cancel(clear_arm=False)

    def _ensure_poller(self) -> None:
        if self._poll_interval is None:
            return
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                if self._wake_event is not None:
                    self._wake_event.set()
                return
            stop_event = threading.Event()
            wake_event = threading.Event()
            thread = threading.Thread(
                target=self._poll_loop,
                args=(stop_event, wake_event),
                name="single-rm-map-pose",
                daemon=True,
            )
            self._stop_event = stop_event
            self._wake_event = wake_event
            self._thread = thread
        thread.start()
        wake_event.set()

    def _stop_poller(self) -> None:
        with self._lock:
            thread = self._thread
            stop_event = self._stop_event
            wake_event = self._wake_event
            self._thread = None
            self._stop_event = None
            self._wake_event = None
        if stop_event is not None:
            stop_event.set()
        if wake_event is not None:
            wake_event.set()
        if thread is not None:
            thread.join(timeout=0.5)

    def _poll_loop(self, stop_event: threading.Event, wake_event: threading.Event) -> None:
        while not stop_event.is_set():
            with self._lock:
                active = self._target_map is not None
            if not active:
                wake_event.wait(0.5)
                wake_event.clear()
                continue
            try:
                state = self._read_map_pose()
                if stop_event.is_set():
                    break
                map_pose_xytheta(state)
            except Exception as exc:  # noqa: BLE001 - chassis failures must stay visible without killing the poller
                if stop_event.is_set():
                    break
                with self._lock:
                    self._last_pose_error = str(exc)
            else:
                with self._lock:
                    self._map_pose = state
                    self._map_pose_at = self._clock()
                    self._last_pose_error = None
            if stop_event.wait(self._poll_interval or 0.1):
                break

    def _pose_for_tracking_locked(self, now: float) -> tuple[dict[str, Any] | None, str | None]:
        if self._map_pose is None:
            return None, "map_pose_unavailable"
        age = self._map_pose_age_locked(now)
        if age is None or age > self._max_age_s:
            return None, "map_pose_stale"
        try:
            map_pose_xytheta(self._map_pose)
        except ValueError:
            return None, "map_pose_invalid"
        floor = map_pose_floor(self._map_pose)
        if self._anchor_floor is not None and floor != self._anchor_floor:
            return None, "floor_changed"
        return self._map_pose, None

    def _map_pose_age_locked(self, now: float) -> float | None:
        if self._map_pose_at is None:
            return None
        return max(0.0, float(now - self._map_pose_at))


class MapTrackingSensor(Sensor):
    """Computed read-only status for the robot-level map target tracker."""

    KIND = "tracking"
    OBSERVATIONS = ("status",)

    def __init__(self, name: str, tracker: MapTargetTracker):
        super().__init__(name)
        self.tracker = tracker

    def connect(self) -> None:
        return None

    def disconnect(self) -> None:
        return None

    def read(self, observation: str) -> Any:
        if observation != "status":
            raise ValueError(f"unknown tracking observation {observation!r}")
        return self.tracker.status()


def _parse_target(target: Any) -> tuple[str, np.ndarray]:
    if not isinstance(target, Mapping):
        raise ValueError("track_map_target requires a mapping with frame and point")
    if set(target) != {"frame", "point"}:
        raise ValueError("track_map_target requires exactly frame and point")
    frame = target.get("frame")
    if frame not in {"map", "arm_base"}:
        raise ValueError("track_map_target frame must be 'map' or 'arm_base'")
    return str(frame), _point3(target.get("point"), "track_map_target point")


def _point3(value: Any, label: str) -> np.ndarray:
    try:
        point = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} requires three finite values") from exc
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError(f"{label} requires three finite values")
    return point.copy()
