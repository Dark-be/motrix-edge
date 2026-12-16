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

"""WATER map-based navigation over its documented TCP API.

The API accepts a goal before motion completes. Keep that distinction explicit: a
successful socket write or an ``OK`` response never means that the robot arrived.
"""

from __future__ import annotations

import codecs
import json
import math
import socket
import threading
import time
import uuid
from collections.abc import Callable
from urllib.parse import urlencode

from robot.assembly import Component, Observation, Operation


class WaterProtocolError(RuntimeError):
    """The chassis did not confirm a complete, matching API response."""


class WaterApi:
    """One bounded request per connection; callback packets are ignored."""

    def __init__(self, host: str, port: int, *, timeout_s: float = 2.0):
        self.host, self.port, self.timeout_s = host, port, timeout_s

    def request(self, path: str, **params) -> dict:
        request_id = uuid.uuid4().hex
        query = urlencode({**params, "uuid": request_id})
        payload = f"{path}?{query}\n".encode("utf-8")
        deadline = time.monotonic() + self.timeout_s
        decoder = json.JSONDecoder()
        data = ""
        utf8 = codecs.getincrementaldecoder("utf-8")()
        with socket.create_connection((self.host, self.port), timeout=self.timeout_s) as sock:
            sock.sendall(payload)
            while time.monotonic() < deadline:
                sock.settimeout(max(0.001, deadline - time.monotonic()))
                try:
                    chunk = sock.recv(65536)
                except socket.timeout as exc:
                    raise WaterProtocolError(f"{path}: response timeout") from exc
                if not chunk:
                    break
                data += utf8.decode(chunk)
                while data.strip():
                    data = data.lstrip()
                    try:
                        packet, end = decoder.raw_decode(data)
                    except json.JSONDecodeError:
                        break
                    data = data[end:]
                    if not isinstance(packet, dict) or packet.get("type") != "response":
                        continue
                    if packet.get("command") != path or packet.get("uuid") != request_id:
                        continue
                    if packet.get("status") != "OK":
                        raise WaterProtocolError(f"{path}: {packet.get('error_message') or packet.get('status')}")
                    return packet
        raise WaterProtocolError(f"{path}: no matching response")


class WaterNavigation:
    """One active map goal, with an independent finite-duration cancellation guard."""

    ACTIVE = frozenset(("accepted", "running"))
    TERMINAL = frozenset(("succeeded", "failed", "canceled"))

    def __init__(
        self,
        api: WaterApi,
        *,
        clock: Callable[[], float] = time.monotonic,
    ):
        self.api = api
        self._clock = clock
        self._lock = threading.RLock()
        self._task: dict | None = None
        self._deadline = 0.0
        self._guard: threading.Thread | None = None

    def maps(self) -> dict:
        return self.api.request("/api/map/list").get("results", {})

    def current_map(self) -> dict:
        return self.api.request("/api/map/get_current_map").get("results", {})

    def state(self) -> dict:
        """A vendor map pose is not odometry; publish its provenance verbatim."""
        result = self.api.request("/api/robot_status").get("results", {})
        pose = result.get("current_pose")
        valid_pose = isinstance(pose, dict) and all(
            type(pose.get(key)) in (int, float) and math.isfinite(pose[key]) for key in ("x", "y", "theta")
        )
        return {
            "frame_id": "map",
            "pose": {key: pose[key] for key in ("x", "y", "theta")} if valid_pose else None,
            "valid": valid_pose,
            "pose_source": "water/current_pose",
            "source_timestamp_ns": None,
            "received_at_ns": time.time_ns(),
            "move_status": result.get("move_status"),
            "current_floor": result.get("current_floor"),
            "estop_state": result.get("estop_state"),
            "error_code": result.get("error_code"),
        }

    def start(self, *, map_id: str, floor: int, x: float, y: float, yaw: float, timeout_s: float) -> dict:
        if not isinstance(map_id, str) or not map_id.strip() or type(floor) is not int:
            raise ValueError("map_id and integer floor are required")
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, yaw, timeout_s)):
            raise ValueError("goal and timeout must be finite numbers")
        if not 0 < timeout_s <= 120 or not -math.pi <= yaw <= math.pi:
            raise ValueError("timeout must be in (0, 120] seconds and yaw in [-pi, pi]")
        with self._lock:
            if self._task is not None and self._task["state"] in self.ACTIVE | {"unconfirmed"}:
                raise RuntimeError("navigation already active")
            current = self.current_map()
            if current.get("map_name") != map_id or str(current.get("floor")) != str(floor) or not current.get("info"):
                raise ValueError("requested map and floor must be loaded")
            info = current["info"]
            required = ("origin_x", "origin_y", "resolution", "width", "height")
            if not isinstance(info, dict) or not all(
                type(info.get(key)) in (int, float) and math.isfinite(info[key]) for key in required
            ):
                raise ValueError("map bounds unavailable")
            if not info["resolution"] > 0 or not info["width"] > 0 or not info["height"] > 0:
                raise ValueError("invalid map bounds")
            if not (info["origin_x"] <= x < info["origin_x"] + info["width"] * info["resolution"]):
                raise ValueError("goal x outside current map")
            if not (info["origin_y"] <= y < info["origin_y"] + info["height"] * info["resolution"]):
                raise ValueError("goal y outside current map")
            status = self.state()
            if status["pose"] is None or status["estop_state"]:
                raise ValueError("map localization unavailable or chassis estopped")
            if status["move_status"] == "running" or str(status["current_floor"]) != str(floor):
                raise ValueError("chassis is busy or localized on another floor")
            try:
                response = self.api.request("/api/move", location=f"{x},{y},{yaw}")
            except (OSError, WaterProtocolError):
                # A lost reply does not prove that the chassis rejected the goal.
                self._task = {
                    "task_id": uuid.uuid4().hex,
                    "state": "unconfirmed",
                    "map_id": map_id,
                    "floor": floor,
                    "goal": {"x": x, "y": y, "yaw": yaw},
                    "reason": "move_reply_lost",
                    "updated_at_ns": time.time_ns(),
                }
                self._deadline = self._clock() + timeout_s
                self._launch_guard()
                self.cancel(reason="move_reply_lost")
                raise
            self._task = {
                "task_id": uuid.uuid4().hex,
                "vendor_task_id": response.get("task_id"),
                "state": "accepted",
                "map_id": map_id,
                "floor": floor,
                "goal": {"x": x, "y": y, "yaw": yaw},
                "reason": None,
                "updated_at_ns": time.time_ns(),
            }
            self._deadline = self._clock() + timeout_s
            self._launch_guard()
            return dict(self._task)

    def _launch_guard(self) -> None:
        task_id = self._task["task_id"]
        self._guard = threading.Thread(target=self._watch, args=(task_id,), daemon=True, name="water-navigation")
        self._guard.start()

    def status(self) -> dict:
        with self._lock:
            if self._task is None:
                return {"state": "idle"}
            if self._task["state"] in self.ACTIVE:
                try:
                    status = self.state()["move_status"]
                except (OSError, WaterProtocolError, ValueError, TypeError, AttributeError, UnicodeError):
                    status = None
                if status in ("running", "succeeded", "failed", "canceled"):
                    if self._task["state"] != status:
                        self._task["state"] = status
                        self._task["updated_at_ns"] = time.time_ns()
            return dict(self._task)

    def cancel(self, *, reason: str = "canceled") -> dict:
        with self._lock:
            if self._task is None or self._task["state"] in self.TERMINAL:
                return self.status()
            try:
                self.api.request("/api/move/cancel")
                self._task["state"] = "canceled"
            except (OSError, WaterProtocolError):
                self._task["state"] = "unconfirmed"
            self._task["reason"] = reason
            self._task["updated_at_ns"] = time.time_ns()
            return dict(self._task)

    def active(self) -> bool:
        with self._lock:
            return self._task is not None and self._task["state"] in self.ACTIVE | {"unconfirmed"}

    def _watch(self, task_id: str) -> None:
        while True:
            self.status()
            with self._lock:
                if self._task is None or self._task["task_id"] != task_id or self._task["state"] in self.TERMINAL:
                    return
                unconfirmed = self._task["state"] == "unconfirmed"
                remaining = self._deadline - self._clock()
            if unconfirmed:
                self.cancel(reason="retry_unconfirmed_cancel")
            if remaining <= 0:
                self.cancel(reason="deadline_expired")
                if not self.active():
                    return
            time.sleep(max(0.1, min(remaining, 0.5)))


class WaterBaseComponent(Component):
    """WATER navigation is a peer controller in a robot assembly."""

    KIND = "base"
    OPERATIONS = (
        Operation(
            "navigate_to_pose",
            task=True,
            cancellable=True,
            target_schema={
                "type": "object",
                "properties": {
                    "map_id": {"type": "string", "minLength": 1},
                    "floor": {"type": "integer"},
                    "x": {"type": "number"},
                    "y": {"type": "number"},
                    "yaw": {"type": "number", "minimum": -math.pi, "maximum": math.pi},
                    "timeout_s": {"type": "number", "exclusiveMinimum": 0, "maximum": 120},
                },
                "required": ["map_id", "floor", "x", "y", "yaw", "timeout_s"],
                "additionalProperties": False,
            },
        ),
    )
    OBSERVATIONS = (
        Observation("map_pose", frame_id="map"),
        Observation("maps"),
        Observation("current_map", frame_id="map"),
        Observation("navigation_task"),
    )

    def __init__(self, name: str, config: dict, *, navigation: WaterNavigation | None = None):
        if not isinstance(config, dict) or set(config) - {"driver", "host", "port", "timeout_s"}:
            raise ValueError(f"controller {name!r} has invalid WATER config")
        host = config.get("host")
        port = config.get("port")
        if not isinstance(host, str) or not host.strip() or type(port) is not int or not 0 < port < 65536:
            raise ValueError(f"controller {name!r} requires host and TCP port")
        timeout_s = config.get("timeout_s", 2.0)
        if type(timeout_s) not in (float, int) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError(f"controller {name!r} requires positive timeout_s")
        self.name = name
        self.navigation = navigation or WaterNavigation(WaterApi(host, port, timeout_s=float(timeout_s)))

    def connect(self) -> None:
        self.navigation.state()  # bounded vendor round trip; READY must not describe an unreachable chassis

    def disconnect(self) -> None:
        self.stop()

    def read(self, observation: str) -> dict:
        if observation == "map_pose":
            return self.navigation.state()
        if observation == "maps":
            return self.navigation.maps()
        if observation == "current_map":
            return self.navigation.current_map()
        if observation == "navigation_task":
            return self.navigation.status()
        raise ValueError(f"unknown observation {observation!r}")

    def execute(self, operation: str, target: dict) -> dict:
        if operation != "navigate_to_pose" or not isinstance(target, dict):
            raise ValueError("navigate_to_pose requires a goal mapping")
        return self.navigation.start(**target)

    def task_status(self, task_id: str) -> dict:
        status = self.navigation.status()
        if status.get("task_id") != task_id:
            raise ValueError(f"unknown navigation task {task_id!r}")
        return status

    def cancel(self, task_id: str) -> dict:
        self.task_status(task_id)
        return self.navigation.cancel(reason="requested")

    def stop(self) -> None:
        if self.navigation.active():
            self.navigation.cancel(reason="safe_stop")
