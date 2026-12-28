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

"""Closed-loop relative motion for the WATER chassis.

The chassis has no lateral drive; ``forward_m``, ``left_m`` and ``turn_rad`` define a
final relative pose and the controller realizes it with align, straight travel and final
rotation phases. Every motion uses ``/api/joy_control`` refreshed at 10 Hz and always ends
with an explicit zero-velocity command.
"""

from __future__ import annotations

import copy
import math
import socket
import threading
import time
from collections.abc import Callable, Mapping
from typing import Any

from robot.controller.water.navigation import WaterProtocolError, chassis_estopped

_DEFAULT_CONFIG: dict[str, float] = {
    "max_linear_speed_mps": 0.12,
    "max_angular_speed_rad_s": 0.5,
    "position_tolerance_m": 0.03,
    "heading_tolerance_rad": 0.05,
    "timeout_s": 20.0,
    "stall_timeout_s": 2.5,
    "max_translation_m": 1.0,
    "max_turn_rad": math.pi,
}
_TARGET_KEYS = frozenset(("forward_m", "left_m", "turn_rad", "timeout_s"))
_MAX_REQUEST_TIMEOUT_S = 60.0
_CONTROL_PERIOD_S = 0.1
_MIN_LINEAR_SPEED_MPS = 0.05
_KP_LINEAR = 0.8
_KP_ANGULAR = 1.5
_STALL_MIN_TRANSLATION_M = 0.01
_STALL_MIN_ROTATION_RAD = 0.03
_CONTROL_POSITION_TOLERANCE_M = 0.01
_CONTROL_HEADING_TOLERANCE_RAD = 0.01
_SETTLE_S = 0.2
_STABLE_POSITION_M = 0.002
_STABLE_HEADING_RAD = 0.005
_MAX_ROUTE_DEVIATION_M = 0.10


def _finite_number(value: Any, label: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def _bounded_speed(value: Any, label: str, limit: float) -> float:
    number = _finite_number(value, label)
    return max(-limit, min(limit, number))


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _state_pose(state: Any) -> tuple[float, float, float]:
    if not isinstance(state, Mapping) or state.get("valid") is not True:
        raise ValueError("map pose is unavailable")
    pose = state.get("pose")
    if not isinstance(pose, Mapping):
        raise ValueError("map pose is missing")
    values = [_finite_number(pose.get(key), f"map pose {key}") for key in ("x", "y", "theta")]
    return values[0], values[1], values[2]


def _relative_target(start_pose: tuple[float, float, float], delta: Mapping[str, float]) -> tuple[float, float, float]:
    x, y, theta = start_pose
    forward, left, turn = delta["forward_m"], delta["left_m"], delta["turn_rad"]
    c, s = math.cos(theta), math.sin(theta)
    return (
        x + c * forward - s * left,
        y + s * forward + c * left,
        _wrap_angle(theta + turn),
    )


def _plan_maneuver(current_pose: tuple[float, float, float], target_pose: tuple[float, float, float]) -> dict[str, Any]:
    """Choose forward or reverse travel to minimize the total heading rotation."""
    x, y, theta = current_pose
    dx, dy = target_pose[0] - x, target_pose[1] - y
    if math.hypot(dx, dy) <= 1e-9:
        return {"reverse": False, "drive_heading": theta}
    forward = math.cos(theta) * dx + math.sin(theta) * dy
    left = -math.sin(theta) * dx + math.cos(theta) * dy
    alpha = math.atan2(left, forward)
    final_turn = _wrap_angle(target_pose[2] - theta)
    forward_cost = abs(_wrap_angle(alpha)) + abs(_wrap_angle(final_turn - alpha))
    reverse_cost = abs(_wrap_angle(alpha + math.pi)) + abs(_wrap_angle(final_turn - alpha - math.pi))
    reverse = reverse_cost + 1e-9 < forward_cost
    drive_heading = _wrap_angle(theta + alpha + (math.pi if reverse else 0.0))
    return {"reverse": reverse, "drive_heading": drive_heading}


def _validate_config(config: Mapping[str, Any] | None) -> dict[str, float]:
    if config is None:
        config = {}
    if not isinstance(config, Mapping):
        raise ValueError("move_delta config must be a mapping")
    unknown = set(config) - set(_DEFAULT_CONFIG)
    if unknown:
        raise ValueError(f"move_delta config has unknown keys: {', '.join(sorted(unknown))}")
    values = dict(_DEFAULT_CONFIG)
    for key, value in config.items():
        values[key] = _finite_number(value, f"move_delta.{key}")
    if not 0 < values["max_linear_speed_mps"] <= WaterJoyChannel.LINEAR_LIMIT_MPS:
        raise ValueError("move_delta.max_linear_speed_mps must be in (0, 0.5]")
    if not 0 < values["max_angular_speed_rad_s"] <= WaterJoyChannel.ANGULAR_LIMIT_RAD_S:
        raise ValueError("move_delta.max_angular_speed_rad_s must be in (0, 1.0]")
    if not 0 < values["position_tolerance_m"] < values["max_translation_m"]:
        raise ValueError("move_delta.position_tolerance_m must be positive and smaller than max_translation_m")
    if not 0 < values["heading_tolerance_rad"] <= math.pi:
        raise ValueError("move_delta.heading_tolerance_rad must be in (0, pi]")
    if not 0 < values["timeout_s"] <= _MAX_REQUEST_TIMEOUT_S:
        raise ValueError("move_delta.timeout_s must be in (0, 60]")
    if not 0 < values["stall_timeout_s"]:
        raise ValueError("move_delta.stall_timeout_s must be positive")
    if not 0 < values["max_translation_m"]:
        raise ValueError("move_delta.max_translation_m must be positive")
    if not 0 < values["max_turn_rad"] <= math.pi:
        raise ValueError("move_delta.max_turn_rad must be in (0, pi]")
    return values


class WaterJoyChannel:
    """Persistent write-only socket for ``/api/joy_control`` velocity stream commands."""

    LINEAR_LIMIT_MPS = 0.5
    ANGULAR_LIMIT_RAD_S = 1.0

    def __init__(
        self,
        host: str,
        port: int,
        *,
        connect_timeout_s: float = 1.0,
        send_timeout_s: float = 0.5,
    ):
        if not isinstance(host, str) or not host.strip() or type(port) is not int or not 0 < port < 65536:
            raise ValueError("WATER joy channel requires host and TCP port")
        if not 0 < _finite_number(connect_timeout_s, "connect_timeout_s") <= 10.0:
            raise ValueError("connect_timeout_s must be in (0, 10]")
        if not 0 < _finite_number(send_timeout_s, "send_timeout_s") <= 5.0:
            raise ValueError("send_timeout_s must be in (0, 5]")
        self.host = host
        self.port = port
        self.connect_timeout_s = float(connect_timeout_s)
        self.send_timeout_s = float(send_timeout_s)
        self._lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._last_error: str | None = None

    @property
    def last_error(self) -> str | None:
        return self._last_error

    def _open_locked(self) -> socket.socket:
        sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout_s)
        sock.settimeout(self.send_timeout_s)
        self._sock = sock
        return sock

    def _drain_locked(self, sock: socket.socket) -> None:
        """Discard bounded vendor replies so a long-lived stream socket cannot fill the receive buffer."""
        sock.setblocking(False)
        try:
            for _ in range(64):
                try:
                    chunk = sock.recv(4096)
                except BlockingIOError:
                    return
                if not chunk:
                    raise ConnectionError("joy socket closed by peer")
        finally:
            sock.setblocking(True)
            sock.settimeout(self.send_timeout_s)

    def _close_locked(self) -> None:
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def send(self, *, linear_velocity: float, angular_velocity: float) -> None:
        linear = _bounded_speed(linear_velocity, "linear_velocity", self.LINEAR_LIMIT_MPS)
        angular = _bounded_speed(angular_velocity, "angular_velocity", self.ANGULAR_LIMIT_RAD_S)
        payload = f"/api/joy_control?angular_velocity={angular}&linear_velocity={linear}\n".encode("utf-8")
        with self._lock:
            last_error: OSError | None = None
            for _ in range(2):
                try:
                    sock = self._sock if self._sock is not None else self._open_locked()
                    self._drain_locked(sock)
                    sock.sendall(payload)
                    self._last_error = None
                    return
                except OSError as exc:
                    last_error = exc
                    self._close_locked()
            if last_error is None:
                last_error = OSError("joy command send failed")
            self._last_error = str(last_error)
            raise WaterProtocolError(f"/api/joy_control: {last_error}") from last_error

    def zero(self) -> bool:
        try:
            self.send(linear_velocity=0.0, angular_velocity=0.0)
            return True
        except (OSError, WaterProtocolError, ValueError):
            return False

    def close(self) -> None:
        with self._lock:
            if self._sock is not None:
                try:
                    self._sock.sendall(b"/api/joy_control?angular_velocity=0.0&linear_velocity=0.0\n")
                except OSError:
                    pass
            self._close_locked()


class WaterMoveDelta:
    """Closed-loop relative move executed in a background control thread."""

    ACTIVE = frozenset(("accepted", "running"))
    TERMINAL = frozenset(("succeeded", "failed", "canceled"))

    def __init__(
        self,
        read_state: Callable[[], dict[str, Any]],
        joy: WaterJoyChannel,
        *,
        config: Mapping[str, Any] | None = None,
        clock: Callable[[], float] = time.monotonic,
        background: bool = True,
    ):
        if not callable(read_state):
            raise ValueError("move_delta requires a state reader")
        self._read_state = read_state
        self._joy = joy
        self._config = _validate_config(config)
        self._clock = clock
        self._background = bool(background)
        self._lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._task: dict[str, Any] | None = None
        self._deadline = 0.0
        self._cancel_event: threading.Event | None = None
        self._thread: threading.Thread | None = None
        self._joy_used = False
        self._last_command_error: str | None = None
        self._progress_stage: str | None = None
        self._progress_pose: tuple[float, float, float] | None = None
        self._progress_at = 0.0
        self._settled_since: float | None = None
        self._settle_anchor: tuple[float, float, float] | None = None

    @property
    def motion_limits(self) -> dict[str, float]:
        """Expose the same displacement bounds used to validate commands."""
        return {key: self._config[key] for key in ("max_translation_m", "max_turn_rad")}

    def start(self, target: Any) -> dict[str, str]:
        delta, timeout_s = self._parse_target(target)
        with self._lock:
            if self.active():
                raise RuntimeError("move_delta already active")
        try:
            state = self._read_state()
        except (OSError, WaterProtocolError, ValueError, TypeError, AttributeError, UnicodeError) as exc:
            raise RuntimeError(f"chassis status unavailable: {exc}") from exc
        if not isinstance(state, Mapping):
            raise ValueError("map pose is unavailable")
        if chassis_estopped(state):
            raise ValueError("chassis estopped")
        if state.get("move_status") == "running":
            raise ValueError("chassis is busy")
        start_pose = _state_pose(state)
        target_pose = _relative_target(start_pose, delta)
        maneuver = _plan_maneuver(start_pose, target_pose)
        phase = "align" if _distance(start_pose, target_pose) > self._control_position_tolerance else "rotate"
        now = self._clock()
        task = {
            "state": "accepted",
            "delta": dict(delta),
            "start_pose": _pose_dict(start_pose),
            "start_floor": state.get("current_floor"),
            "target_pose": _pose_dict(target_pose),
            "pose": _pose_dict(start_pose),
            "phase": phase,
            "maneuver": maneuver,
            "final_error": None,
            "settled_s": 0.0,
            "reason": None,
            "updated_at_ns": time.time_ns(),
        }
        with self._lock:
            if self.active():
                raise RuntimeError("move_delta already active")
            self._task = task
            self._deadline = now + timeout_s
            self._cancel_event = threading.Event()
            self._last_command_error = None
            self._progress_stage = None
            self._progress_pose = None
            self._progress_at = 0.0
            self._settled_since = None
            self._settle_anchor = None
            if self._background:
                thread = threading.Thread(
                    target=self._loop,
                    args=(task, self._cancel_event),
                    name="water-move-delta",
                    daemon=True,
                )
                self._thread = thread
            else:
                thread = None
                self._thread = None
        if thread is not None:
            thread.start()
        return {"state": "accepted"}

    def step(self, now: float | None = None) -> bool:
        """Advance one control iteration; return False when the task is no longer active."""
        with self._lock:
            task = self._task
            cancel_event = self._cancel_event
        return self._step_task(task, cancel_event, now)

    def _step_task(
        self,
        task: dict[str, Any] | None,
        cancel_event: threading.Event | None,
        now: float | None,
    ) -> bool:
        with self._lock:
            if task is None or task is not self._task or task["state"] not in self.ACTIVE:
                return False
            deadline = self._deadline
        if cancel_event is not None and cancel_event.is_set():
            return False
        current = self._clock() if now is None else float(now)
        if current >= deadline:
            self._finish(task, "failed", reason="timeout")
            return False
        try:
            state = self._read_state()
        except (OSError, WaterProtocolError, ValueError, TypeError, AttributeError, UnicodeError) as exc:
            self._finish(task, "failed", reason="map_pose_unavailable", detail=str(exc))
            return False
        if chassis_estopped(state):
            self._finish(task, "failed", reason="estopped")
            return False
        start_floor = task.get("start_floor")
        current_floor = state.get("current_floor")
        if start_floor is not None and current_floor is not None and str(current_floor) != str(start_floor):
            self._finish(task, "failed", reason="floor_changed")
            return False
        try:
            pose = _state_pose(state)
        except ValueError as exc:
            self._finish(task, "failed", reason="map_pose_unavailable", detail=str(exc))
            return False
        current = self._clock() if now is None else float(now)
        if current >= deadline:
            self._finish(task, "failed", reason="timeout")
            return False
        with self._lock:
            if task is not self._task or task["state"] not in self.ACTIVE:
                return False
            if cancel_event is not None and cancel_event.is_set():
                return False
            task["state"] = "running"
            task["pose"] = _pose_dict(pose)
            task["updated_at_ns"] = time.time_ns()
            phase = task["phase"]
            target = task["target_pose"]
            maneuver = task["maneuver"]
            start = task["start_pose"]

        if _route_deviation(pose, start, target) > _MAX_ROUTE_DEVIATION_M:
            self._finish(task, "failed", reason="off_route")
            return False

        if phase == "settle":
            return self._settle(task, cancel_event, current, pose, target)
        plan = self._command_for(phase, pose, target, maneuver)
        if plan["finish"] is not None:
            self._finish(
                task,
                plan["finish"],
                reason=plan["reason"],
                final_error=plan["final_error"],
            )
            return False
        if plan["next_phase"] is not None:
            with self._lock:
                if task is not self._task or task["state"] not in self.ACTIVE:
                    return False
                task["phase"] = plan["next_phase"]
                if plan["maneuver"] is not None:
                    task["maneuver"] = plan["maneuver"]
                task["updated_at_ns"] = time.time_ns()
            self._reset_progress()
            if plan["linear"] != 0.0 or plan["angular"] != 0.0:
                if not self._send(task, cancel_event, plan["linear"], plan["angular"]):
                    return False
                if plan["progress_mode"] is not None:
                    if self._update_progress(task, current, pose, plan["progress_mode"]):
                        self._finish(task, "failed", reason="stalled")
                        return False
                return True
            return self._send(task, cancel_event, 0.0, 0.0)

        if not self._send(task, cancel_event, plan["linear"], plan["angular"]):
            return False
        if plan["progress_mode"] is not None:
            if self._update_progress(task, current, pose, plan["progress_mode"]):
                self._finish(task, "failed", reason="stalled")
                return False
        return True

    def status(self) -> dict[str, Any]:
        with self._lock:
            if self._task is None:
                return {"state": "idle"}
            result = copy.deepcopy(self._task)
            if self._last_command_error is not None:
                result["command_error"] = self._last_command_error
            return result

    def active(self) -> bool:
        with self._lock:
            return self._task is not None and self._task["state"] in self.ACTIVE

    def cancel(self, *, reason: str = "canceled") -> dict[str, Any]:
        with self._command_lock:
            with self._lock:
                task = self._task
                cancel_event = self._cancel_event
                was_active = task is not None and task["state"] in self.ACTIVE
                if was_active:
                    task["state"] = "canceled"
                    task["reason"] = reason
                    task["updated_at_ns"] = time.time_ns()
            if cancel_event is not None:
                cancel_event.set()
            if was_active:
                self._send_zero_locked()
        return self.status()

    def stop(self) -> None:
        self.cancel(reason="safe_stop")

    def close(self) -> None:
        self.cancel(reason="disconnect")
        close = getattr(self._joy, "close", None)
        if callable(close):
            close()

    def _command_for(
        self,
        phase: str,
        pose: tuple[float, float, float],
        target: Mapping[str, float],
        maneuver: Mapping[str, Any],
    ) -> dict[str, Any]:
        x, y, theta = pose
        dx, dy = target["x"] - x, target["y"] - y
        position_error = math.hypot(dx, dy)
        heading_to_target = _wrap_angle(target["theta"] - theta)
        position_tolerance = self._control_position_tolerance
        heading_tolerance = self._control_heading_tolerance
        result: dict[str, Any] = {
            "linear": 0.0,
            "angular": 0.0,
            "progress_mode": None,
            "next_phase": None,
            "finish": None,
            "reason": None,
            "final_error": None,
            "maneuver": None,
        }

        if phase == "align":
            if position_error <= position_tolerance:
                result["next_phase"] = "rotate"
                return result
            heading_error = _wrap_angle(maneuver["drive_heading"] - theta)
            if abs(heading_error) > heading_tolerance:
                result["angular"] = self._angular_command(heading_error)
                result["progress_mode"] = "rotate"
                return result
            result["next_phase"] = "translate"
        elif phase == "translate":
            if position_error <= position_tolerance:
                result["next_phase"] = "rotate"
                return result
        elif phase == "rotate":
            if abs(heading_to_target) <= heading_tolerance:
                if position_error <= position_tolerance:
                    result["next_phase"] = "settle"
                else:
                    result["next_phase"] = "align"
                    result["maneuver"] = _plan_maneuver(pose, (target["x"], target["y"], target["theta"]))
                return result
            result["angular"] = self._angular_command(heading_to_target)
            result["progress_mode"] = "rotate"
            return result
        else:
            result["finish"] = "failed"
            result["reason"] = "invalid_phase"
            return result

        # Align has reached its target heading, or the task is already translating.
        line_heading = math.atan2(dy, dx)
        desired_heading = _wrap_angle(line_heading + (math.pi if maneuver["reverse"] else 0.0))
        heading_error = _wrap_angle(desired_heading - theta)
        result["angular"] = self._angular_command(heading_error)
        if abs(heading_error) <= math.pi / 3:
            magnitude = max(
                min(_MIN_LINEAR_SPEED_MPS, self._config["max_linear_speed_mps"]),
                min(self._config["max_linear_speed_mps"], _KP_LINEAR * position_error),
            )
            if abs(heading_error) > math.pi / 6:
                magnitude *= 0.3
            result["linear"] = -magnitude if maneuver["reverse"] else magnitude
            result["progress_mode"] = "translate" if abs(heading_error) <= math.pi / 6 else "rotate"
        else:
            result["progress_mode"] = "rotate"
        return result

    @property
    def _control_position_tolerance(self) -> float:
        return min(_CONTROL_POSITION_TOLERANCE_M, self._config["position_tolerance_m"] / 2)

    @property
    def _control_heading_tolerance(self) -> float:
        return min(_CONTROL_HEADING_TOLERANCE_RAD, self._config["heading_tolerance_rad"] / 2)

    def _settle(
        self,
        task: dict[str, Any],
        cancel_event: threading.Event | None,
        now: float,
        pose: tuple[float, float, float],
        target: Mapping[str, float],
    ) -> bool:
        position_error = math.hypot(target["x"] - pose[0], target["y"] - pose[1])
        heading_error = abs(_wrap_angle(target["theta"] - pose[2]))
        if (
            position_error > self._config["position_tolerance_m"]
            or heading_error > self._config["heading_tolerance_rad"]
        ):
            with self._lock:
                task["phase"] = "align" if position_error > self._config["position_tolerance_m"] else "rotate"
                task["settled_s"] = 0.0
                self._settled_since = self._settle_anchor = None
            return self._send(task, cancel_event, 0.0, 0.0)
        anchor = self._settle_anchor
        if (
            anchor is None
            or math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) > _STABLE_POSITION_M
            or abs(_wrap_angle(pose[2] - anchor[2])) > _STABLE_HEADING_RAD
        ):
            self._settle_anchor = pose
            self._settled_since = now
        settled_s = max(0.0, now - self._settled_since)
        with self._lock:
            task["settled_s"] = settled_s
        if settled_s >= _SETTLE_S:
            self._finish(
                task,
                "succeeded",
                final_error={"position_m": position_error, "heading_rad": heading_error},
            )
            return False
        return self._send(task, cancel_event, 0.0, 0.0)

    def _angular_command(self, error: float) -> float:
        magnitude = _KP_ANGULAR * abs(error)
        magnitude = min(self._config["max_angular_speed_rad_s"], magnitude)
        return math.copysign(magnitude, error)

    def _send(
        self,
        task: dict[str, Any],
        cancel_event: threading.Event | None,
        linear: float,
        angular: float,
    ) -> bool:
        failure: Exception | None = None
        with self._command_lock:
            with self._lock:
                if task is not self._task or task["state"] not in self.ACTIVE:
                    return False
                if cancel_event is not None and cancel_event.is_set():
                    return False
            self._joy_used = True
            try:
                self._joy.send(linear_velocity=linear, angular_velocity=angular)
            except (OSError, WaterProtocolError, ValueError) as exc:
                failure = exc
                self._last_command_error = str(exc)
            else:
                self._last_command_error = None
                return True
        self._finish(task, "failed", reason="chassis_command_failed", detail=str(failure))
        return False

    def _finish(
        self,
        task: dict[str, Any],
        state: str,
        *,
        reason: str | None = None,
        final_error: Mapping[str, Any] | None = None,
        detail: str | None = None,
    ) -> None:
        with self._command_lock:
            with self._lock:
                if task is not self._task or task["state"] in self.TERMINAL:
                    return
                task["state"] = state
                task["reason"] = reason
                if final_error is not None:
                    task["final_error"] = dict(final_error)
                if detail is not None:
                    task["detail"] = detail
                task["updated_at_ns"] = time.time_ns()
                cancel_event = self._cancel_event
            if cancel_event is not None:
                cancel_event.set()
            self._send_zero_locked()

    def _send_zero_locked(self) -> None:
        self._joy_used = True
        try:
            self._joy.send(linear_velocity=0.0, angular_velocity=0.0)
        except (OSError, WaterProtocolError, ValueError) as exc:
            self._last_command_error = str(exc)

    def _update_progress(
        self,
        task: dict[str, Any],
        now: float,
        pose: tuple[float, float, float],
        mode: str,
    ) -> bool:
        with self._lock:
            if task is not self._task:
                return False
            if self._progress_stage != mode or self._progress_pose is None:
                self._progress_stage = mode
                self._progress_pose = pose
                self._progress_at = now
                return False
            anchor = self._progress_pose
            if mode == "translate":
                progressed = math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) >= _STALL_MIN_TRANSLATION_M
            else:
                progressed = abs(_wrap_angle(pose[2] - anchor[2])) >= _STALL_MIN_ROTATION_RAD
            if progressed:
                self._progress_pose = pose
                self._progress_at = now
                return False
            return now - self._progress_at >= self._config["stall_timeout_s"]

    def _reset_progress(self) -> None:
        with self._lock:
            self._progress_stage = None
            self._progress_pose = None
            self._progress_at = 0.0

    def _loop(self, task: dict[str, Any], cancel_event: threading.Event) -> None:
        try:
            while not cancel_event.is_set():
                started = self._clock()
                if not self._step_task(task, cancel_event, None):
                    return
                elapsed = max(0.0, self._clock() - started)
                if cancel_event.wait(max(0.0, _CONTROL_PERIOD_S - elapsed)):
                    return
        except Exception as exc:  # noqa: BLE001 - any control-thread failure must stop the chassis
            self._finish(task, "failed", reason="control_error", detail=str(exc))
        finally:
            with self._lock:
                active = task is self._task and task["state"] in self.ACTIVE
            if active:
                self._finish(task, "failed", reason="control_loop_exit")

    def _parse_target(self, target: Any) -> tuple[dict[str, float], float]:
        if not isinstance(target, Mapping):
            raise ValueError("move_delta requires a mapping")
        unknown = set(target) - _TARGET_KEYS
        if unknown:
            raise ValueError(f"move_delta has unknown keys: {', '.join(sorted(unknown))}")
        delta = {
            "forward_m": _finite_number(target.get("forward_m", 0.0), "move_delta.forward_m"),
            "left_m": _finite_number(target.get("left_m", 0.0), "move_delta.left_m"),
            "turn_rad": _finite_number(target.get("turn_rad", 0.0), "move_delta.turn_rad"),
        }
        timeout_s = _finite_number(target.get("timeout_s", self._config["timeout_s"]), "move_delta.timeout_s")
        if math.hypot(delta["forward_m"], delta["left_m"]) > self._config["max_translation_m"]:
            raise ValueError(f"move_delta translation exceeds {self._config['max_translation_m']} m")
        if abs(delta["turn_rad"]) > self._config["max_turn_rad"]:
            raise ValueError(f"move_delta turn exceeds {self._config['max_turn_rad']} rad")
        if not 0 < timeout_s <= _MAX_REQUEST_TIMEOUT_S:
            raise ValueError("move_delta.timeout_s must be in (0, 60]")
        if abs(delta["forward_m"]) < 1e-9 and abs(delta["left_m"]) < 1e-9 and abs(delta["turn_rad"]) < 1e-9:
            raise ValueError("move_delta requires a nonzero delta")
        return delta, timeout_s


def _distance(start: tuple[float, float, float], target: tuple[float, float, float]) -> float:
    return math.hypot(target[0] - start[0], target[1] - start[1])


def _route_deviation(
    pose: tuple[float, float, float], start: Mapping[str, float], target: Mapping[str, float]
) -> float:
    dx, dy = target["x"] - start["x"], target["y"] - start["y"]
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return math.hypot(pose[0] - start["x"], pose[1] - start["y"])
    progress = max(0.0, min(1.0, ((pose[0] - start["x"]) * dx + (pose[1] - start["y"]) * dy) / length_squared))
    return math.hypot(pose[0] - start["x"] - progress * dx, pose[1] - start["y"] - progress * dy)


def _pose_dict(pose: tuple[float, float, float]) -> dict[str, float]:
    return {"x": pose[0], "y": pose[1], "theta": pose[2]}
