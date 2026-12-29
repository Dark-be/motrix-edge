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

"""Offline checks for WATER relative motion over /api/joy_control."""

import math
import threading

import pytest
from robot.controller.water.delta import WaterJoyChannel, WaterMoveDelta
from robot.controller.water_base_controller import WaterBaseController


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class SimChassis:
    def __init__(self, *, integrate: bool = True):
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.estop_state = False
        self.soft_estop_state = False
        self.hard_estop_state = False
        self.valid = True
        self.move_status = "idle"
        self.current_floor = 1
        self.integrate = integrate
        self.commands: list[tuple[float, float]] = []

    def state(self) -> dict:
        return {
            "frame_id": "map",
            "pose": {"x": self.x, "y": self.y, "theta": self.theta} if self.valid else None,
            "valid": self.valid,
            "move_status": self.move_status,
            "current_floor": self.current_floor,
            "estop_state": self.estop_state,
            "soft_estop_state": self.soft_estop_state,
            "hard_estop_state": self.hard_estop_state,
        }

    def send(self, *, linear_velocity: float, angular_velocity: float) -> None:
        self.commands.append((linear_velocity, angular_velocity))
        if self.integrate:
            c, s = math.cos(self.theta), math.sin(self.theta)
            self.x += c * linear_velocity * 0.1
            self.y += s * linear_velocity * 0.1
            self.theta = _wrap(self.theta + angular_velocity * 0.1)


class SimJoy:
    def __init__(self, chassis: SimChassis):
        self.chassis = chassis
        self.closed = False

    def send(self, *, linear_velocity: float, angular_velocity: float) -> None:
        self.chassis.send(linear_velocity=linear_velocity, angular_velocity=angular_velocity)

    def close(self) -> None:
        self.send(linear_velocity=0.0, angular_velocity=0.0)
        self.closed = True


def _mover(
    chassis: SimChassis,
    *,
    config: dict | None = None,
    clock=None,
    background: bool = False,
) -> tuple[WaterMoveDelta, SimJoy, list[float]]:
    joy = SimJoy(chassis)
    now = [0.0]
    mover = WaterMoveDelta(
        chassis.state,
        joy,
        config=config,
        clock=(lambda: now[0]) if clock is None else clock,
        background=background,
    )
    return mover, joy, now


def _run_until_terminal(mover: WaterMoveDelta, now: list[float], *, max_steps: int = 400) -> int:
    steps = 0
    while mover.step(now[0]):
        now[0] += 0.1
        steps += 1
        assert steps < max_steps, "move_delta did not terminate"
    return steps


@pytest.mark.parametrize(
    ("delta", "expected"),
    [
        ({"forward_m": 0.10}, (0.10, 0.0, 0.0)),
        ({"forward_m": -0.10}, (-0.10, 0.0, 0.0)),
        ({"turn_rad": math.pi / 2}, (0.0, 0.0, math.pi / 2)),
        ({"left_m": 0.10}, (0.0, 0.10, 0.0)),
        ({"forward_m": 0.08, "left_m": 0.06, "turn_rad": math.pi / 6}, (0.08, 0.06, math.pi / 6)),
    ],
)
def test_move_delta_reaches_relative_pose(delta, expected):
    chassis = SimChassis()
    mover, joy, now = _mover(chassis)
    assert mover.start(delta) == {"state": "accepted"}
    _run_until_terminal(mover, now)
    status = mover.status()
    assert status["state"] == "succeeded"
    assert status["reason"] is None
    assert status["final_error"]["position_m"] <= 0.035
    assert status["final_error"]["heading_rad"] <= 0.07
    assert abs(chassis.x - expected[0]) <= 0.035
    assert abs(chassis.y - expected[1]) <= 0.035
    assert abs(_wrap(chassis.theta - expected[2])) <= 0.07
    assert joy.chassis.commands[-1] == (0.0, 0.0)
    assert all(0.5 >= abs(linear) for linear, _ in chassis.commands)
    assert all(1.0 >= abs(angular) for _, angular in chassis.commands)


def test_move_delta_controls_past_reporting_tolerance_then_settles():
    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": 0.10, "turn_rad": 0.04})
    while mover.status()["phase"] != "settle":
        assert mover.step(now[0])
        now[0] += 0.1
    assert mover.status()["state"] == "running"
    assert chassis.commands[-1] == (0.0, 0.0)
    assert mover.status()["final_error"] is None
    _run_until_terminal(mover, now)
    status = mover.status()
    assert status["state"] == "succeeded"
    assert status["settled_s"] >= 0.2
    assert status["final_error"]["position_m"] <= 0.01
    assert status["final_error"]["heading_rad"] <= 0.01


def test_move_delta_recontrols_if_pose_drifts_outside_tolerance_while_settling():
    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"turn_rad": 0.04})
    while mover.status()["phase"] != "settle":
        assert mover.step(now[0])
        now[0] += 0.1
    assert mover.step(now[0])
    chassis.theta -= 0.06
    now[0] += 0.1
    assert mover.step(now[0])
    assert mover.status()["phase"] == "rotate"
    assert mover.status()["settled_s"] == 0.0
    _run_until_terminal(mover, now)
    assert mover.status()["state"] == "succeeded"


def test_move_delta_reverse_uses_negative_linear_velocity():
    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": -0.10})
    _run_until_terminal(mover, now)
    assert mover.status()["state"] == "succeeded"
    nonzero = [(linear, angular) for linear, angular in chassis.commands if linear != 0.0]
    assert nonzero
    assert all(linear < 0.0 for linear, _ in nonzero)


def test_move_delta_left_translation_turns_out_and_back():
    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"left_m": 0.10})
    _run_until_terminal(mover, now)
    assert mover.status()["state"] == "succeeded"
    angular = [command[1] for command in chassis.commands if command[1] != 0.0]
    assert angular[0] > 0.0
    assert angular[-1] < 0.0
    assert abs(chassis.x) <= 0.035
    assert abs(chassis.y - 0.10) <= 0.035
    assert abs(_wrap(chassis.theta)) <= 0.07


def test_move_delta_timeout_stops_chassis():
    chassis = SimChassis(integrate=False)
    mover, _joy, now = _mover(
        chassis,
        config={"timeout_s": 0.3, "stall_timeout_s": 10.0},
    )
    mover.start({"forward_m": 0.10})
    now[0] = 0.3
    assert mover.step(now[0]) is False
    status = mover.status()
    assert status["state"] == "failed"
    assert status["reason"] == "timeout"
    assert chassis.commands[-1] == (0.0, 0.0)


def test_move_delta_stall_stops_chassis_before_timeout():
    chassis = SimChassis(integrate=False)
    mover, _joy, now = _mover(
        chassis,
        config={"timeout_s": 5.0, "stall_timeout_s": 0.5},
    )
    mover.start({"forward_m": 0.10})
    while mover.step(now[0]):
        now[0] += 0.1
    status = mover.status()
    assert status["state"] == "failed"
    assert status["reason"] == "stalled"
    assert now[0] < 5.0
    assert chassis.commands[-1] == (0.0, 0.0)


def test_move_delta_stops_when_contact_pushes_chassis_off_route():
    chassis = SimChassis(integrate=False)
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": 0.08, "left_m": 0.015, "turn_rad": -0.026})
    assert mover.step(now[0])
    chassis.y = -0.11
    now[0] += 0.1
    assert mover.step(now[0]) is False
    assert mover.status()["state"] == "failed"
    assert mover.status()["reason"] == "off_route"
    assert chassis.commands[-1] == (0.0, 0.0)


def test_move_delta_estop_and_invalid_pose_stop_chassis():
    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": 0.10})
    assert mover.step(now[0])
    chassis.soft_estop_state = True
    now[0] += 0.1
    assert mover.step(now[0]) is False
    assert mover.status()["reason"] == "estopped"
    assert chassis.commands[-1] == (0.0, 0.0)

    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": 0.10})
    assert mover.step(now[0])
    chassis.valid = False
    now[0] += 0.1
    assert mover.step(now[0]) is False
    assert mover.status()["reason"] == "map_pose_unavailable"
    assert chassis.commands[-1] == (0.0, 0.0)

    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": 0.10})
    assert mover.step(now[0])
    chassis.current_floor = 2
    now[0] += 0.1
    assert mover.step(now[0]) is False
    assert mover.status()["reason"] == "floor_changed"
    assert chassis.commands[-1] == (0.0, 0.0)


def test_move_delta_cancel_sends_zero_and_stops_further_commands():
    chassis = SimChassis()
    mover, _joy, now = _mover(chassis)
    mover.start({"forward_m": 0.10})
    assert mover.step(now[0])
    assert chassis.commands[-1] != (0.0, 0.0)
    mover.cancel(reason="test_cancel")
    assert mover.status()["state"] == "canceled"
    assert mover.status()["reason"] == "test_cancel"
    assert chassis.commands[-1] == (0.0, 0.0)
    count = len(chassis.commands)
    assert mover.step(now[0]) is False
    assert len(chassis.commands) == count


def test_move_delta_background_thread_cancels_with_zero():
    chassis = SimChassis(integrate=False)
    sent = threading.Event()

    class SignalingJoy(SimJoy):
        def send(self, *, linear_velocity: float, angular_velocity: float) -> None:
            super().send(linear_velocity=linear_velocity, angular_velocity=angular_velocity)
            sent.set()

    joy = SignalingJoy(chassis)
    mover = WaterMoveDelta(chassis.state, joy, background=True)
    assert mover.start({"forward_m": 0.05}) == {"state": "accepted"}
    assert sent.wait(1.0)
    mover.cancel(reason="background_cancel")
    assert mover.status()["state"] == "canceled"
    assert mover.status()["reason"] == "background_cancel"
    assert chassis.commands[-1] == (0.0, 0.0)


@pytest.mark.parametrize(
    "target",
    [
        None,
        [],
        {},
        {"forward_m": 0.0},
        {"forward_m": float("nan")},
        {"unknown": 1.0},
        {"forward_m": 2.0},
        {"turn_rad": math.pi + 0.1},
        {"forward_m": 0.1, "timeout_s": 0.0},
    ],
)
def test_move_delta_rejects_invalid_targets(target):
    chassis = SimChassis()
    mover, _joy, _now = _mover(chassis)
    with pytest.raises(ValueError):
        mover.start(target)


def test_move_delta_rejects_estopped_and_busy_start():
    chassis = SimChassis()
    mover, _joy, _now = _mover(chassis)
    chassis.hard_estop_state = True
    with pytest.raises(ValueError, match="estopped"):
        mover.start({"forward_m": 0.05})
    chassis.hard_estop_state = False
    chassis.move_status = "running"
    with pytest.raises(ValueError, match="busy"):
        mover.start({"forward_m": 0.05})


def test_move_delta_config_is_validated():
    chassis = SimChassis()
    with pytest.raises(ValueError, match="max_linear_speed_mps"):
        WaterMoveDelta(chassis.state, SimJoy(chassis), config={"max_linear_speed_mps": 0.6}, background=False)
    with pytest.raises(ValueError, match="unknown keys"):
        WaterMoveDelta(chassis.state, SimJoy(chassis), config={"unknown": 1.0}, background=False)
    with pytest.raises(ValueError, match="position_tolerance_m"):
        WaterMoveDelta(
            chassis.state,
            SimJoy(chassis),
            config={"position_tolerance_m": 1.0, "max_translation_m": 1.0},
            background=False,
        )


def test_water_joy_channel_builds_bounded_legacy_payload(monkeypatch):
    sent = []
    closed = []

    class Socket:
        def settimeout(self, _timeout):
            pass

        def setblocking(self, _blocking):
            pass

        def recv(self, _size):
            raise BlockingIOError

        def sendall(self, payload):
            sent.append(payload.decode("utf-8"))

        def close(self):
            closed.append(True)

    monkeypatch.setattr("robot.controller.water.delta.socket.create_connection", lambda *_args, **_kwargs: Socket())
    channel = WaterJoyChannel("192.0.2.1", 31001)
    channel.send(linear_velocity=0.6, angular_velocity=-2.0)
    channel.close()
    assert sent[0] == "/api/joy_control?angular_velocity=-1.0&linear_velocity=0.5\n"
    assert sent[-1] == "/api/joy_control?angular_velocity=0.0&linear_velocity=0.0\n"
    assert closed


def test_water_joy_channel_reconnects_after_send_failure(monkeypatch):
    attempts = []

    class Socket:
        def __init__(self, index):
            self.index = index

        def settimeout(self, _timeout):
            pass

        def setblocking(self, _blocking):
            pass

        def recv(self, _size):
            raise BlockingIOError

        def sendall(self, _payload):
            attempts.append(self.index)
            if self.index == 0:
                raise OSError("broken pipe")

        def close(self):
            pass

    created = 0

    def connect(*_args, **_kwargs):
        nonlocal created
        sock = Socket(created)
        created += 1
        return sock

    monkeypatch.setattr("robot.controller.water.delta.socket.create_connection", connect)
    channel = WaterJoyChannel("192.0.2.1", 31001)
    channel.send(linear_velocity=0.1, angular_velocity=0.0)
    assert attempts == [0, 1]


class FakeNavigation:
    def __init__(self):
        self.running = False

    def state(self):
        return {"valid": True, "pose": {"x": 0.0, "y": 0.0, "theta": 0.0}}

    def active(self):
        return self.running

    def start(self, **_goal):
        self.running = True
        return {"state": "accepted"}

    def cancel(self, *, reason="canceled"):
        self.running = False
        return {"state": "canceled", "reason": reason}

    def status(self):
        return {"state": "running" if self.running else "idle"}

    def maps(self):
        return {}

    def current_map(self):
        return {}


def test_water_base_exposes_move_delta_and_rejects_concurrent_motion():
    chassis = SimChassis()
    mover, joy, _now = _mover(chassis)
    navigation = FakeNavigation()
    base = WaterBaseController(
        "base",
        {"driver": "water", "host": "192.0.2.1", "port": 31001},
        navigation=navigation,
        move_delta=mover,
    )
    assert base.OPERATIONS == ("navigate_to_pose", "move_delta", "stop")
    assert base.OBSERVATIONS[-1] == "move_delta_status"
    assert base.read("move_delta_status") == {"state": "idle"}

    assert base.execute("move_delta", {"forward_m": 0.05}) == {"state": "accepted"}
    with pytest.raises(RuntimeError, match="move_delta already active"):
        base.execute("navigate_to_pose", {"map_id": "m", "floor": 1, "x": 0.0, "y": 0.0, "yaw": 0.0, "timeout_s": 5.0})
    assert base.execute("stop", None) == {"state": "accepted"}
    assert base.read("move_delta_status")["state"] == "canceled"
    assert chassis.commands[-1] == (0.0, 0.0)

    goal = {"map_id": "m", "floor": 1, "x": 0.0, "y": 0.0, "yaw": 0.0, "timeout_s": 5.0}
    assert base.execute("navigate_to_pose", goal) == {"state": "accepted"}
    with pytest.raises(RuntimeError, match="navigation already active"):
        base.execute("move_delta", {"forward_m": 0.05})
    base.disconnect()
    assert joy.closed is True


def test_water_joy_channel_rejects_nonfinite_command_before_connect():
    channel = WaterJoyChannel("192.0.2.1", 31001)
    with pytest.raises(ValueError, match="finite"):
        channel.send(linear_velocity=float("nan"), angular_velocity=0.0)
    # A bad command is rejected before opening a socket.
    assert channel.last_error is None
