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

"""Offline tests: no sockets or hardware are opened."""

import threading

import numpy as np
import pytest
import yaml
from config import load_base_config
from env.base_env import BaseEnv
from fastapi.testclient import TestClient
from robot.controller.base_velocity import BaseVelocity
from robot.controller.rm_controller import ChassisChannel
from robot.single_rm_mobile_robot import SingleRmMobileRobot
from server.contract_server import create_app


class FakeController:
    def __init__(self):
        self.chassis = self
        self.sent = []
        self.joints = []
        self.fail = False
        self.closed = False

    def healthy(self):
        return not self.fail, "fake arm failure"

    def get_joint(self):
        return np.zeros(6)

    def get_gripper(self):
        return 1.0

    def set_joint(self, value):
        self.joints.append(value.copy())

    def set_gripper(self, value):
        pass

    def joy_once(self, angular, linear):
        self.sent.append((angular, linear))
        return True

    def disconnect(self):
        self.closed = True


@pytest.fixture
def robot():
    r = SingleRmMobileRobot(
        {
            "ports": {"arm": "localhost:8080", "udp": "8089", "chassis": "localhost:31001", "master": "/dev/ttyUSB0"},
            "cameras": {"cam_wrist": "fake"},
        }
    )
    r.controllers["arm"] = FakeController()
    return r


def apply(commit):
    commit()


def test_discover_reports_effective_joint_limits(robot):
    robot._joint_limits[:] = [-0.5, 0.5]
    client = TestClient(create_app(BaseEnv(robot)))
    response = client.post("/v1/discover")
    assert response.json()["robot"]["joint_limits"] == {"arm": [[-0.5, 0.5]] * 6}


def test_group_deadline_reaches_control_queue(robot, monkeypatch):
    import time

    from env.base_env import CommandDeadlineExceeded

    env = BaseEnv(robot)
    queued = []
    monkeypatch.setattr(env, "_queue_motion", lambda *args, **kwargs: queued.append(kwargs))
    actions = [{"executor": "base", "layout": "twist", "values": [0.05, 0, 0]}]
    with pytest.raises(CommandDeadlineExceeded):
        env.robot_execute_actions(actions, expires_at=time.time() - 1)
    assert queued == []
    env.robot_execute_actions(actions, expires_at=time.time() + 0.2)
    assert 0 < queued[0]["timeout"] <= 0.2


def base(values=(0.05, 0, 0.1)):
    return {"executor": "base", "layout": "twist", "values": list(values)}


def arm():
    return {"executor": "arm/arm", "layout": "joint+gripper", "values": [0.0] * 6 + [1.0]}


def test_group_targets_and_wire_order(robot):
    robot.execute_actions([arm(), base()], commit_guard=apply)
    assert robot._controller.sent == []  # commit is memory-only
    robot.step()
    robot._base.poll()
    assert robot._controller.sent == [(0.1, 0.05)]  # protocol angular first
    assert len(robot._controller.joints) == 1
    assert robot.target_action.shape == (7,)


@pytest.mark.parametrize("values", [[0, 1, 0], [0.2, 0, 0], [0, 0, 0.3], [0, 0], [0, 0, float("nan")]])
def test_invalid_group_has_no_partial_effect(robot, values):
    with pytest.raises(ValueError):
        robot.execute_actions([arm(), base(values)], commit_guard=apply)
    assert robot.target_action is None
    assert robot._base._target == (0, 0)


def test_cancelled_group_does_not_commit(robot):
    def cancel(commit):
        raise TimeoutError("cancelled receipt")

    with pytest.raises(TimeoutError):
        robot.execute_actions([arm(), base()], commit_guard=cancel)
    assert robot.target_action is None
    assert robot._base._target == (0, 0)


def test_arm_only_does_not_renew_base_deadline(robot):
    robot.execute_actions([base()], commit_guard=apply)
    deadline = robot._base._deadline
    robot.execute_actions([arm()], commit_guard=apply)
    assert robot._base._deadline == deadline


def test_base_only_preserves_arm_target(robot):
    robot.execute_actions([arm()], commit_guard=apply)
    previous = robot.target_action.copy()
    robot.execute_actions([base()], commit_guard=apply)
    np.testing.assert_equal(robot.target_action, previous)


def test_failure_and_safe_stop_clear_both_targets(robot):
    robot.execute_actions([arm(), base()], commit_guard=apply)
    robot._controller.fail = True
    with pytest.raises(RuntimeError, match="unhealthy"):
        robot.step()
    assert robot.target_action is None
    assert robot._controller.sent[-1] == (0, 0)
    assert robot._base._target == (0, 0)


def test_disconnect_stops_before_closing(robot):
    robot.execute_actions([base()], commit_guard=apply)
    robot.disconnect()
    assert robot._controller.sent[-1] == (0, 0)
    assert robot._controller.closed


@pytest.mark.parametrize("expire_command", [True, False])
def test_watchdog_command_or_control_timeout(expire_command):
    now = [10.0]
    sent = []
    driver = BaseVelocity(lambda a, l: sent.append((a, l)) or True, clock=lambda: now[0])
    driver.tick()
    driver.set_target(0.05, 0.1)
    driver.poll()
    now[0] += 0.31
    if expire_command:
        driver.tick()
    else:
        driver.set_target(0.05, 0.1)
    driver.poll()
    assert sent == [(0.1, 0.05), (0, 0)]
    # Fresh control heartbeats cannot revive expired motion.
    driver.tick()
    driver.poll()
    assert sent[-1] == (0, 0)


def test_failed_motion_never_replayed():
    sent = []

    def send(a, l):
        sent.append((a, l))
        return a == l == 0

    driver = BaseVelocity(send)
    driver.tick()
    driver.set_target(0.05, 0.1)
    with pytest.raises(RuntimeError, match="unconfirmed"):
        driver.poll()
    driver.poll()
    assert sent == [(0.1, 0.05), (0, 0)]
    with pytest.raises(RuntimeError, match="reconnect"):
        driver.set_target(0.05, 0.1)


@pytest.mark.parametrize("name", ["single_rm_mobile"])
def test_packaged_config_validates_against_current_runtime(name):
    config = load_base_config(name)
    assert BaseEnv.validate_stream_config(config["streams"])["control_hz"] == 30
    assert yaml.safe_load(yaml.safe_dump(config)) == config


def test_mobile_http_execute_and_discover(robot, tmp_path):
    robot.ready = True
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    client = TestClient(create_app(env))  # no lifespan: no hardware startup
    response = client.post("/v1/discover")
    assert response.status_code == 200
    assert response.json()["robot"]["executor_layouts"]["base"] == {"twist": 3}
    done = threading.Event()
    replies = []

    def call():
        try:
            replies.append(client.post("/v1/execute", json={"actions": [arm(), base()]}))
        finally:
            done.set()

    caller = threading.Thread(target=call)
    caller.start()
    # Drain the same control queue as the runtime, without starting devices.
    for _ in range(100):
        if not env.commands.empty():
            break
        if done.wait(0.01):
            break
    env._drain_commands()
    caller.join(timeout=2)
    assert not caller.is_alive()
    assert replies[0].status_code == 200
    robot.step()
    robot._base.poll()
    assert robot._controller.sent[-1] == (0.1, 0.05)
    assert client.post("/v1/execute", json={"actions": [base((0, 1, 0))]}).status_code == 422
    client.close()


def test_watchdog_runs_without_control_loop():
    stopped = threading.Event()
    driver = BaseVelocity(lambda a, l: stopped.set() or True, timeout_s=0.1)
    driver.start()
    stopped.clear()
    try:
        assert stopped.wait(0.5)
    finally:
        driver.close()
    assert driver._thread is None


def test_stop_failure_is_reported_and_targets_cleared(robot):
    robot.execute_actions([arm(), base()], commit_guard=apply)
    robot._controller.joy_once = lambda a, l: False
    with pytest.raises(RuntimeError, match="unconfirmed"):
        robot.safe_stop()
    assert robot.target_action is None
    assert robot._base._target == (0, 0)


def test_reset_stops_base_before_setting_arm_target(robot, monkeypatch):
    robot.execute_actions([arm(), base()], commit_guard=apply)
    calls = []

    def reset(self):
        assert self._controller.sent[-1] == (0, 0)
        assert self._base._target == (0, 0)
        calls.append("reset")

    from robot.base_robot import BaseRobot

    monkeypatch.setattr(BaseRobot, "reset", reset)
    robot.reset()
    assert calls == ["reset"]


def test_chassis_failure_does_not_reconnect_or_replay(monkeypatch):
    class Socket:
        def settimeout(self, timeout):
            assert timeout == 0.1

        def sendall(self, payload):
            raise OSError("disconnected")

        def close(self):
            pass

    channel = ChassisChannel("unused", 1234)
    channel.sock = Socket()
    channel.healthy = True
    monkeypatch.setattr(channel, "_open", lambda: pytest.fail("must not reconnect and replay"))
    assert channel.joy_once(0.1, 0.05) is False
    assert channel.sock is None
    assert not channel.healthy
    assert channel.joy_once(0.1, 0.05) is False
