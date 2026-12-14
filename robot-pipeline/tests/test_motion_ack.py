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


import threading
import time

import env.base_env as base_env_module
import numpy as np
import pytest
from env.base_env import (
    BaseEnv,
    CommandDeadlineExceeded,
    CommandExecutionError,
    CommandGuardInactiveError,
    CommandGuardReuseError,
    CommandReplyTimeout,
    TakeoverActiveError,
    _MotionReceipt,
)
from fastapi.testclient import TestClient
from robot.base_robot import BaseRobot
from server.contract_server import create_app


class _Robot(BaseRobot):
    JOINT = 1
    GRIPPER = 1

    def get_observation_joint(self):
        return np.zeros(1)

    def get_observation_gripper(self):
        return np.zeros(1)

    def get_observation_images(self):
        return []


def _env(tmp_path):
    robot = _Robot({"init_joint": [0.0], "init_gripper": [0.0]})
    return BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})


@pytest.mark.parametrize("capture_config", [{"save_dir": "{tmp}"}, {"save_dir": "{tmp}", "type": "act_mcap"}])
def test_partial_collector_section_keeps_defaults(tmp_path, capture_config):
    """只写部分键（机器档案只覆盖 `collector.save_dir` 的形态）→ 其余键按默认补齐，不报 Unknown type。

    整段替换默认值会把「有 save_dir、没 type」当成完整配置交给 get_collector，
    于是「只调数据目录」的差异档案会让原本能启动的机型直接失败。
    """
    cfg = {k: (str(tmp_path) if v == "{tmp}" else v) for k, v in capture_config.items()}
    env = BaseEnv(_Robot({"init_joint": [0.0], "init_gripper": [0.0]}), cfg)

    assert env._collector.name == "ActMcapCollector"
    assert env._collector._save_dir == tmp_path
    assert env._collector._image_format == "jpeg"


def test_execute_receipt_is_published_after_guarded_commit(tmp_path):
    env = _env(tmp_path)
    errors = []
    caller = threading.Thread(target=lambda: _capture(env, errors), daemon=True)
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    env._drain_commands()
    caller.join(timeout=1.0)
    assert not caller.is_alive()
    assert errors == []
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


@pytest.mark.parametrize("method_name", ["robot_execute", "robot_rollout"])
def test_scoped_layout_reaches_robot_through_control_queue(tmp_path, method_name):
    env = _env(tmp_path)
    errors = []

    def call():
        try:
            getattr(env, method_name)([0.75], layout="gripper", arms=["arm_1"])
        except Exception as exc:  # noqa: BLE001 - capture the cross-thread receipt result
            errors.append(exc)

    caller = threading.Thread(target=call, daemon=True)
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    env._drain_commands()
    caller.join(timeout=1.0)

    assert not caller.is_alive()
    assert errors == []
    np.testing.assert_allclose(env.robot.target_action, [0.0, 0.75])


@pytest.mark.parametrize("method_name", ["robot_execute_actions", "robot_rollout_actions"])
def test_executor_action_group_reaches_robot_as_one_guarded_command(tmp_path, method_name):
    env = _env(tmp_path)
    errors = []
    actions = [{"executor": "arm/arm_1", "layout": "joint+gripper", "values": [0.5, 0.25]}]

    def call():
        try:
            getattr(env, method_name)(actions)
        except Exception as exc:  # noqa: BLE001 - capture the cross-thread receipt result
            errors.append(exc)

    caller = threading.Thread(target=call, daemon=True)
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    assert env.commands.qsize() == 1
    env._drain_commands()
    caller.join(timeout=1.0)

    assert not caller.is_alive()
    assert errors == []
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


@pytest.mark.parametrize(
    "commit_error",
    [ValueError("unreachable target"), RuntimeError("unreachable target")],
    ids=["value-error", "runtime-error"],
)
def test_commit_error_reaches_waiting_caller_as_worker_error(tmp_path, commit_error):
    env = _env(tmp_path)

    def execute(action, *, commit_guard):
        def commit():
            env.robot.target_action = np.array([0.5, 0.25])
            raise commit_error

        commit_guard(commit)

    env.robot.execute = execute
    errors = []
    caller = threading.Thread(
        target=lambda: _capture(env, errors),
        daemon=True,
    )
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    env._drain_commands()
    caller.join(timeout=1.0)
    assert isinstance(errors[0], CommandExecutionError)
    assert errors[0].__cause__ is commit_error
    assert env.last_error == "command 'execute' failed: unreachable target"
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_commit_failure_after_caller_deadline_is_worker_error(tmp_path, monkeypatch):
    env = _env(tmp_path)
    commit_entered = threading.Event()
    fail_commit = threading.Event()
    failure_caught = threading.Event()
    finish_action = threading.Event()
    release_reply_wait = threading.Event()
    caller_waiting = threading.Event()
    caller_lock_attempted = threading.Event()
    caller_done = threading.Event()
    commit_error = RuntimeError("unreachable target")

    class ControlledEvent:
        def __init__(self):
            self._event = threading.Event()

        def wait(self, timeout=None):
            caller_waiting.set()
            release_reply_wait.wait()
            return self._event.is_set()

        def is_set(self):
            return self._event.is_set()

        def set(self):
            self._event.set()

    class ObservedRLock:
        def __init__(self):
            self._lock = threading.RLock()

        def acquire(self, *args, **kwargs):
            if threading.current_thread() is caller:
                caller_lock_attempted.set()
            return self._lock.acquire(*args, **kwargs)

        def release(self):
            self._lock.release()

        def __enter__(self):
            self.acquire()
            return self

        def __exit__(self, exc_type, exc_value, traceback):
            self.release()

    receipt = _MotionReceipt(event=ControlledEvent(), lock=ObservedRLock())

    def make_receipt(*, deadline):
        receipt.deadline = deadline
        return receipt

    monkeypatch.setattr(base_env_module, "_MotionReceipt", make_receipt)

    def execute(action, *, commit_guard):
        def commit():
            env.robot.target_action = np.array([0.5, 0.25])
            commit_entered.set()
            assert fail_commit.wait(timeout=1.0)
            raise commit_error

        try:
            commit_guard(commit)
        except RuntimeError as exc:
            assert exc is commit_error
            failure_caught.set()
            assert finish_action.wait(timeout=1.0)
            raise

    def call():
        try:
            env._queue_motion("execute", [0.5, 0.25], timeout=1.0)
        except BaseException as exc:  # noqa: BLE001 - capture the cross-thread receipt result
            errors.append(exc)
        finally:
            caller_done.set()

    env.robot.execute = execute
    errors = []
    caller = threading.Thread(target=call, daemon=True)
    caller.start()
    assert caller_waiting.wait(timeout=1.0)
    worker = threading.Thread(target=env._drain_commands, daemon=True)
    worker.start()
    assert commit_entered.wait(timeout=1.0)
    receipt.deadline = time.monotonic() - 1.0
    release_reply_wait.set()
    assert caller_lock_attempted.wait(timeout=1.0)
    assert not caller_done.is_set()
    fail_commit.set()
    assert failure_caught.wait(timeout=1.0)
    assert not caller_done.wait(timeout=0.1)
    finish_action.set()
    worker.join(timeout=1.0)
    caller.join(timeout=1.0)

    assert not worker.is_alive()
    assert not caller.is_alive()
    assert isinstance(errors[0], CommandExecutionError)
    assert errors[0].__cause__ is commit_error
    assert env.last_error == "command 'execute' failed: unreachable target"
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_expired_queued_command_has_no_robot_side_effect(tmp_path):
    env = _env(tmp_path)
    with pytest.raises(CommandReplyTimeout):
        env._queue_motion("execute", [0.5, 0.25], timeout=0.001)
    env._drain_commands()
    assert env.robot.target_action is None


def test_guard_rechecks_deadline_after_action_preparation(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)
    entered = threading.Event()
    release = threading.Event()

    def execute(action, *, commit_guard):
        entered.set()
        release.wait(timeout=1.0)
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    worker = threading.Thread(target=env._drain_commands, daemon=True)
    worker.start()
    assert entered.wait(timeout=1.0)
    with receipt.lock:
        receipt.deadline = time.monotonic() - 1.0
    release.set()
    worker.join(timeout=1.0)

    assert not worker.is_alive()
    assert isinstance(receipt.error, CommandDeadlineExceeded)
    assert receipt.event.is_set()
    assert env.robot.target_action is None


@pytest.mark.parametrize(
    ("command", "result"),
    [("execute", None), ("rollout", False), ("rollout", True)],
)
def test_swallowed_guard_deadline_preserves_timeout_error(tmp_path, command, result):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def action(action, *, commit_guard):
        with receipt.lock:
            receipt.deadline = time.monotonic() - 1.0
        try:
            commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        except CommandDeadlineExceeded:
            return result
        raise AssertionError("commit guard should reject the expired receipt")

    setattr(env.robot, command, action)
    env.commands.put((command, [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandDeadlineExceeded)
    assert receipt.event.is_set()
    assert env.last_error is None
    assert env.robot.target_action is None


@pytest.mark.parametrize(
    ("command", "result"),
    [("execute", None), ("rollout", True)],
)
def test_swallowed_commit_failure_preserves_worker_error(tmp_path, command, result):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def action(action, *, commit_guard):
        def commit():
            env.robot.target_action = np.array([0.5, 0.25])
            raise ValueError("unreachable target")

        try:
            commit_guard(commit)
        except ValueError:
            return result
        raise AssertionError("commit callback should fail")

    setattr(env.robot, command, action)
    env.commands.put((command, [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandExecutionError)
    assert isinstance(receipt.error.__cause__, ValueError)
    assert str(receipt.error.__cause__) == "unreachable target"
    assert env.last_error == f"command {command!r} failed: unreachable target"
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_commit_failure_precedes_expired_retry(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        def commit():
            env.robot.target_action = np.array([0.5, 0.25])
            raise ValueError("unreachable target")

        with pytest.raises(ValueError, match="unreachable target"):
            commit_guard(commit)
        with receipt.lock:
            receipt.deadline = time.monotonic() - 1.0
        with pytest.raises(CommandDeadlineExceeded):
            commit_guard(commit)

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandExecutionError)
    assert isinstance(receipt.error.__cause__, ValueError)
    assert str(receipt.error.__cause__) == "unreachable target"
    assert env.last_error == "command 'execute' failed: unreachable target"
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_commit_callback_deadline_error_is_worker_error(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        commit_guard(lambda: (_ for _ in ()).throw(CommandDeadlineExceeded("controller deadline")))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandExecutionError)
    assert isinstance(receipt.error.__cause__, CommandDeadlineExceeded)
    assert env.last_error == "command 'execute' failed: controller deadline"


def test_post_commit_deadline_error_is_worker_error(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        raise CommandDeadlineExceeded("controller deadline")

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandExecutionError)
    assert isinstance(receipt.error.__cause__, CommandDeadlineExceeded)
    assert env.last_error == "command 'execute' failed: controller deadline"
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


@pytest.mark.parametrize(
    "action",
    [
        [0.5],
        [0.5, 0.25, 0.1],
        [float("nan"), 0.25],
        [0.5, float("inf")],
    ],
)
def test_action_validation_rejects_invalid_shape_or_values(tmp_path, action):
    env = _env(tmp_path)
    with pytest.raises(ValueError):
        env.robot_execute(action)
    assert env.commands.empty()


def test_committed_target_is_not_reported_as_timeout_before_method_returns(tmp_path):
    env = _env(tmp_path)
    entered = threading.Event()
    release = threading.Event()
    errors = []

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        entered.set()
        release.wait(timeout=1.0)

    env.robot.execute = execute
    caller = threading.Thread(
        target=lambda: _capture_with_timeout(env, errors, timeout=0.5),
        daemon=True,
    )
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    worker = threading.Thread(target=env._drain_commands, daemon=True)
    worker.start()
    assert entered.wait(timeout=1.0)
    time.sleep(0.6)
    assert caller.is_alive()
    release.set()
    worker.join(timeout=1.0)
    caller.join(timeout=1.0)
    assert not caller.is_alive()
    assert errors == []
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_worker_error_after_commit_reaches_waiting_caller(tmp_path):
    env = _env(tmp_path)
    entered = threading.Event()
    release = threading.Event()

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        entered.set()
        release.wait(timeout=1.0)
        raise RuntimeError("post-commit failure")

    env.robot.execute = execute
    errors = []
    caller = threading.Thread(
        target=lambda: _capture_with_timeout(env, errors, timeout=0.5),
        daemon=True,
    )
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    worker = threading.Thread(target=env._drain_commands, daemon=True)
    worker.start()
    assert entered.wait(timeout=1.0)
    time.sleep(0.6)
    release.set()
    worker.join(timeout=1.0)
    caller.join(timeout=1.0)
    assert isinstance(errors[0], RuntimeError)
    assert str(errors[0]) == "post-commit failure"


def test_post_commit_value_error_is_worker_error(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        raise ValueError("post-commit failure")

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandExecutionError)
    assert isinstance(receipt.error.__cause__, ValueError)
    assert env.last_error == "command 'execute' failed: post-commit failure"
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_post_commit_value_error_reaches_waiting_caller_as_worker_error(tmp_path):
    env = _env(tmp_path)

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        raise ValueError("post-commit failure")

    env.robot.execute = execute
    errors = []
    caller = threading.Thread(target=lambda: _capture(env, errors), daemon=True)
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)
    env._drain_commands()
    caller.join(timeout=1.0)

    assert isinstance(errors[0], CommandExecutionError)
    assert isinstance(errors[0].__cause__, ValueError)


def test_commit_guard_rejects_duplicate_commit(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        with pytest.raises(CommandGuardReuseError, match="only successfully commit once"):
            commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.75, 0.25])))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()
    assert receipt.error is None
    assert receipt.event.is_set()
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_commit_guard_rejects_reentry_from_commit_callback(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        def commit():
            with pytest.raises(CommandGuardReuseError, match="only successfully commit once"):
                commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.75, 0.25])))
            env.robot.target_action = np.array([0.5, 0.25])

        commit_guard(commit)

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert receipt.error is None
    assert receipt.event.is_set()
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_commit_guard_rejects_cross_thread_commit(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)
    errors = []
    finished = threading.Event()

    def execute(action, *, commit_guard):
        def commit():
            def call_guard():
                try:
                    _call_guard(commit_guard, errors)
                finally:
                    finished.set()

            worker = threading.Thread(
                target=call_guard,
                daemon=True,
            )
            worker.start()
            assert finished.wait(timeout=1.0)
            worker.join(timeout=1.0)
            assert not worker.is_alive()
            env.robot.target_action = np.array([0.5, 0.25])

        commit_guard(commit)

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(errors[0], CommandGuardInactiveError)
    assert receipt.error is None
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_commit_guard_can_retry_after_commit_callback_failure(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)
    attempts = []

    def execute(action, *, commit_guard):
        def commit():
            attempts.append(True)
            if len(attempts) == 1:
                raise ValueError("transient target failure")
            env.robot.target_action = np.array([0.5, 0.25])

        with pytest.raises(ValueError, match="transient target failure"):
            commit_guard(commit)
        commit_guard(commit)

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    lock_released = threading.Event()

    def probe_receipt_lock():
        with receipt.lock:
            lock_released.set()

    lock_probe = threading.Thread(target=probe_receipt_lock, daemon=True)
    lock_probe.start()
    assert lock_released.wait(timeout=1.0)
    lock_probe.join(timeout=1.0)

    assert receipt.error is None
    assert receipt.event.is_set()
    assert not lock_probe.is_alive()
    assert len(attempts) == 2
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_unhandled_duplicate_commit_is_reported_as_worker_error(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.75, 0.25])))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()

    assert isinstance(receipt.error, CommandGuardReuseError)
    assert receipt.event.is_set()
    assert env.last_error == (
        "command 'execute' failed: command 'execute' commit guard may only successfully commit once"
    )
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_guard_cannot_commit_after_motion_method_returns(tmp_path):
    env = _env(tmp_path)
    guards = []

    def execute(action, *, commit_guard):
        guards.append(commit_guard)

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], None))
    env._drain_commands()
    with pytest.raises(CommandGuardInactiveError, match="no longer active"):
        guards[0](lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
    assert env.robot.target_action is None


def test_commit_guard_without_receipt_commits_synchronously(tmp_path):
    env = _env(tmp_path)

    def execute(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25]))
    env._drain_commands()
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_receipt_requires_commit_guard(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        pass

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    env._drain_commands()
    assert isinstance(receipt.error, TypeError)
    assert receipt.event.is_set()


def test_stale_guard_is_rejected_during_next_command(tmp_path):
    env = _env(tmp_path)
    first = _MotionReceipt(deadline=time.monotonic() + 1.0)
    second = _MotionReceipt(deadline=time.monotonic() + 1.0)
    guards = []
    stale_side_effect = []

    def execute(action, *, commit_guard):
        if not guards:
            guards.append(commit_guard)
            return
        with pytest.raises(CommandGuardInactiveError, match="no longer active"):
            guards[0](lambda: stale_side_effect.append(True))
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], first))
    env.commands.put(("execute", [0.5, 0.25], second))
    env._drain_commands()
    assert isinstance(first.error, TypeError)
    assert second.error is None
    assert stale_side_effect == []
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_unhandled_stale_guard_is_reported_as_worker_error(tmp_path):
    env = _env(tmp_path)
    first = _MotionReceipt(deadline=time.monotonic() + 1.0)
    second = _MotionReceipt(deadline=time.monotonic() + 1.0)
    guards = []

    def execute(action, *, commit_guard):
        if not guards:
            guards.append(commit_guard)
            return
        guards[0](lambda: setattr(env.robot, "target_action", np.array([0.75, 0.25])))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], first))
    env.commands.put(("execute", [0.5, 0.25], second))
    env._drain_commands()

    assert isinstance(second.error, CommandGuardInactiveError)
    assert env.last_error == "command 'execute' failed: command 'execute' commit guard is no longer active"
    assert second.event.is_set()
    assert env.robot.target_action is None


def test_base_exception_publishes_receipt_before_worker_reraises(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def execute(action, *, commit_guard):
        commit_guard(lambda: (_ for _ in ()).throw(KeyboardInterrupt("hardware abort")))

    env.robot.execute = execute
    env.commands.put(("execute", [0.5, 0.25], receipt))
    with pytest.raises(KeyboardInterrupt, match="hardware abort"):
        env._drain_commands()
    assert receipt.event.is_set()
    assert isinstance(receipt.error, KeyboardInterrupt)


def test_base_exception_is_mapped_for_waiting_caller(tmp_path):
    env = _env(tmp_path)

    def execute(action, *, commit_guard):
        commit_guard(lambda: (_ for _ in ()).throw(KeyboardInterrupt("hardware abort")))

    env.robot.execute = execute
    errors = []
    caller = threading.Thread(target=lambda: _capture(env, errors), daemon=True)
    caller.start()
    while env.commands.empty():
        time.sleep(0.001)

    def drain_worker():
        try:
            env._drain_commands()
        except KeyboardInterrupt:
            pass

    worker = threading.Thread(target=drain_worker, daemon=True)
    worker.start()
    worker.join(timeout=1.0)
    caller.join(timeout=1.0)
    assert isinstance(errors[0], RuntimeError)
    assert isinstance(errors[0].__cause__, KeyboardInterrupt)


def test_rollout_rejects_teleop_before_enqueue(tmp_path):
    env = _env(tmp_path)
    env.robot.teleop_enabled = True
    with pytest.raises(TakeoverActiveError):
        env.robot_rollout([0.5, 0.25])
    assert env.commands.empty()


def test_rollout_rechecks_teleop_in_control_thread(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)
    env.commands.put(("rollout", [0.5, 0.25], receipt))
    env.robot.teleop_enabled = True
    env._drain_commands()
    assert isinstance(receipt.error, TakeoverActiveError)
    assert receipt.event.is_set()


def test_rollout_success_publishes_receipt(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)
    env.commands.put(("rollout", [0.5, 0.25], receipt))
    env._drain_commands()
    assert receipt.error is None
    assert receipt.event.is_set()
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_rollout_requires_commit_guard(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def rollout(action, *, commit_guard):
        return True

    env.robot.rollout = rollout
    env.commands.put(("rollout", [0.5, 0.25], receipt))
    env._drain_commands()
    assert isinstance(receipt.error, TypeError)
    assert receipt.event.is_set()


def test_rollout_refusal_after_commit_is_worker_error(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def rollout(action, *, commit_guard):
        commit_guard(lambda: setattr(env.robot, "target_action", np.array([0.5, 0.25])))
        return False

    env.robot.rollout = rollout
    env.commands.put(("rollout", [0.5, 0.25], receipt))
    env._drain_commands()
    assert isinstance(receipt.error, TypeError)
    assert env.last_error == "command 'rollout' failed: rollout returned False after commit_guard was invoked"
    assert receipt.event.is_set()
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def test_rollout_refusal_after_failed_commit_is_worker_error(tmp_path):
    env = _env(tmp_path)
    receipt = _MotionReceipt(deadline=time.monotonic() + 1.0)

    def rollout(action, *, commit_guard):
        def commit():
            env.robot.target_action = np.array([0.5, 0.25])
            raise ValueError("unreachable target")

        try:
            commit_guard(commit)
        except ValueError:
            return False
        return False

    env.robot.rollout = rollout
    env.commands.put(("rollout", [0.5, 0.25], receipt))
    env._drain_commands()
    assert isinstance(receipt.error, CommandExecutionError)
    assert isinstance(receipt.error.__cause__, ValueError)
    assert env.last_error == "command 'rollout' failed: unreachable target"
    assert receipt.event.is_set()
    np.testing.assert_allclose(env.robot.target_action, [0.5, 0.25])


def _http_env(*, execute_error=None, rollout_error=None):
    class Env:
        robot = type(
            "Robot",
            (),
            {
                "ready": True,
                "name": "test",
                "teleop_enabled": False,
                "teleop_mode": None,
                "SHM_NAME": "motion_ack_http_test",
                "IMAGES": {},
                "action_dim": staticmethod(lambda: 2),
            },
        )()
        on_frame = None

        def start(self):
            pass

        def stop(self):
            pass

        def health(self):
            return {"ready": True, "teleop_enabled": False, "teleop_mode": None}

        def robot_execute(self, action, *, layout=None, arms=None):
            if execute_error is not None:
                raise execute_error

        def robot_rollout(self, action, *, layout=None, arms=None):
            if rollout_error is not None:
                raise rollout_error

    return Env()


@pytest.mark.parametrize(
    ("error", "status"),
    [
        (ValueError("invalid action"), 422),
        (CommandReplyTimeout("timeout"), 504),
        (CommandDeadlineExceeded("expired"), 504),
        (CommandExecutionError("post-commit failure"), 500),
        (RuntimeError("controller failed"), 500),
    ],
)
def test_http_execute_maps_motion_errors(error, status):
    with TestClient(create_app(_http_env(execute_error=error))) as client:
        response = client.post("/v1/execute", json={"action": [1, 2]})
    assert response.status_code == status


def test_http_rollout_maps_takeover_to_conflict():
    with TestClient(create_app(_http_env(rollout_error=TakeoverActiveError("teleop active")))) as client:
        response = client.post("/v1/rollout", json={"action": [1, 2]})
    assert response.status_code == 409


def test_http_grasp_pose_preview_is_read_only_and_reports_unsupported():
    env = _http_env()
    with TestClient(create_app(env)) as client:
        unsupported = client.post("/v1/poses/grasp", json={"arm": "left", "target": [0.3, 0.0, 0.2]})
        assert unsupported.status_code == 501

        calls = []

        def suggest(arm, target):
            calls.append((arm, target))
            return {"pose": [*target, 0.0, 0.2, 0.0], "joint_margin": 0.2}

        env.robot.suggest_grasp_pose = suggest
        response = client.post("/v1/poses/grasp", json={"arm": "left", "target": [0.3, 0.0, 0.2]})
    assert response.status_code == 200
    assert calls == [("left", [0.3, 0.0, 0.2])]
    assert response.json()["joint_margin"] == 0.2


def test_http_execute_does_not_expose_rollout_takeover_conflict():
    with TestClient(create_app(_http_env(execute_error=TakeoverActiveError("teleop active")))) as client:
        response = client.post("/v1/execute", json={"action": [1, 2]})
    assert response.status_code == 500


@pytest.mark.parametrize(
    ("error", "status"),
    [
        (ValueError("invalid action"), 422),
        (CommandReplyTimeout("timeout"), 504),
        (CommandDeadlineExceeded("expired"), 504),
        (CommandExecutionError("post-commit failure"), 500),
        (RuntimeError("controller failed"), 500),
    ],
)
def test_http_rollout_maps_motion_errors(error, status):
    with TestClient(create_app(_http_env(rollout_error=error))) as client:
        response = client.post("/v1/rollout", json={"action": [1, 2]})
    assert response.status_code == status


def _capture(env, errors):
    _capture_with_timeout(env, errors, timeout=1.0)


def _capture_with_timeout(env, errors, *, timeout):
    try:
        env._queue_motion("execute", [0.5, 0.25], timeout=timeout)
    except Exception as exc:  # noqa: BLE001
        errors.append(exc)


def _call_guard(commit_guard, errors):
    try:
        commit_guard(lambda: None)
    except Exception as exc:  # noqa: BLE001
        errors.append(exc)
