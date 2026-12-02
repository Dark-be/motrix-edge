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

"""Independent control, state and camera scheduling for the capture runtime."""

import threading
import time
from pathlib import Path

import cv2
import env.base_env as env_module
import numpy as np
import pytest
import streams.recording as recording_module
from collector.mcap_collector import ActMcapCollector
from env.base_env import BaseEnv
from robot.base_robot import BaseRobot
from utils.recording_contract import RECORDING_ONLY_KEYS


def _wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("condition was not met before timeout")


class _Collector:
    def __init__(self, directory):
        self.save_dir = Path(directory)
        self.meta = {}
        self.states = []
        self.images = []
        self.finished = threading.Event()
        self.cancelled = threading.Event()
        self.state_layout = None

    def start(self):
        pass

    def collect_state(self, payload):
        self.states.append(payload)

    def collect_images(self, payload):
        self.images.append(payload)

    def set_meta(self, payload):
        self.meta.update(payload)

    def set_state_layout(self, layout):
        self.state_layout = layout

    def finish(self):
        self.finished.set()

    def cancel(self):
        self.cancelled.set()


class _BlockingFinishCollector(_Collector):
    def __init__(self, directory):
        super().__init__(directory)
        self.finish_entered = threading.Event()
        self.release_finish = threading.Event()

    def finish(self):
        self.finish_entered.set()
        self.release_finish.wait(2)
        super().finish()


class _BlockingStartCollector(_Collector):
    def __init__(self, directory):
        super().__init__(directory)
        self.start_entered = threading.Event()
        self.release_start = threading.Event()

    def start(self):
        self.start_entered.set()
        self.release_start.wait(2)


class _BlockingFailureCleanupCollector(_Collector):
    def __init__(self, directory):
        super().__init__(directory)
        self.cleanup_entered = threading.Event()
        self.release_cleanup = threading.Event()

    def collect_state(self, payload):
        del payload
        raise OSError("disk failed")

    def cancel(self):
        self.cleanup_entered.set()
        self.release_cleanup.wait(2)
        super().cancel()


class _FailingStartCollector(_Collector):
    def __init__(self, directory):
        super().__init__(directory)
        self.start_calls = 0

    def start(self):
        self.start_calls += 1
        raise OSError("permission denied")


class _FailingCancelCollector(_Collector):
    def cancel(self):
        raise OSError("delete failed")


class _TransientFailingCancelCollector(_Collector):
    def __init__(self, directory):
        super().__init__(directory)
        self.cancel_calls = 0

    def cancel(self):
        self.cancel_calls += 1
        if self.cancel_calls <= 2:
            raise OSError("delete failed")
        super().cancel()


class _LegacyCollector:
    def __init__(self, directory):
        self.save_dir = Path(directory)
        self.meta = {}
        self.observations = []

    def start(self):
        pass

    def collect(self, payload):
        self.observations.append(payload)

    def set_meta(self, payload):
        self.meta.update(payload)

    def finish(self):
        pass

    def cancel(self):
        pass


class _Robot:
    name = "multirate-test"
    ADAPTER_TYPE = "test"
    IMAGE_NAMES = ["head", "wrist"]
    IMAGES = {"head": (640, 480), "wrist": (640, 480)}
    INDEPENDENT_CAMERA_READS = True

    def __init__(self):
        self.ready = False
        self.last_error = None
        self.teleop_enabled = False
        self.teleop_mode = "absolute"
        self.control_hz = None
        self.camera_profiles = None
        self.motor_telemetry_enabled = None
        self.step_count = 0
        self.state_count = 0
        self.step_thread_ids = []
        self.state_thread_ids = []
        self.teleop_refreshes = []
        self.sampled_step_counts = []
        self.image_counts = {name: 0 for name in self.IMAGE_NAMES}
        self.latest_state = None
        self.recording_only = {}

    def configure_control_hz(self, value):
        self.control_hz = float(value)

    def configure_camera_profiles(self, profiles):
        self.camera_profiles = dict(profiles)

    def configure_motor_telemetry(self, enabled):
        self.motor_telemetry_enabled = enabled

    def state_layout(self):
        return {"state_layout": "joint+gripper", "motor_enabled": self.motor_telemetry_enabled}

    def recording_layout(self):
        return {**self.state_layout(), "recording_only": True}

    def connect(self):
        self.ready = True

    def disconnect(self):
        self.ready = False

    def step(self, *, refresh_teleop=True):
        self.step_count += 1
        self.step_thread_ids.append(threading.get_ident())
        self.teleop_refreshes.append(bool(refresh_teleop))

    def sample_state(self):
        return self._sample_state()

    def _sample_state(self):
        self.state_count += 1
        self.state_thread_ids.append(threading.get_ident())
        self.sampled_step_counts.append(self.step_count)
        state = {"observations/qpos": [self.state_count], "action": [self.step_count]}
        if self.motor_telemetry_enabled:
            state.update(self.recording_only)
        self.latest_state = state
        return state

    def sample_state_event(self):
        stamp = time.time_ns()
        state = self._sample_state()
        state["timestamps_ns"] = {"observations/qpos": stamp, "action": stamp}
        state["timestamp_metadata"] = {topic: {"capture_start_ns": stamp} for topic in ("observations/qpos", "action")}
        return state

    def invalidate_motion_state(self):
        self.latest_state = None

    def get_observation_frame(self, name):
        self.image_counts[name] += 1
        stamp = time.time_ns()
        return {
            "color": f"{name}-{self.image_counts[name]}",
            "timestamp_ns": stamp,
            "timestamps_ns": {"color": stamp},
            "timestamp_metadata": {"color": {"capture_start_ns": stamp - 1_000_000}},
        }

    CAMERA_PREFIX = BaseRobot.CAMERA_PREFIX
    frames_observation = BaseRobot.frames_observation

    @staticmethod
    def state_observation(observation):
        return {key: value for key, value in observation.items() if not key.startswith("observations/images/")}

    def _observation_from_state(self, state, frames=None):
        if state is None:
            return None
        preview_state = {
            key: value
            for key, value in state.items()
            if key not in RECORDING_ONLY_KEYS and key not in ("timestamps_ns", "timestamp_metadata")
        }
        if frames is None:
            return {
                **preview_state,
                **{f"observations/images/{name}": f"{name}-compat" for name in self.IMAGE_NAMES},
                "timestamp": time.time(),
            }
        images = {f"observations/images/{name}": frame["color"] for name, frame in frames.items()}
        return {
            **preview_state,
            **images,
            "timestamp": time.time(),
        }

    def build_observation(self, frames=None):
        return self._observation_from_state(self.latest_state, frames)

    def build_observation_pair(self):
        state = self.latest_state
        preview = self._observation_from_state(state)
        if preview is None:
            return None, None
        return preview, {**state, **preview}


class _StuckThread:
    def join(self, timeout=None):
        del timeout

    @staticmethod
    def is_alive():
        return True


@pytest.mark.parametrize("failure", [False, True])
def test_state_attempt_started_in_old_episode_cannot_affect_new_episode(tmp_path, monkeypatch, failure):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    entered = threading.Event()
    release = threading.Event()
    released = threading.Event()
    original_sample = robot.sample_state_event

    def sample():
        entered.set()
        assert release.wait(2)
        released.set()
        if failure:
            raise OSError("old state read failed")
        return original_sample()

    monkeypatch.setattr(robot, "sample_state_event", sample)
    env._recorder.start()
    env._running = True
    worker = threading.Thread(target=env._control_loop)
    worker.start()
    try:
        assert entered.wait(1)
        env._recorder.finish()
        env._recorder.start()
        env._running = False
    finally:
        release.set()
        worker.join(1)
    summary = env._recorder.finish()

    assert not worker.is_alive()
    assert released.is_set()
    assert summary["accepted"] == {}
    assert summary["dropped"] == {}
    assert collector.states == []


@pytest.mark.parametrize("outcome", ["success", "read_error", "assembly_error"])
def test_camera_attempt_started_in_old_episode_cannot_affect_new_episode(tmp_path, monkeypatch, outcome):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    entered = threading.Event()
    release = threading.Event()
    released = threading.Event()
    original_read = robot.get_observation_frame

    def read(name):
        entered.set()
        assert release.wait(2)
        released.set()
        if outcome == "read_error":
            raise OSError("old image read failed")
        return original_read(name)

    monkeypatch.setattr(robot, "get_observation_frame", read)
    if outcome == "assembly_error":

        def fail_assembly(_frames):
            raise ValueError("old image assembly failed")

        monkeypatch.setattr(robot, "frames_observation", fail_assembly)
    env._recorder.start()
    env._running = True
    worker = threading.Thread(target=env._camera_loop, args=("head", profile))
    worker.start()
    try:
        assert entered.wait(1)
        env._recorder.finish()
        env._recorder.start()
        env._running = False
    finally:
        release.set()
        worker.join(1)
    summary = env._recorder.finish()

    assert not worker.is_alive()
    assert released.is_set()
    assert summary["accepted"] == {}
    assert summary["dropped"] == {}
    assert collector.images == []


def test_capture_sync_conflict_is_rejected_before_command_enqueue(tmp_path):
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})

    with pytest.raises(ValueError, match="frames"):
        env.robot_capture_sync({"operator": "tester", "frames": 999})

    assert env.capture_commands.empty()
    env.robot_capture_sync({"operator": "tester", "custom": {"site": "lab"}})
    assert env.capture_commands.get_nowait() == ("capture_sync", {"operator": "tester", "custom": {"site": "lab"}})


class _IdleThread:
    """Thread stub used to inspect startup state before any worker produces a sample."""

    def __init__(self, *args, **kwargs):
        del args, kwargs

    @staticmethod
    def start():
        pass

    @staticmethod
    def join(timeout=None):
        del timeout

    @staticmethod
    def is_alive():
        return False


@pytest.mark.parametrize("motor_enabled", [False, True])
def test_multirate_workers_capture_independent_streams_and_finish(tmp_path, monkeypatch, motor_enabled):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.recording_only = {
        key: np.asarray([value])
        for key, value in zip(
            ("observations/joint_velocity", "observations/torque", "observations/tau_ff"), (1.0, 2.0, 3.0)
        )
    }
    profiles = {
        "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 25},
        "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 15},
    }
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "control_hz": 80,
            "motor": {"enabled": motor_enabled},
            "follower_state_hz": 60,
            "recording": {"buffer_seconds": 0.5},
            "cameras": {"profiles": profiles},
        },
    )

    frames = []
    env.on_frame = frames.append
    env.start()
    try:
        _wait_until(lambda: env.health()["ready"])
        env.robot_capture_start()
        _wait_until(lambda: env._recorder.active)
        _wait_until(lambda: len(collector.states) >= 2 and len(collector.images) >= 2)
        env.robot_capture_end()
        _wait_until(collector.finished.is_set)
    finally:
        env.stop()

    assert robot.control_hz == 80
    assert robot.camera_profiles == profiles
    assert robot.step_count > robot.image_counts["head"] > robot.image_counts["wrist"]
    assert robot.state_count > robot.image_counts["wrist"]
    assert collector.states
    assert collector.images
    assert all(set(event["timestamps_ns"]) == {"observations/qpos", "action"} for event in collector.states)
    assert all(
        set(event["timestamps_ns"]) == {next(key for key in event if key.startswith("observations/images/"))}
        for event in collector.images
    )
    assert all(event["timestamp_metadata"] for event in collector.images)
    for event in [*collector.states, *collector.images]:
        for topic, stamp in event["timestamps_ns"].items():
            offset = 1_000_000 if topic.startswith("observations/images/") else 0
            assert event["timestamp_metadata"][topic]["capture_start_ns"] == stamp - offset
    assert frames
    assert all(RECORDING_ONLY_KEYS.isdisjoint(frame) for frame in frames + collector.images)
    for state in collector.states:
        if motor_enabled:
            assert RECORDING_ONLY_KEYS.issubset(state)
            for key, value in robot.recording_only.items():
                np.testing.assert_array_equal(state[key], value)
        else:
            assert RECORDING_ONLY_KEYS.isdisjoint(state)
    assert env._recorder.capacities == {"state": 30, "image:head": 13, "image:wrist": 8}
    assert env._recorder.status()["phase"] == "completed"
    assert robot.ready is False


def test_multirate_default_state_rate_does_not_exceed_control_rate(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}

    env = BaseEnv(
        _Robot(),
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "control_hz": 20,
            "cameras": {"profiles": {"head": profile, "wrist": profile}},
        },
    )

    assert env.HZ == 20
    assert env.STATE_HZ == 20
    assert env.LEADER_HZ == 20
    assert env.stream_config["control_hz"] == 20
    assert env.stream_config["follower_state_hz"] == 20
    assert env.stream_config["leader_read_hz"] == 20
    assert env.stream_config["observation_hz"] == 30
    assert env.robot.motor_telemetry_enabled is False


def test_motor_stream_is_configured_before_collector_layout(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()

    BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)}, {"motor": {"enabled": True}})

    assert robot.motor_telemetry_enabled is True
    assert collector.state_layout["motor_enabled"] is True


def test_disabled_streams_do_not_apply_unvalidated_camera_profiles(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()

    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": False,
            "cameras": {"profiles": {"unexpected": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}}},
        },
    )

    assert env.multirate is False
    assert robot.camera_profiles is None


def test_compatibility_mode_uses_one_complete_event_for_collect_only_collector(tmp_path, monkeypatch):
    collector = _LegacyCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "legacy", "save_dir": str(tmp_path)})
    observation = {
        "observations/qpos": [1.0],
        "action": [2.0],
        "observations/images/head": "head",
        "observations/images/wrist": "wrist",
        "timestamp": 1.0,
    }
    env.capturing = True
    env.observation = observation

    env._update_capture(observation)
    env.capturing = False
    env._finish_capture_if_needed()
    env._recorder.finish()
    env._reconcile_recorder_finalization()

    assert collector.observations == [observation]
    assert env._recorder.status()["last_summary"]["accepted"] == {"state": 1}


def test_capture_status_does_not_publish_recording_signal_layouts(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    collector.meta = {"operator": "test", "signal_layouts": {"private": {}}, "recording": {}}
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    status = env.capture_status()
    assert status["meta"] == {"operator": "test"}
    assert status["recording"] == env._recorder.status()
    assert "signal_layouts" in collector.meta


@pytest.mark.parametrize("motor_enabled", [False, True])
def test_compatibility_runtime_samples_state_and_publishes_capture(tmp_path, monkeypatch, motor_enabled):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.recording_only = {
        "observations/joint_velocity": np.asarray([1.0]),
        "observations/torque": np.asarray([2.0]),
        "observations/tau_ff": np.asarray([3.0]),
    }
    env = BaseEnv(
        robot, {"type": "act_mcap", "save_dir": str(tmp_path)}, stream_config={"motor": {"enabled": motor_enabled}}
    )
    frames = []
    env.on_frame = frames.append

    env.start()
    try:
        _wait_until(lambda: len(frames) >= 2)
        runtime_health = env.health()
        env.robot_capture_start()
        _wait_until(lambda: bool(collector.states) and bool(collector.images))
    finally:
        env.stop()

    assert robot.state_count == robot.step_count
    assert all(RECORDING_ONLY_KEYS.isdisjoint(frame) for frame in frames)
    if motor_enabled:
        assert RECORDING_ONLY_KEYS.issubset(collector.states[0])
    else:
        assert all(RECORDING_ONLY_KEYS.isdisjoint(frame) for frame in collector.states)
    assert all(RECORDING_ONLY_KEYS.isdisjoint(frame) for frame in collector.images)
    assert collector.state_layout["recording_only"] is True
    assert collector.finished.is_set()
    assert collector.cancelled.is_set() is False
    assert all("timestamps_ns" not in event for event in collector.states)
    assert all("timestamps_ns" not in event and "timestamp_metadata" not in event for event in collector.images)
    assert runtime_health["streams"]["measured_state_hz"] is not None
    assert runtime_health["streams"]["measured_observation_hz"] is not None
    assert all(camera["measured_hz"] is not None for camera in runtime_health["streams"]["cameras"].values())


@pytest.mark.parametrize("multirate", [False, True])
def test_restart_clears_cached_observation_before_first_new_state(tmp_path, monkeypatch, multirate):
    monkeypatch.setattr(env_module, "get_collector", lambda _config: _Collector(tmp_path))
    monkeypatch.setattr(env_module.threading, "Thread", _IdleThread)
    robot = _Robot()
    profiles = {name: {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30} for name in robot.IMAGE_NAMES}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": multirate, "cameras": {"profiles": profiles}},
    )
    for _ in range(2):
        robot.sample_state()
        env.observation = robot.build_observation()
        env.start()
        try:
            assert robot.latest_state is None
            assert env.observation == {}
            assert robot.build_observation_pair() == (None, None)
            robot.sample_state()
            assert robot.build_observation_pair()[0] is not None
        finally:
            env.stop()


def test_restart_clears_stream_metrics_before_workers_produce_samples(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profiles = {
        "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
        "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
    }
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": profiles}},
    )

    env.start()
    _wait_until(
        lambda: (
            env.health()["streams"]["measured_state_hz"] is not None
            and env.health()["streams"]["measured_observation_hz"] is not None
            and all(camera["measured_hz"] is not None for camera in env.health()["streams"]["cameras"].values())
        )
    )
    env.stop()
    with env._metrics_lock:
        assert env._control_periods

    monkeypatch.setattr(env_module.threading, "Thread", _IdleThread)
    env.start()
    try:
        health = env.health()
        with env._metrics_lock:
            assert not env._control_periods
            assert env._control_prev_t == 0.0
        assert health["streams"]["measured_state_hz"] is None
        assert health["streams"]["state_last_sample_age_s"] is None
        assert health["streams"]["measured_observation_hz"] is None
        assert health["streams"]["observation_last_sample_age_s"] is None
        assert all(camera["measured_hz"] is None for camera in health["streams"]["cameras"].values())
        assert all(camera["last_sample_age_s"] is None for camera in health["streams"]["cameras"].values())
    finally:
        env.stop()


def test_slow_observe_warning_labels_recent_success_metrics(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    messages = []
    monkeypatch.setattr(env_module, "debug_print", lambda _name, message, _level: messages.append(message))
    with env._metrics_lock:
        env._observe_periods.append(0.1)
        env._observe_prev_t = time.perf_counter() - 0.5

    env._warn_slow_observe(env.OBS_SLOW_FRAME_S)

    assert "recent successful cadence 10.0Hz" in messages[0]
    assert "last sample" in messages[0]


def test_slow_observe_warning_reports_no_successful_samples(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    messages = []
    monkeypatch.setattr(env_module, "debug_print", lambda _name, message, _level: messages.append(message))

    env._warn_slow_observe(env.OBS_SLOW_FRAME_S)

    assert "no successful observation samples" in messages[0]


def test_capture_sync_does_not_wait_for_timed_out_writer_cleanup(tmp_path, monkeypatch):
    collector = _BlockingStartCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    monkeypatch.setattr(recording_module, "START_TIMEOUT_SECONDS", 0.01)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    env.capturing = True

    try:
        with pytest.raises(TimeoutError, match="Recorder did not start"):
            env._start_capture_if_needed()
        assert collector.start_entered.is_set()
        assert env._episode_finalizing is True

        env.robot_capture_sync({"operator": "next"})
        started = time.monotonic()
        env._drain_capture_commands()

        assert time.monotonic() - started < 0.1
        assert env._deferred_capture_meta == {"operator": "next"}
    finally:
        collector.release_start.set()

    _wait_until(lambda: not env._recorder.settling)
    env._reconcile_recorder_finalization()
    assert env._episode_finalizing is False
    assert collector.meta["operator"] == "next"


def test_capture_sync_does_not_wait_for_failed_writer_cleanup(tmp_path, monkeypatch):
    collector = _BlockingFailureCleanupCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    env._recorder.start()
    env._episode_open = True
    env.capturing = True
    env._recorder.publish_state({"observations/qpos": [1], "action": [1]})
    assert collector.cleanup_entered.wait(1)

    try:
        env.robot_capture_sync({"operator": "next"})
        started = time.monotonic()
        env._drain_capture_commands()

        assert time.monotonic() - started < 0.1
        assert env._deferred_capture_meta == {"operator": "next"}
    finally:
        collector.release_cleanup.set()

    _wait_until(lambda: not env._recorder.settling)
    assert env._stop_failed_capture_if_needed() is True
    env._reconcile_recorder_finalization()
    assert env._episode_finalizing is False
    assert collector.meta["operator"] == "next"


def test_stop_honours_pending_capture_sync_and_cancel(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    robot.ready = True
    env._recorder.start()
    env._episode_open = True
    env.capturing = True
    env.robot_capture_sync({"operator": "shutdown"})
    env.robot_capture_cancel()

    env.stop()

    assert collector.meta["operator"] == "shutdown"
    assert collector.cancelled.is_set()
    assert collector.finished.is_set() is False
    assert env._recorder.status()["phase"] == "cancelled"


def test_multirate_samples_state_after_action_on_control_worker_and_limits_leader_reads(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)

    class CheckedRobot(_Robot):
        def __init__(self):
            super().__init__()
            self.calls_in_progress = 0
            self.max_calls_in_progress = 0
            self.calls_lock = threading.Lock()

        def _enter_sdk(self):
            with self.calls_lock:
                self.calls_in_progress += 1
                self.max_calls_in_progress = max(self.max_calls_in_progress, self.calls_in_progress)
            time.sleep(0.002)
            with self.calls_lock:
                self.calls_in_progress -= 1

        def step(self, *, refresh_teleop=True):
            self._enter_sdk()
            super().step(refresh_teleop=refresh_teleop)

        def _sample_state(self):
            self._enter_sdk()
            return super()._sample_state()

    robot = CheckedRobot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "control_hz": 100,
            "follower_state_hz": 100,
            "leader_read_hz": 30,
            "cameras": {"profiles": {"head": profile, "wrist": profile}},
        },
    )

    env.start()
    _wait_until(lambda: robot.step_count >= 3 and robot.state_count >= 3)
    env.stop()

    assert robot.max_calls_in_progress == 1
    assert robot.state_count == robot.step_count
    assert set(robot.step_thread_ids) == set(robot.state_thread_ids)
    assert robot.sampled_step_counts == list(range(1, robot.step_count + 1))
    refresh_count = sum(robot.teleop_refreshes)
    assert 0.2 <= refresh_count / robot.step_count <= 0.4


@pytest.mark.parametrize(
    ("field", "value"),
    [("follower_state_hz", 101), ("leader_read_hz", 101)],
)
def test_multirate_rejects_rates_above_control_hz(tmp_path, monkeypatch, field, value):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}

    with pytest.raises(ValueError, match=field):
        BaseEnv(
            _Robot(),
            {"type": "act_mcap", "save_dir": str(tmp_path)},
            {
                "enabled": True,
                "control_hz": 100,
                field: value,
                "cameras": {"profiles": {"head": profile, "wrist": profile}},
            },
        )


def test_multirate_rejects_robot_without_independent_camera_reader(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.INDEPENDENT_CAMERA_READS = False
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}

    with pytest.raises(ValueError, match="does not support independent camera reads"):
        BaseEnv(
            robot,
            {"type": "act_mcap", "save_dir": str(tmp_path)},
            {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
        )


def test_multirate_rejects_incomplete_camera_profile(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)

    with pytest.raises(ValueError, match=r"profiles\.head missing required keys: \['height', 'stream_fps', 'width'\]"):
        BaseEnv(
            _Robot(),
            {"type": "act_mcap", "save_dir": str(tmp_path)},
            {
                "enabled": True,
                "cameras": {
                    "profiles": {
                        "head": {"read_hz": 30},
                        "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    }
                },
            },
        )


def test_invalid_camera_read_hz_names_the_full_config_path(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    valid_profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    invalid_profile = {**valid_profile, "read_hz": 0}

    with pytest.raises(
        ValueError,
        match=r"streams\.cameras\.profiles\.head\.read_hz must be a positive number",
    ):
        BaseEnv(
            _Robot(),
            {"type": "act_mcap", "save_dir": str(tmp_path)},
            {
                "enabled": True,
                "cameras": {"profiles": {"head": invalid_profile, "wrist": valid_profile}},
            },
        )


@pytest.mark.parametrize("value", [[], "enabled", 1])
def test_streams_must_be_a_mapping(value):
    with pytest.raises(ValueError, match="streams must be a mapping"):
        BaseEnv(_Robot(), stream_config=value)


@pytest.mark.parametrize(
    ("config", "path"),
    [
        ({"recording": []}, "streams.recording"),
        ({"motor": []}, "streams.motor"),
        ({"cameras": []}, "streams.cameras"),
        ({"cameras": {"profiles": []}}, "streams.cameras.profiles"),
        ({"cameras": {"profiles": {"head": []}}}, "streams.cameras.profiles.head"),
    ],
)
def test_streams_nested_sections_must_be_mappings(config, path):
    with pytest.raises(ValueError, match=rf"{path} must be a mapping"):
        BaseEnv(_Robot(), stream_config=config)


@pytest.mark.parametrize("value", ["false", 0, 1, None])
def test_streams_enabled_must_be_a_bool(value):
    with pytest.raises(ValueError, match=r"streams\.enabled must be a bool"):
        BaseEnv(_Robot(), stream_config={"enabled": value})


@pytest.mark.parametrize("value", ["false", 0, 1, None])
def test_motor_stream_enabled_must_be_a_bool(value):
    with pytest.raises(ValueError, match=r"streams\.motor\.enabled must be a bool"):
        BaseEnv(_Robot(), stream_config={"motor": {"enabled": value}})


@pytest.mark.parametrize(
    ("config", "path"),
    [
        ({"contrl_hz": 100}, "streams"),
        ({"recording": {"buffers_seconds": 1}}, "streams.recording"),
        ({"motor": {"enable": True}}, "streams.motor"),
        ({"cameras": {"profile": {}}}, "streams.cameras"),
        (
            {
                "cameras": {
                    "profiles": {"head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30, "fps": 30}}
                }
            },
            "streams.cameras.profiles.head",
        ),
    ],
)
def test_streams_reject_unknown_keys(config, path):
    with pytest.raises(ValueError, match=rf"{path} contains unknown keys"):
        BaseEnv(_Robot(), stream_config=config)


@pytest.mark.parametrize("value", [True, False])
def test_positive_stream_numbers_reject_booleans(value):
    with pytest.raises(ValueError, match=r"streams\.control_hz must be a positive number"):
        BaseEnv._positive_number(value, "control_hz")


def test_compatibility_state_event_does_not_copy_images(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    env.observation = {
        "observations/qpos": [1.0],
        "action": [2.0],
        "timestamp": 1.0,
        "observations/images/head": np.zeros((4, 4, 3), dtype=np.uint8),
        "observations/images/wrist": np.zeros((4, 4, 3), dtype=np.uint8),
    }
    env.capturing = True

    env._update_capture(env.observation)
    env.capturing = False
    env._finish_capture_if_needed()
    env._recorder.finish()
    env._reconcile_recorder_finalization()

    assert collector.states == [{"observations/qpos": [1.0], "action": [2.0], "timestamp": 1.0}]
    assert set(collector.images[0]) == set(env.observation)


def test_camera_error_makes_health_unready_even_after_a_previous_frame(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {
                "profiles": {
                    "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                }
            },
        },
    )
    robot.ready = True
    env.loop_alive = env.state_alive = env.observe_alive = True
    env._camera_frames = {
        "head": {"color": "old-head"},
        "wrist": {"color": "old-wrist"},
    }
    env._camera_errors = {"head": "RuntimeError: disconnected"}
    with env._metrics_lock:
        env._state_prev_t = time.perf_counter()
        env._observe_prev_t = time.perf_counter()
    with env._camera_lock:
        env._camera_prev_t = {"head": time.perf_counter(), "wrist": time.perf_counter()}

    first_sample_health = env.health()
    assert first_sample_health["streams"]["measured_state_hz"] is None
    assert first_sample_health["streams"]["measured_observation_hz"] is None
    assert all(camera["measured_hz"] is None for camera in first_sample_health["streams"]["cameras"].values())
    assert first_sample_health["streams"]["state_last_sample_age_s"] is not None
    assert first_sample_health["streams"]["observation_last_sample_age_s"] is not None
    assert all(camera["last_sample_age_s"] is not None for camera in first_sample_health["streams"]["cameras"].values())

    with env._metrics_lock:
        env._state_periods.extend((0.01, 0.01))
        env._observe_periods.extend((0.05, 0.05))
    with env._camera_lock:
        env._camera_periods["head"].extend((0.04, 0.04))
        env._camera_periods["wrist"].extend((0.05, 0.05))

    health = env.health()

    assert health["ready"] is False
    assert health["last_error"] == "RuntimeError: disconnected"
    assert health["streams"]["camera_errors"] == {"head": "RuntimeError: disconnected"}
    assert health["streams"]["state_hz"] == 30.0
    assert health["streams"]["measured_state_hz"] == pytest.approx(100.0)
    assert health["streams"]["state_last_sample_age_s"] == pytest.approx(0.0, abs=0.01)
    assert health["streams"]["measured_observation_hz"] == pytest.approx(20.0)
    assert health["streams"]["observation_last_sample_age_s"] == pytest.approx(0.0, abs=0.01)
    assert health["streams"]["cameras"]["head"] | {"last_sample_age_s": 0.0} == {
        "stream_hz": 30.0,
        "read_hz": 30.0,
        "measured_hz": pytest.approx(25.0),
        "last_sample_age_s": 0.0,
        "error": "RuntimeError: disconnected",
    }
    assert health["streams"]["cameras"]["head"]["last_sample_age_s"] == pytest.approx(0.0, abs=0.01)
    assert health["streams"]["cameras"]["wrist"]["measured_hz"] == pytest.approx(20.0)


def test_state_sample_error_makes_health_unready_and_records_source_drop(tmp_path, monkeypatch):
    class FailingStateRobot(_Robot):
        def sample_state_event(self):
            raise OSError("feedback unavailable")

    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = FailingStateRobot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {"profiles": {"head": profile, "wrist": profile}},
        },
    )
    robot.ready = True
    env.observe_alive = True
    env._camera_frames = {
        "head": {"color": "old-head"},
        "wrist": {"color": "old-wrist"},
    }
    env._recorder.start()
    env._running = True
    control_thread = threading.Thread(target=env._control_loop)
    control_thread.start()

    try:
        _wait_until(lambda: env.state_error is not None)
        health = env.health()
    finally:
        env._running = False
        control_thread.join(1)

    summary = env._recorder.finish()
    assert control_thread.is_alive() is False
    assert health["ready"] is False
    assert health["last_error"] == "state sample failed: feedback unavailable"
    assert summary["dropped"]["state_source_error"] >= 1


def test_missing_multirate_state_timestamp_makes_health_unready_while_idle(tmp_path, monkeypatch):
    class MissingTimestampRobot(_Robot):
        omit_timestamps = False

        def sample_state_event(self):
            state = super().sample_state_event()
            if self.omit_timestamps:
                state.pop("timestamps_ns")
                state.pop("timestamp_metadata")
            return state

    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = MissingTimestampRobot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    robot.ready = True
    env.observe_alive = True
    env._camera_frames = {name: robot.get_observation_frame(name) for name in robot.IMAGE_NAMES}
    env._running = True
    control_thread = threading.Thread(target=env._control_loop)
    control_thread.start()

    try:
        _wait_until(lambda: env.health()["ready"])
        robot.omit_timestamps = True
        _wait_until(lambda: env.state_error is not None)
        health = env.health()
    finally:
        env._running = False
        control_thread.join(1)

    assert control_thread.is_alive() is False
    assert health["ready"] is False
    assert health["last_error"] == "state sample failed: multirate state event must provide timestamps_ns"
    assert robot.latest_state is None
    assert env._recorder.status()["dropped"] == {}


def test_multirate_health_waits_for_first_valid_state_event(tmp_path, monkeypatch):
    class BlockingStateRobot(_Robot):
        def __init__(self):
            super().__init__()
            self.sample_started = threading.Event()
            self.release_sample = threading.Event()

        def sample_state_event(self):
            self.sample_started.set()
            assert self.release_sample.wait(1)
            return super().sample_state_event()

    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = BlockingStateRobot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    robot.ready = True
    env.observe_alive = True
    env._camera_frames = {name: robot.get_observation_frame(name) for name in robot.IMAGE_NAMES}
    env._running = True
    control_thread = threading.Thread(target=env._control_loop)
    control_thread.start()

    try:
        assert robot.sample_started.wait(1)
        assert env.loop_alive is True
        assert env.state_alive is False
        assert env.health()["ready"] is False
        robot.release_sample.set()
        _wait_until(lambda: env.state_alive)
        assert env.health()["ready"] is True
    finally:
        robot.release_sample.set()
        env._running = False
        control_thread.join(1)

    assert control_thread.is_alive() is False


def test_state_publish_failure_does_not_stop_control_loop(tmp_path, monkeypatch):
    class FailingCopy:
        def __deepcopy__(self, _memo):
            raise OSError("queue payload copy failed")

    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {"profiles": {"head": profile, "wrist": profile}},
        },
    )
    env._recorder.start()
    sample_count = 0
    sample = robot.sample_state_event

    def sample_state_event():
        nonlocal sample_count
        sample_count += 1
        state = sample()
        if sample_count == 1:
            state["observations/qpos"] = FailingCopy()
        else:
            env._running = False
        return state

    monkeypatch.setattr(robot, "sample_state_event", sample_state_event)
    env._running = True
    env._control_loop()
    summary = env._recorder.finish()

    assert sample_count == 2
    assert len(env._state_periods) == 1
    assert env.health()["streams"]["measured_state_hz"] is not None
    assert env.last_error == "recording state publish failed: OSError: queue payload copy failed"
    assert summary["accepted"] == {"state": 1}
    assert summary["dropped"] == {"state_publish_error": 1}
    assert summary["data_loss"] is True


def test_recorder_start_failure_stops_capture_without_retry(tmp_path, monkeypatch):
    collector = _FailingStartCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.latest_state = {"observations/qpos": [1], "action": [1]}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {
                "profiles": {
                    "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                }
            },
        },
    )
    env._camera_frames = {name: robot.get_observation_frame(name) for name in robot.IMAGE_NAMES}
    env.capturing = True

    with pytest.raises(RuntimeError, match="permission denied"):
        env.step_observe()
    env.step_observe()

    assert collector.start_calls == 1
    assert env.capturing is False
    assert env._episode_open is False
    assert env.last_error == "recording failed to start: OSError: permission denied"
    assert env._recorder.status()["phase"] == "failed"


def test_multirate_capture_starts_before_all_camera_first_frames(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(
        _Robot(),
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {
                "profiles": {
                    "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                }
            },
        },
    )
    env.capturing = True

    env.step_observe()

    assert env._camera_frames == {}
    assert env._episode_open is True
    assert env._recorder.active is True
    env._cancel_capture()


@pytest.mark.parametrize("recording", [False, True])
@pytest.mark.parametrize("cached", [False, True])
@pytest.mark.parametrize(
    "bad_frame",
    [{}, {"color": None}, {"color": "missing-time"}, {"color": "invalid-time", "timestamp_ns": "bad"}],
)
def test_invalid_camera_payload_does_not_replace_cache(tmp_path, monkeypatch, recording, cached, bad_frame):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 1000}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    good_frame = {"color": "cached", "timestamp_ns": time.time_ns()}
    if cached:
        env._camera_frames["head"] = good_frame
    if recording:
        env._recorder.start()

    def read_once(_name):
        env._running = False
        return bad_frame

    monkeypatch.setattr(robot, "get_observation_frame", read_once)
    try:
        env._running = True
        env._camera_loop("head", profile)
        assert env._camera_frames == ({"head": good_frame} if cached else {})
        assert env._camera_prev_t["head"] == 0
        assert not env._camera_periods["head"]
        assert env.health()["streams"]["cameras"]["head"]["error"] is not None
        assert not collector.images
        if recording:
            assert env._recorder.status()["accepted"] == {}
        bad_frame = good_frame
        env._running = True
        env._camera_loop("head", profile)
        assert env._camera_frames["head"] == {"color": good_frame["color"]}
        assert env._camera_prev_t["head"] > 0
        assert env.health()["streams"]["cameras"]["head"]["error"] is None
    finally:
        if recording:
            summary = env._recorder.finish()
    if recording:
        assert summary["dropped"] == {"image:head_source_error": 1}
        assert summary["accepted"] == {"image:head": 1}


def test_camera_source_failure_is_kept_in_episode_loss_summary(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {
                "profiles": {
                    "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                }
            },
        },
    )
    env._recorder.start()
    env._running = True

    def fail_once(_name):
        env._running = False
        raise OSError("camera disconnected")

    monkeypatch.setattr(robot, "get_observation_frame", fail_once)
    env._camera_loop("head", robot.camera_profiles["head"])
    summary = env._recorder.finish()

    assert summary["dropped"] == {"image:head_source_error": 1}
    assert summary["data_loss"] is True


@pytest.mark.parametrize("assembly_failure", [False, True])
def test_camera_publish_failure_is_not_reported_as_a_camera_source_error(tmp_path, monkeypatch, assembly_failure):
    class FailingCopy:
        def __deepcopy__(self, _memo):
            raise OSError("queue payload copy failed")

    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {
                "profiles": {
                    "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                }
            },
        },
    )
    env._recorder.start()
    env._running = True

    def read_once(name):
        env._running = False
        if assembly_failure:
            return {"color": FailingCopy()}
        return {"color": FailingCopy(), "timestamp_ns": time.time_ns(), "timestamps_ns": {}}

    monkeypatch.setattr(robot, "get_observation_frame", read_once)
    env._camera_loop("head", robot.camera_profiles["head"])
    summary = env._recorder.cancel()

    if assembly_failure:
        assert "head" not in env._camera_frames
        expected_error = "camera event assembly failed for head: ValueError: "
        expected_error += "camera frame 'head' is missing a capture timestamp"
        assert env._camera_errors["head"] == expected_error
        assert env.last_error is None
        assert summary["dropped"] == {"image:head_source_error": 1}
    else:
        assert isinstance(env._camera_frames["head"]["color"], FailingCopy)
        assert env._camera_errors == {}
        assert env.last_error == "recording image publish failed for head: OSError: queue payload copy failed"
        assert summary["dropped"] == {"image:head_publish_error": 1}
    assert summary["data_loss"] is True


@pytest.mark.parametrize("recording", [False, True])
@pytest.mark.parametrize("valid", [False, True])
def test_first_camera_frame_is_not_ready_until_assembly_finishes(tmp_path, monkeypatch, recording, valid):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 1000}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    robot.ready = True
    env.loop_alive = env.state_alive = env.observe_alive = True
    env._camera_frames["wrist"] = {"color": "wrist", "timestamp_ns": time.time_ns()}
    frame = {"color": "head"}
    if valid:
        frame["timestamp_ns"] = time.time_ns()
    states_during_assembly = []
    states_during_publish = []
    assemble = robot.frames_observation
    publish = env._recorder.publish_image

    def read_once(_name):
        env._running = False
        return frame

    def assemble_with_health(frames):
        states_during_assembly.append(env.health()["ready"])
        return assemble(frames)

    def publish_with_health(event, *, name, admission):
        states_during_publish.append(env.health()["ready"])
        return publish(event, name=name, admission=admission)

    monkeypatch.setattr(robot, "get_observation_frame", read_once)
    monkeypatch.setattr(robot, "frames_observation", assemble_with_health)
    monkeypatch.setattr(env._recorder, "publish_image", publish_with_health)
    if recording:
        env._recorder.start()
    try:
        env._running = True
        env._camera_loop("head", profile)
        assert states_during_assembly == [False]
        assert states_during_publish == ([True] if valid and recording else [])
        assert env.health()["ready"] is valid
        assert (env._camera_frames.get("head") == {"color": frame["color"]}) is valid
    finally:
        if recording:
            summary = env._recorder.finish()
    if recording:
        assert summary["dropped"] == ({} if valid else {"image:head_source_error": 1})


def test_camera_loop_rejects_custom_assembly_that_drops_source_time(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 1000}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    get_observation_frame = robot.get_observation_frame

    def read_once(_name):
        env._running = False
        return get_observation_frame("head")

    monkeypatch.setattr(robot, "get_observation_frame", read_once)
    monkeypatch.setattr(
        robot,
        "frames_observation",
        lambda frames: {"observations/images/head": frames["head"]["color"]},
    )
    env._recorder.start()
    env._running = True
    env._camera_loop("head", profile)
    summary = env._recorder.finish()

    assert "head" not in env._camera_frames
    assert "must provide timestamps_ns" in env._camera_errors["head"]
    assert collector.images == []
    assert summary["dropped"] == {"image:head_source_error": 1}
    assert summary["data_loss"] is True


def test_camera_assembly_error_preserves_cache_and_recovers_without_clearing_other_errors(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.sample_state_event()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 1000}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    env._recorder.start()
    env.last_error = "unrelated persistent error"
    env._camera_errors["wrist"] = "wrist unavailable"
    cached_frame = {"color": "cached", "timestamp_ns": time.time_ns()}
    env._camera_frames["head"] = cached_frame
    frame = {"color": "preview-only"}

    def read_once(_name):
        env._running = False
        return frame

    monkeypatch.setattr(robot, "get_observation_frame", read_once)
    try:
        env._running = True
        env._camera_loop("head", profile)
        assert "assembly failed" in env.health()["streams"]["cameras"]["head"]["error"]
        preview = robot.build_observation(env._camera_frames)
        assert env._camera_frames["head"] is cached_frame
        assert preview["observations/images/head"] == "cached"
        assert "timestamps_ns" not in preview and "timestamp_metadata" not in preview
        frame = {"color": "valid", "timestamp_ns": time.time_ns()}
        assemble = robot.frames_observation

        def assemble_after_failure(frames):
            assert "assembly failed" in env.health()["streams"]["cameras"]["head"]["error"]
            return assemble(frames)

        monkeypatch.setattr(robot, "frames_observation", assemble_after_failure)
        env._running = True
        env._camera_loop("head", profile)
        assert env.health()["streams"]["cameras"]["head"]["error"] is None
        assert env._camera_errors == {"wrist": "wrist unavailable"}
        assert env.last_error == "unrelated persistent error"
        assert env._camera_frames["head"] == {"color": "valid"}
        frame["color"] = None
        assert robot.build_observation(env._camera_frames)["observations/images/head"] == "valid"
    finally:
        summary = env._recorder.finish()
    assert summary["dropped"] == {"image:head_source_error": 1}
    assert summary["data_loss"] is True
    assert len(collector.images) == 1


def test_camera_loop_updates_frequency_metrics_after_two_successful_reads(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 1000}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "cameras": {"profiles": {"head": profile, "wrist": profile}}},
    )
    reads = 0

    def read_twice(_name):
        nonlocal reads
        reads += 1
        if reads == 2:
            env._running = False
        return {"color": f"frame-{reads}", "timestamp_ns": time.time_ns(), "timestamps_ns": {}}

    monkeypatch.setattr(robot, "get_observation_frame", read_twice)
    env._running = True
    env._camera_loop("head", profile)

    camera_health = env.health()["streams"]["cameras"]["head"]
    assert reads == 2
    assert len(env._camera_periods["head"]) == 1
    assert camera_health["measured_hz"] is not None
    assert camera_health["last_sample_age_s"] is not None


def test_async_recorder_failure_is_reconciled_without_valid_observation(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {
                "profiles": {
                    "head": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                    "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
                }
            },
        },
    )
    env.capturing = True
    env._episode_open = True
    env._recorder.error = "OSError: disk failed"

    env.step_observe()

    assert env.capturing is False
    assert env._episode_open is False
    assert env.last_error == "recording failed: OSError: disk failed"


def test_recorder_failure_after_seal_timeout_is_still_promoted(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    env._episode_open = False
    env._recorder.error = "OSError: json failed after timeout"

    env.step_observe()

    assert env.last_error == "recording failed: OSError: json failed after timeout"


def test_capture_finish_seals_without_blocking_preview(tmp_path, monkeypatch):
    collector = _BlockingFinishCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    env._recorder.start()
    env._episode_open = True
    env.capturing = False

    started = time.monotonic()
    env._finish_capture_if_needed()

    assert time.monotonic() - started < 0.1
    assert collector.finish_entered.wait(1)
    assert env._episode_finalizing is True
    assert env._recorder.settling is True
    env.robot_capture_sync({"operator": "next"})
    sync_started = time.monotonic()
    env._drain_capture_commands()
    assert time.monotonic() - sync_started < 0.1
    assert env._deferred_capture_meta == {"operator": "next"}

    collector.release_finish.set()
    _wait_until(lambda: not env._recorder.settling)
    env._reconcile_recorder_finalization()
    assert env._episode_finalizing is False
    assert collector.meta["operator"] == "next"


def test_start_rolls_back_started_workers_when_later_worker_fails(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {
            "enabled": True,
            "cameras": {"profiles": {"head": profile, "wrist": profile}},
        },
    )
    original_start = threading.Thread.start

    def fail_observe_start(thread):
        if thread.name.endswith("-observe"):
            raise RuntimeError("cannot start observe worker")
        return original_start(thread)

    monkeypatch.setattr(threading.Thread, "start", fail_observe_start)

    with pytest.raises(RuntimeError, match="cannot start observe worker"):
        env.start()

    assert env._running is False
    assert robot.ready is False
    assert env._control_thread is None
    assert env._observe_thread is None
    assert env._camera_threads == {}


def test_camera_profile_size_must_match_robot_shared_memory_shape(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    profiles = {
        "head": {"width": 1280, "height": 720, "stream_fps": 30, "read_hz": 30},
        "wrist": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30},
    }

    with pytest.raises(ValueError, match="head.*must match robot IMAGES"):
        BaseEnv(
            _Robot(),
            {"type": "act_mcap", "save_dir": str(tmp_path)},
            {"enabled": True, "cameras": {"profiles": profiles}},
        )


def test_cancel_backend_failure_is_promoted_to_env_error(tmp_path, monkeypatch):
    collector = _FailingCancelCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    env.capturing = True
    env._recorder.start()
    env._episode_open = True

    env.capturing = False
    env._cancel_capture()
    env._recorder.cancel()
    env._reconcile_recorder_finalization()

    assert env._episode_open is False
    assert env.last_error == "recording failed: OSError: delete failed"


def test_cancel_backend_cleanup_is_not_retried_on_observation_thread(tmp_path, monkeypatch):
    collector = _TransientFailingCancelCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    env = BaseEnv(_Robot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    env.capturing = True
    env._recorder.start()
    env._episode_open = True

    env.capturing = False
    env._cancel_capture()
    _wait_until(lambda: not env._recorder.settling)
    env._reconcile_recorder_finalization()

    assert collector.cancel_calls == 2
    assert collector.cancelled.is_set() is False
    assert env.last_error == "recording failed: OSError: delete failed"


def test_stop_refuses_to_disconnect_while_hardware_worker_is_alive(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    robot.ready = True
    env._control_thread = _StuckThread()

    with pytest.raises(TimeoutError, match="control"):
        env.stop()

    assert robot.ready is True
    with pytest.raises(RuntimeError, match="retry stop"):
        env.start()


def test_stop_defers_capture_terminal_action_until_observe_worker_exits(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    robot.ready = True
    env._recorder.start()
    env._episode_open = True
    env.capturing = True
    env.robot_capture_cancel()
    env._observe_thread = _StuckThread()

    with pytest.raises(TimeoutError, match="observe"):
        env.stop()

    assert env._episode_open is True
    assert env._recorder.active is True
    assert collector.finished.is_set() is False
    assert collector.cancelled.is_set() is False

    env._observe_thread = None
    env.stop()

    assert collector.cancelled.is_set()
    assert collector.finished.is_set() is False
    assert robot.ready is False


def test_stop_bounds_recorder_wait_and_requires_retry_before_restart(tmp_path, monkeypatch):
    collector = _BlockingFinishCollector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    env.RECORDER_STOP_TIMEOUT_S = 0.01
    robot.ready = True
    env._recorder.start()
    env._episode_open = True

    with pytest.raises(TimeoutError, match="recorder"):
        env.stop()

    assert env._episode_finalizing is True
    assert robot.ready is True
    with pytest.raises(RuntimeError, match="retry stop"):
        env.start()

    collector.release_finish.set()
    _wait_until(lambda: not env._recorder.settling)
    env.stop()

    assert env._episode_finalizing is False
    assert robot.ready is False


def test_stop_meta_flush_failure_requires_retry_before_restart(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    robot.ready = True
    env._episode_finalizing = True
    env._deferred_capture_meta = {"operator": "next"}
    original_set_meta = env._recorder.set_meta

    def fail_set_meta(_payload):
        raise OSError("metadata unavailable")

    monkeypatch.setattr(env._recorder, "set_meta", fail_set_meta)
    with pytest.raises(OSError, match="metadata unavailable"):
        env.stop()

    assert env._episode_finalizing is True
    assert env._deferred_capture_meta == {"operator": "next"}
    assert robot.ready is True
    with pytest.raises(RuntimeError, match="retry stop"):
        env.start()

    monkeypatch.setattr(env._recorder, "set_meta", original_set_meta)
    env.stop()

    assert env._episode_finalizing is False
    assert env._deferred_capture_meta == {}
    assert collector.meta["operator"] == "next"
    assert robot.ready is False


@pytest.mark.parametrize("value", [True, 0, 101, 90.0, "90"])
def test_invalid_jpeg_quality_is_rejected(tmp_path, value):
    with pytest.raises(ValueError, match="jpeg_quality"):
        ActMcapCollector({"save_dir": str(tmp_path), "jpeg_quality": value})


def test_jpeg_quality_is_passed_to_encoder(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path), "jpeg_quality": 87})
    encoded = np.array([1, 2, 3], dtype=np.uint8)
    call = {}

    def fake_imencode(extension, image, params):
        call.update(extension=extension, image=image, params=params)
        return True, encoded

    monkeypatch.setattr(cv2, "imencode", fake_imencode)

    result = collector._image_to_jpeg(np.zeros((2, 2, 3), dtype=np.uint8))

    assert result == encoded.tobytes()
    assert call["extension"] == ".jpg"
    assert call["params"] == [cv2.IMWRITE_JPEG_QUALITY, 87]
