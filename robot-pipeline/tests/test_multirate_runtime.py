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
        self.start_count = 0

    def start(self):
        self.start_count += 1

    def collect_state(self, payload):
        self.states.append(payload)

    def collect_images(self, payload):
        self.images.append(payload)

    def set_meta(self, payload):
        self.meta.update(payload)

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
        self.step_count = 0
        self.state_count = 0
        self.step_thread_ids = []
        self.state_thread_ids = []
        self.teleop_refreshes = []
        self.sampled_step_counts = []
        self.image_counts = {name: 0 for name in self.IMAGE_NAMES}
        self.latest_state = None
        self.master_sample = None

    def configure_control_hz(self, value):
        self.control_hz = float(value)

    def configure_camera_profiles(self, profiles):
        self.camera_profiles = dict(profiles)

    def state_layout(self):
        return {"state_layout": "joint+gripper"}

    def connect(self):
        self.ready = True

    def disconnect(self):
        self.ready = False

    def step(self, *, refresh_teleop=True):
        self.step_count += 1
        self.step_thread_ids.append(threading.get_ident())
        self.teleop_refreshes.append(bool(refresh_teleop))

    def sample_state(self):
        self.state_count += 1
        self.state_thread_ids.append(threading.get_ident())
        self.sampled_step_counts.append(self.step_count)
        self.latest_state = {"observations/qpos": [self.state_count], "action": [self.step_count]}
        return self.latest_state

    def sample_state_event(self):
        stamp = time.time_ns()
        state = self.sample_state()
        state["timestamps_ns"] = {"observations/qpos": stamp, "action": stamp}
        return state

    def invalidate_motion_state(self):
        self.latest_state = None

    def teleop_master_sample(self):
        return self.master_sample if self.teleop_enabled else None

    def get_observation_frame(self, name):
        self.image_counts[name] += 1
        stamp = time.time_ns()
        return {
            "color": f"{name}-{self.image_counts[name]}",
            "timestamp_ns": stamp,
            "timestamps_ns": {"color": stamp},
            "timestamp_metadata": {"color": {"source": "test_clock"}},
        }

    @staticmethod
    def frames_observation(frames):
        values = {f"observations/images/{name}": frame["color"] for name, frame in frames.items()}
        return {
            **values,
            "timestamps_ns": {
                f"observations/images/{name}": frame.get("timestamps_ns", {}).get("color", frame["timestamp_ns"])
                for name, frame in frames.items()
            },
            "timestamp_metadata": {
                f"observations/images/{name}": frame.get("timestamp_metadata", {}).get("color")
                for name, frame in frames.items()
                if frame.get("timestamp_metadata", {}).get("color") is not None
            },
        }

    @staticmethod
    def state_observation(observation):
        return {key: value for key, value in observation.items() if not key.startswith("observations/images/")}

    def build_observation(self, frames=None):
        if self.latest_state is None:
            return None
        if frames is None:
            return {
                **self.latest_state,
                **{f"observations/images/{name}": f"{name}-compat" for name in self.IMAGE_NAMES},
                "timestamp": time.time(),
            }
        images = self.frames_observation(frames)
        preview_state = {key: value for key, value in self.latest_state.items() if key != "timestamps_ns"}
        return {
            **preview_state,
            **{key: value for key, value in images.items() if key.startswith("observations/images/")},
            "timestamp": time.time(),
        }


class _StuckThread:
    def join(self, timeout=None):
        del timeout

    @staticmethod
    def is_alive():
        return True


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


def test_capture_skips_idle_head_before_opening_multistream_admission(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.teleop_enabled = True
    robot.master_sample = (np.zeros(2), np.ones(1))
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    env.robot_capture_start()
    env.step_observe()
    env.step_observe()

    assert env.capturing is True
    assert env._recorder.active is False
    assert collector.start_count == 0
    assert env.capture_status()["head_skip"] == {"skipped": 2}

    robot.master_sample = (np.array([0.06, 0.0]), np.ones(1))
    env.step_observe()

    assert env._recorder.active is True
    assert collector.start_count == 1
    assert env.capture_status()["head_skip"] is None
    assert env._recorder.publish_state({"observations/qpos": [1], "action": [1]}) is True
    assert env._recorder.publish_image({"observations/images/head": "frame"}, name="head") is True
    env.robot_capture_end()
    env.step_observe()
    _wait_until(collector.finished.is_set)
    assert collector.states == [{"observations/qpos": [1], "action": [1]}]
    assert collector.images == [{"observations/images/head": "frame"}]


def test_capture_ending_before_motion_writes_no_episode(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.teleop_enabled = True
    robot.master_sample = (np.zeros(2), np.ones(1))
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    env.robot_capture_start()
    env.step_observe()
    env.robot_capture_end()
    env.step_observe()

    assert collector.start_count == 0
    assert collector.finished.is_set() is False
    assert env.capture_status()["head_skip"] is None


@pytest.mark.parametrize(
    ("teleop_enabled", "head_skip_config"),
    [
        (True, {"enabled": False}),
        (False, {}),
    ],
)
def test_capture_head_skip_is_bypassed_when_not_applicable(tmp_path, monkeypatch, teleop_enabled, head_skip_config):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.teleop_enabled = teleop_enabled
    robot.master_sample = (np.zeros(2), np.ones(1))
    env = BaseEnv(
        robot,
        {
            "type": "act_mcap",
            "save_dir": str(tmp_path),
            "skip_until_motion": head_skip_config,
        },
    )

    env.robot_capture_start()
    env.step_observe()

    assert env._recorder.active is True
    assert collector.start_count == 1
    env._recorder.cancel()


@pytest.mark.parametrize("release", ["gripper", "teleop_off"])
def test_capture_head_skip_releases_for_gripper_motion_or_teleop_off(tmp_path, monkeypatch, release):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    robot.teleop_enabled = True
    robot.master_sample = (np.zeros(2), np.ones(1))
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    env.robot_capture_start()
    env.step_observe()
    assert env._recorder.active is False

    if release == "gripper":
        robot.master_sample = (np.zeros(2), np.array([0.9]))
    else:
        robot.teleop_enabled = False
    env.step_observe()

    assert env._recorder.active is True
    assert env.capture_status()["head_skip"] is None
    env._recorder.cancel()


@pytest.mark.parametrize(
    ("config", "message"),
    [
        ([], "must be a mapping"),
        ({"enabled": "yes"}, "enabled must be a boolean"),
        ({"joint_eps": 0}, "joint_eps must be a positive number"),
        ({"gripper_eps": float("nan")}, "gripper_eps must be a positive number"),
        ({"unexpected": 1}, "has unknown keys"),
    ],
)
def test_capture_head_skip_config_fails_fast(tmp_path, monkeypatch, config, message):
    monkeypatch.setattr(env_module, "get_collector", lambda _config: _Collector(tmp_path))

    with pytest.raises(ValueError, match=message):
        BaseEnv(
            _Robot(),
            {"type": "act_mcap", "save_dir": str(tmp_path), "skip_until_motion": config},
        )


def test_multirate_workers_capture_independent_streams_and_finish(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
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
            "follower_state_hz": 60,
            "recording": {"buffer_seconds": 0.5},
            "cameras": {"profiles": profiles},
        },
    )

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


def test_disabled_streams_are_rejected(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()

    with pytest.raises(ValueError, match="streams.enabled must be true"):
        BaseEnv(
            robot,
            {"type": "act_mcap", "save_dir": str(tmp_path)},
            {
                "enabled": False,
                "cameras": {"profiles": {"unexpected": {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}}},
            },
        )


def test_omitted_stream_config_uses_unified_runtime(tmp_path, monkeypatch):
    collector = _Collector(tmp_path)
    monkeypatch.setattr(env_module, "get_collector", lambda _config: collector)
    robot = _Robot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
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
    assert collector.finished.is_set()
    assert collector.cancelled.is_set() is False
    assert all("timestamps_ns" in event for event in collector.states)
    assert all("timestamps_ns" in event and "timestamp_metadata" in event for event in collector.images)
    assert runtime_health["streams"]["enabled"] is True
    assert runtime_health["streams"]["measured_state_hz"] is not None
    assert runtime_health["streams"]["measured_observation_hz"] is not None
    assert all(camera["measured_hz"] is not None for camera in runtime_health["streams"]["cameras"].values())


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

        def sample_state(self):
            self._enter_sdk()
            return super().sample_state()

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


def test_multirate_rejects_non_boolean_motor_telemetry_switch():
    with pytest.raises(ValueError, match=r"streams\.motor\.enabled must be a bool"):
        BaseEnv.validate_stream_config({"enabled": True, "motor": {"enabled": "yes"}})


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


@pytest.mark.parametrize(
    ("config", "path"),
    [
        ({"contrl_hz": 100}, "streams"),
        ({"recording": {"buffers_seconds": 1}}, "streams.recording"),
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
        def sample_state(self):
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

    def sample_state():
        nonlocal sample_count
        sample_count += 1
        if sample_count == 1:
            return {"observations/qpos": FailingCopy(), "action": [1]}
        env._running = False
        return {"observations/qpos": [2], "action": [2]}

    monkeypatch.setattr(robot, "sample_state", sample_state)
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


def test_camera_publish_failure_is_not_reported_as_a_camera_source_error(tmp_path, monkeypatch):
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
        return {"color": FailingCopy(), "timestamp_ns": time.time_ns(), "timestamps_ns": {}}

    monkeypatch.setattr(robot, "get_observation_frame", read_once)
    env._camera_loop("head", robot.camera_profiles["head"])
    summary = env._recorder.cancel()

    assert isinstance(env._camera_frames["head"]["color"], FailingCopy)
    assert env._camera_errors == {}
    assert env.last_error == "recording image publish failed for head: OSError: queue payload copy failed"
    assert summary["dropped"] == {"image:head_publish_error": 1}
    assert summary["data_loss"] is True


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
