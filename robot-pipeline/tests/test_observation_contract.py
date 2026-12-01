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

"""BaseRobot 观测组装契约。"""

import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest
from collector.mcap_collector import ActMcapCollector
from env import base_env as env_module
from env.base_env import BaseEnv
from fastapi.testclient import TestClient
from mcap_ros2.reader import read_ros2_messages
from robot import base_robot as robot_module
from robot.base_robot import BaseRobot, CameraReadError
from robot.test_robot import TestRobot as VirtualTestRobot
from server.contract_server import _robot_action_dims, _robot_observation_keys, _ShmPublisher, create_app


def _commit_now(commit):
    commit()


class _Robot(BaseRobot):
    JOINT = 2
    POSE = 6
    GRIPPER = 1

    def get_observation_joint(self):
        return np.array([1.0, 2.0])

    def get_observation_images(self):
        return []

    def get_observation_pose(self, joints=None):
        return np.arange(self.POSE, dtype=float)

    def get_observation_gripper(self):
        return np.asarray([0.5], dtype=float)


class _SevenJointRobot(_Robot):
    JOINT = 7

    def get_observation_joint(self):
        return np.arange(self.JOINT, dtype=float)


class _CameraFallbackRobot(_Robot):
    IMAGE_NAMES = ("head",)

    def get_observation_images(self):
        raise AssertionError("bulk camera read must not be used by a multirate worker")


class _PoseTargetRobot(_Robot):
    ACTION_SPACES = ("joint", "pose", "pose_delta", "gripper")

    def _prepare_target(self, values, kind, *, scope=None, seed=None):
        del kind, scope, seed
        return np.asarray(values, dtype=float)

    def get_target_pose(self, joints=None):
        self.target_pose_joints = None if joints is None else np.asarray(joints).copy()
        return np.arange(self.POSE, dtype=float) + 10.0


class _SingleArmRobot(BaseRobot):
    JOINT = 6
    GRIPPER = 1

    def __init__(self):
        super().__init__({"init_joint": [0.0] * self.JOINT, "init_gripper": [1.0]})
        self.applied = None

    def get_observation_joint(self):
        return np.zeros(self.JOINT)

    def get_observation_gripper(self):
        return np.ones(self.GRIPPER)

    def get_observation_images(self):
        return []

    def _apply_action(self, action):
        self.applied = action.copy()


class _CompatibilityCameraRobot(_SingleArmRobot):
    IMAGE_NAMES = ("head",)
    IMAGES = {"head": (2, 2)}

    def get_observation_images(self):
        return [np.zeros((2, 2, 3), dtype=np.uint8)]


class _FailingCompatibilityCameraRobot(_CompatibilityCameraRobot):
    fail_camera = True

    def get_observation_images(self):
        if self.fail_camera:
            raise CameraReadError("head", OSError("disconnected"))
        return super().get_observation_images()


class _MissingCompatibilityCameraRobot(_CompatibilityCameraRobot):
    def get_observation_images(self):
        return []


class _PartialCompatibilityCameraRobot(_CompatibilityCameraRobot):
    IMAGE_NAMES = ("head", "wrist")
    IMAGES = {"head": (2, 2), "wrist": (2, 2)}

    def get_observation_images(self):
        return [np.zeros((2, 2, 3), dtype=np.uint8)]


class _NonDefaultCompatibilityEnv(BaseEnv):
    HZ = 25.0


class _ControllerBackedRobot(BaseRobot):
    JOINT = 2
    GRIPPER = 1
    ARM_NAMES = ("left",)
    ARM_CONTROLLERS = {"left": "left_arm"}
    JOINTS_PER_ARM = 2

    def get_observation_joint(self):
        return self._read_joints()

    def get_observation_images(self):
        return []


class _StateController:
    def __init__(self, joint, gripper):
        self.joint = joint
        self.gripper = gripper

    def get_joint(self):
        return self.joint

    def get_gripper(self):
        return self.gripper


class _MotorController(_StateController):
    def __init__(self, *, offset=0.0):
        super().__init__(np.asarray([1.0, 2.0]) + offset, np.asarray([0.5]))
        self.ctrl_mode = "mit"
        self.last_tau_ff = np.asarray([0.3, 0.4]) + offset
        self.tau_ff_valid = True
        self.snapshot = SimpleNamespace(
            vel=np.asarray([0.1, 0.2]) + offset,
            tau=np.asarray([0.6, 0.7]) + offset,
        )
        self.snapshot_calls = 0

    def get_motor_telemetry_snapshot(self):
        self.snapshot_calls += 1
        return self.snapshot


class _MotorRobot(_ControllerBackedRobot):
    def __init__(self):
        super().__init__({"init_joint": [0.0, 0.0], "init_gripper": [0.0]})
        self.left_arm = _MotorController()
        self.controllers = {"left_arm": self.left_arm}


class _DualMotorRobot(_ControllerBackedRobot):
    JOINT = 4
    GRIPPER = 2
    ARM_NAMES = ("left", "right")
    ARM_CONTROLLERS = {"left": "left_arm", "right": "right_arm"}

    def __init__(self):
        super().__init__({"init_joint": [0.0] * self.JOINT, "init_gripper": [0.0] * self.GRIPPER})
        self.left_arm = _MotorController(offset=0.0)
        self.right_arm = _MotorController(offset=10.0)
        self.controllers = {"left_arm": self.left_arm, "right_arm": self.right_arm}


@pytest.mark.parametrize("sample_event", [False, True])
def test_build_observation_includes_timestamp_key(sample_event):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    sample = robot.sample_state_event if sample_event else robot.sample_state
    state = sample()

    observation = robot.build_observation()

    assert observation is not None
    assert observation[robot.KEY_QPOS].tolist() == [1.0, 2.0, 0.5]
    assert isinstance(observation[robot.KEY_TIMESTAMP], float)
    assert "timestamps_ns" not in observation
    assert "timestamp_metadata" not in observation
    assert ("timestamps_ns" in state) == sample_event
    assert ("timestamp_metadata" in state) == sample_event


@pytest.mark.parametrize("with_timestamps", [False, True])
def test_multirate_preview_omits_recorder_only_timestamps(with_timestamps):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    robot.sample_state_event()
    frame = {"color": np.zeros((2, 2, 3), dtype=np.uint8)}
    if with_timestamps:
        frame.update(
            {
                "timestamp_ns": 123,
                "timestamps_ns": {"color": 123},
                "timestamp_metadata": {"color": {"capture_start_ns": 123}},
            }
        )
    observation = robot.build_observation({"head": frame})

    assert observation is not None
    assert "observations/images/head" in observation
    assert "timestamps_ns" not in observation
    assert "timestamp_metadata" not in observation


def test_multirate_state_event_includes_one_source_timestamp(monkeypatch):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    order = []
    read_joints = robot.get_observation_joint
    monkeypatch.setattr("robot.base_robot.time.time_ns", lambda: order.append("clock") or 123)
    monkeypatch.setattr(robot, "get_observation_joint", lambda: order.append("read") or read_joints())

    state = robot.sample_state_event()

    assert order[:2] == ["clock", "read"]
    assert order.count("clock") == 1
    assert state["timestamps_ns"] == {robot.KEY_QPOS: 123, robot.KEY_ACTION: 123}
    assert state["timestamp_metadata"] == {
        robot.KEY_QPOS: {"capture_start_ns": 123},
        robot.KEY_ACTION: {"capture_start_ns": 123},
    }


def test_multirate_state_is_validated_before_preview_commit(monkeypatch):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    previous = {"previous": True}
    robot.motion_state = previous

    def reject_event(_event, _reference_ns):
        assert robot.motion_state is previous
        raise ValueError("invalid event")

    monkeypatch.setattr(BaseRobot, "_validate_state_event", reject_event)

    with pytest.raises(ValueError, match="invalid event"):
        robot.sample_state_event()

    assert robot.motion_state is None


def test_compatibility_observation_reports_per_camera_measured_frequency(monkeypatch, tmp_path):
    robot = _CompatibilityCameraRobot()
    robot.sample_state()
    disabled_profile = {"width": 640, "height": 480, "stream_fps": 60, "read_hz": 60}
    env = _NonDefaultCompatibilityEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": False, "cameras": {"profiles": {"head": disabled_profile}}},
    )
    timestamps = iter([10.0, 10.04, 10.05, 10.05])
    monkeypatch.setattr(env_module.time, "perf_counter", lambda: next(timestamps))

    env.step_observe()
    env.step_observe()
    streams = env.health()["streams"]

    assert streams["enabled"] is False
    assert streams["state_hz"] == env.HZ
    assert streams["leader_read_hz"] == env.HZ
    head = streams["cameras"]["head"]
    assert head["measured_hz"] == pytest.approx(25.0)
    assert {**head, "measured_hz": 25.0} == {
        "stream_hz": None,
        "read_hz": env.OBS_HZ,
        "measured_hz": 25.0,
        "last_sample_age_s": 0.01,
        "error": None,
    }


def test_compatibility_camera_error_is_reported_and_cleared_after_recovery(tmp_path):
    robot = _FailingCompatibilityCameraRobot()
    robot.sample_state()
    robot.ready = True
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    env.loop_alive = env.observe_alive = True

    with pytest.raises(CameraReadError, match="camera head read failed"):
        env.step_observe()

    failed = env.health()
    assert failed["ready"] is False
    assert failed["last_error"] == "OSError: disconnected"
    assert failed["streams"]["camera_errors"] == {"head": "OSError: disconnected"}
    assert failed["streams"]["cameras"]["head"]["error"] == "OSError: disconnected"

    robot.fail_camera = False
    env.step_observe()

    recovered = env.health()
    assert recovered["ready"] is True
    assert recovered["last_error"] is None
    assert recovered["streams"]["camera_errors"] == {}
    assert recovered["streams"]["cameras"]["head"]["error"] is None


def test_compatibility_missing_camera_sample_is_reported(tmp_path):
    robot = _MissingCompatibilityCameraRobot()
    robot.sample_state()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    env.step_observe()

    assert env.health()["streams"]["camera_errors"] == {"head": "camera sample missing from compatibility observation"}


def test_compatibility_partial_observation_does_not_clear_existing_camera_errors(tmp_path):
    robot = _PartialCompatibilityCameraRobot()
    robot.sample_state()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    env._camera_errors = {"head": "OSError: disconnected", "wrist": "OSError: disconnected"}
    env.observation = {"previous": "complete"}
    published = []
    env.on_frame = published.append

    env.step_observe()

    assert env.health()["streams"]["camera_errors"] == {
        "head": "OSError: disconnected",
        "wrist": "camera sample missing from compatibility observation",
    }
    assert env.observation == {"previous": "complete"}
    assert published == []
    assert env._camera_prev_t == {"head": 0.0, "wrist": 0.0}


def test_test_robot_compatibility_read_preserves_failing_camera_name():
    class _FailingSensor:
        def get_information(self):
            raise OSError("camera offline")

    robot = object.__new__(VirtualTestRobot)
    first_camera = robot.IMAGE_NAMES[0]
    robot.sensors = {first_camera: _FailingSensor()}

    with pytest.raises(CameraReadError, match=first_camera) as raised:
        robot.get_observation_images()

    assert raised.value.camera_name == first_camera
    assert isinstance(raised.value.cause, OSError)


def test_motor_telemetry_is_recorded_but_excluded_from_public_observation():
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)

    state = robot.sample_state()
    observation, recording = robot.build_observation_pair()

    assert recording is not None
    np.testing.assert_allclose(state[robot.KEY_JOINT_VELOCITY], [0.1, 0.2])
    np.testing.assert_allclose(state[robot.KEY_TORQUE], [0.6, 0.7])
    np.testing.assert_allclose(state[robot.KEY_TAU_FF], [0.3, 0.4])
    assert set(robot.RECORDING_ONLY_KEYS).isdisjoint(observation)
    assert set(robot.RECORDING_ONLY_KEYS).issubset(recording)
    np.testing.assert_array_equal(observation[robot.KEY_QPOS], recording[robot.KEY_QPOS])
    np.testing.assert_array_equal(observation[robot.KEY_ACTION], recording[robot.KEY_ACTION])
    np.testing.assert_array_equal(recording[robot.KEY_JOINT_VELOCITY], state[robot.KEY_JOINT_VELOCITY])
    np.testing.assert_array_equal(recording[robot.KEY_TORQUE], state[robot.KEY_TORQUE])
    np.testing.assert_array_equal(recording[robot.KEY_TAU_FF], state[robot.KEY_TAU_FF])
    assert observation[robot.KEY_TIMESTAMP] == recording[robot.KEY_TIMESTAMP]
    assert "signal_layouts" not in robot.state_layout()
    assert robot.recording_layout()["signal_layouts"][robot.KEY_TORQUE]["unit"] == "N·m"


def test_multirate_motor_preview_callback_excludes_recording_signals(tmp_path, monkeypatch):
    robot = _MotorRobot()
    robot.INDEPENDENT_CAMERA_READS = True  # 此替身无相机；允许构造多频 env 以检验真实观测组装。
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"enabled": True, "motor": {"enabled": True}},
    )
    frames = []
    env.on_frame = frames.append
    state = robot.sample_state_event()
    monkeypatch.setattr(robot, "build_observation_pair", lambda *_args: pytest.fail("multirate built recording view"))

    env.step_observe()
    observation = frames[0]

    assert env.observation is observation
    assert set(robot.RECORDING_ONLY_KEYS).issubset(state)
    assert set(robot.RECORDING_ONLY_KEYS).isdisjoint(observation)
    assert "timestamps_ns" not in observation
    assert "timestamp_metadata" not in observation
    np.testing.assert_array_equal(observation[robot.KEY_QPOS], state[robot.KEY_QPOS])


def test_invalidated_feedforward_omits_telemetry_until_recovered():
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    robot.left_arm.tau_ff_valid = False
    assert robot.get_motor_telemetry() is None
    assert robot.left_arm.snapshot_calls == 0
    robot.left_arm.tau_ff_valid = True
    assert robot.get_motor_telemetry() is not None


def test_disabled_motor_telemetry_does_not_read_or_declare_signals():
    robot = _MotorRobot()

    assert robot.get_motor_telemetry() is None
    state = robot.sample_state()

    assert robot.left_arm.snapshot_calls == 0
    assert set(robot.RECORDING_ONLY_KEYS).isdisjoint(state)
    assert "signal_layouts" not in robot.recording_layout()


def test_unsupported_motor_telemetry_warns_and_stays_disabled(monkeypatch):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    robot.configure_motor_telemetry(True)

    assert robot.motor_telemetry_enabled is False
    assert robot.get_motor_telemetry() is None
    assert any("unsupported" in str(message) for message in warnings)


@pytest.mark.parametrize(
    ("snapshot", "tau_ff"),
    [
        (None, np.asarray([0.3, 0.4])),
        (SimpleNamespace(vel=np.asarray([0.1, 0.2]), tau=np.asarray([0.6, 0.7])), None),
        (SimpleNamespace(vel=np.asarray([0.1]), tau=np.asarray([0.6, 0.7])), np.asarray([0.3, 0.4])),
        (SimpleNamespace(vel=np.asarray([0.1, np.nan]), tau=np.asarray([0.6, 0.7])), np.asarray([0.3, 0.4])),
        (SimpleNamespace(vel=np.asarray([0.1, 0.2]), tau=np.asarray([0.6, 0.7])), np.asarray([0.3])),
        (SimpleNamespace(vel=np.asarray([0.1, 0.2]), tau=np.asarray([0.6, 0.7])), np.asarray([0.3, np.nan])),
        (SimpleNamespace(vel=object(), tau=np.asarray([0.6, 0.7])), np.asarray([0.3, 0.4])),
        (SimpleNamespace(vel=np.asarray([0.1, 0.2])), np.asarray([0.3, 0.4])),
    ],
)
def test_invalid_motor_snapshot_omits_complete_telemetry_group(snapshot, tau_ff):
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    assert set(robot.RECORDING_ONLY_KEYS).issubset(robot.sample_state())
    robot.left_arm.snapshot = snapshot
    robot.left_arm.last_tau_ff = tau_ff
    robot.left_arm.joint = np.asarray([3.0, 4.0])
    robot.action = np.asarray([7.0, 8.0, 0.7])

    state = robot.sample_state()

    np.testing.assert_array_equal(state[robot.KEY_QPOS], [3.0, 4.0, 0.5])
    np.testing.assert_array_equal(state[robot.KEY_ACTION], [7.0, 8.0, 0.7])
    np.testing.assert_array_equal(robot.motion_state[robot.KEY_QPOS], state[robot.KEY_QPOS])
    np.testing.assert_array_equal(robot.motion_state[robot.KEY_ACTION], state[robot.KEY_ACTION])
    assert robot.KEY_JOINT_VELOCITY not in state
    assert robot.KEY_TORQUE not in state
    assert robot.KEY_TAU_FF not in state


def test_dual_arm_motor_telemetry_uses_declared_arm_order():
    robot = _DualMotorRobot()
    robot.configure_motor_telemetry(True)

    state = robot.sample_state()

    np.testing.assert_allclose(state[robot.KEY_JOINT_VELOCITY], [0.1, 0.2, 10.1, 10.2])
    np.testing.assert_allclose(state[robot.KEY_TORQUE], [0.6, 0.7, 10.6, 10.7])
    np.testing.assert_allclose(state[robot.KEY_TAU_FF], [0.3, 0.4, 10.3, 10.4])


def test_observe_debug_does_not_expose_recording_signal_layouts(monkeypatch):
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    env = SimpleNamespace(
        robot=robot,
        start=lambda: None,
        stop=lambda: None,
        health=lambda: {"ready": True},
    )
    writer = SimpleNamespace(write=lambda **_values: None)
    monkeypatch.setattr(_ShmPublisher, "_create_writer", lambda _self: writer)
    app = create_app(env)

    robot.sample_state()
    observation = robot.build_observation()
    env.on_frame(observation)
    observe = next(route.endpoint for route in app.routes if getattr(route, "path", None) == "/observe")

    assert "signal_layouts" not in observe()["state_layout"]


def test_motor_telemetry_skips_hardware_snapshot_outside_mit_mode():
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    robot.left_arm.ctrl_mode = "joint"

    state = robot.sample_state()

    assert robot.KEY_JOINT_VELOCITY not in state
    assert robot.KEY_TORQUE not in state
    assert robot.KEY_TAU_FF not in state
    assert robot.left_arm.snapshot_calls == 0


def test_motor_telemetry_warning_is_rate_limited_across_recovery(monkeypatch):
    robot = _MotorRobot()
    now = [0.0]
    monkeypatch.setattr("robot.base_robot.time.monotonic", lambda: now[0])
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))
    robot.configure_motor_telemetry(True)
    robot.left_arm.last_tau_ff = None
    robot.left_arm.tau_ff_valid = False

    robot.sample_state()
    robot.sample_state()

    assert len(warnings) == 1
    assert "MIT feed-forward command is not valid" in str(warnings[0])
    assert warnings[0][-1] == "WARNING"

    robot.left_arm.last_tau_ff = np.asarray([0.3, 0.4])
    robot.left_arm.tau_ff_valid = True
    assert robot.KEY_TAU_FF in robot.sample_state()
    robot.left_arm.last_tau_ff = None
    robot.left_arm.tau_ff_valid = False
    robot.sample_state()

    assert len(warnings) == 1
    now[0] = 5.0
    robot.sample_state()

    assert len(warnings) == 2


def test_motor_telemetry_alternating_failures_share_warning_limit(monkeypatch):
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    snapshot = robot.left_arm.snapshot
    warnings = []
    now = [0.0]
    monkeypatch.setattr("robot.base_robot.time.monotonic", lambda: now[0])
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))
    for tick in range(500):
        now[0] = tick / 100
        robot.left_arm.tau_ff_valid = tick % 4 != 0
        robot.left_arm.snapshot = None if tick % 4 == 2 else snapshot
        state = robot.sample_state()
        assert (robot.KEY_TAU_FF in state) == bool(tick % 2)
    assert len(warnings) == 1
    now[0] = 5.0
    robot.left_arm.snapshot = None
    assert robot.KEY_TAU_FF not in robot.sample_state()
    assert len(warnings) == 2
    assert "MIT feed-forward command is not valid" in str(warnings[0])
    assert "motor state snapshot is unavailable" in str(warnings[1])


@pytest.mark.parametrize("field", ["vel", "tau", "last_tau_ff"])
@pytest.mark.parametrize(
    "value",
    [
        [complex(1, float("nan")), 2],
        [True, False],
        ["1", "2"],
        np.array([1, 2], dtype=object),
        [True, 2.5],
        (2.5, np.bool_(False)),
        np.ma.array([1.0, 2.0], mask=[False, True]),
        [1.0, np.ma.masked],
    ],
)
def test_motor_telemetry_rejects_nonreal_values_before_float_conversion(field, value):
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    target = robot.left_arm if field == "last_tau_ff" else robot.left_arm.snapshot
    setattr(target, field, value)
    assert robot.get_motor_telemetry() is None


@pytest.mark.parametrize("field", ["vel", "tau", "last_tau_ff"])
@pytest.mark.parametrize("shape", [(1, 2), (2, 1)])
def test_motor_telemetry_rejects_matrix_even_when_element_count_matches(field, shape):
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)
    assert set(robot.RECORDING_ONLY_KEYS).issubset(robot.sample_state())
    target = robot.left_arm if field == "last_tau_ff" else robot.left_arm.snapshot
    setattr(target, field, np.asarray([0.1, 0.2]).reshape(shape))
    assert {robot.KEY_JOINT_VELOCITY, robot.KEY_TORQUE, robot.KEY_TAU_FF}.isdisjoint(robot.sample_state())


def test_recording_layout_drives_collector_motor_topics_and_metadata(tmp_path):
    robot = _DualMotorRobot()
    robot.configure_motor_telemetry(True)
    state = robot.sample_state()
    layout = robot.recording_layout()
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.set_state_layout(layout)
    assert "signal_layouts" not in collector.meta
    collector.start()
    collector.collect_state(state)

    path = collector.finish()

    assert path is not None
    messages = list(read_ros2_messages(path))
    assert {message.channel.topic for message in messages} == {
        robot.KEY_QPOS,
        robot.KEY_ACTION,
        robot.KEY_JOINT_VELOCITY,
        robot.KEY_TORQUE,
        robot.KEY_TAU_FF,
    }
    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["signal_layouts"] == layout["signal_layouts"]
    assert all(
        dimension["kind"] == signal_layout["space"]
        for signal_layout in layout["signal_layouts"].values()
        for dimension in signal_layout["dims"]
    )
    assert layout["signal_layouts"][robot.KEY_TORQUE]["dims"] == [
        {"index": 0, "arm": "left", "kind": "joint_torque", "name": "j1"},
        {"index": 1, "arm": "left", "kind": "joint_torque", "name": "j2"},
        {"index": 2, "arm": "right", "kind": "joint_torque", "name": "j1"},
        {"index": 3, "arm": "right", "kind": "joint_torque", "name": "j2"},
    ]


@pytest.mark.parametrize("motor_enabled", [False, True])
def test_compatibility_capture_uses_real_observation_pair(tmp_path, monkeypatch, motor_enabled):
    class CameraMotorRobot(_MotorRobot):
        IMAGE_NAMES = ("head",)
        IMAGES = {"head": (2, 2)}

        def get_observation_images(self):
            return [np.zeros((2, 2, 3), dtype=np.uint8)]

    robot = CameraMotorRobot()
    env = BaseEnv(
        robot,
        {"type": "act_mcap", "save_dir": str(tmp_path)},
        {"motor": {"enabled": motor_enabled}},
    )
    robot.sample_state()
    monkeypatch.setattr(robot_module, "time", SimpleNamespace(time=lambda: 3.0))
    env.capturing = True

    env.step_observe()
    env.capturing = False
    env._finish_capture_if_needed()
    env._recorder.finish()

    messages = list(read_ros2_messages(next(tmp_path.glob("*.mcap"))))
    expected_topics = {
        robot.KEY_QPOS,
        robot.KEY_ACTION,
        f"{robot.CAMERA_PREFIX}head",
        *(robot.RECORDING_ONLY_KEYS if motor_enabled else ()),
    }
    assert {message.channel.topic for message in messages} == expected_topics
    assert len(messages) == len(expected_topics)
    assert {message.sequence_count for message in messages} == {0}
    assert {message.log_time_ns for message in messages} == {3_000_000_000}
    assert env.observation["timestamp"] == 3.0
    assert set(robot.RECORDING_ONLY_KEYS).isdisjoint(env.observation)
    metadata = json.loads(next(tmp_path.glob("*.json")).read_text())
    assert metadata["signal_layouts"] == robot.recording_layout().get("signal_layouts", {})


def test_base_single_camera_read_requires_independent_subclass_implementation():
    robot = _CameraFallbackRobot({"init_joint": [0.0, 0.0]})

    with pytest.raises(NotImplementedError, match="independent camera reads"):
        robot.get_observation_image("head")

    with pytest.raises(KeyError, match="unknown camera"):
        robot.get_observation_image("missing")


def test_legacy_zero_step_rad_remains_a_valid_frozen_joint_limit():
    robot = _Robot({"init_joint": [0.0, 0.0], "step_rad": 0})

    robot.configure_control_hz(100)

    assert robot.max_joint_speed_rad_s == 0
    assert robot.step_rad == 0


def test_invalid_legacy_step_rad_error_names_the_configured_key():
    with pytest.raises(ValueError, match=r"robot\.step_rad must be finite and non-negative"):
        _Robot({"init_joint": [0.0, 0.0], "step_rad": "invalid"})


@pytest.mark.parametrize("key", ["max_joint_speed_rad_s", "step_rad"])
def test_joint_speed_config_rejects_bool(key):
    with pytest.raises(ValueError, match=rf"robot\.{key} must be finite and non-negative"):
        _Robot({"init_joint": [0.0, 0.0], key: True})


def test_pose_action_robot_publishes_target_pose_in_state_snapshot():
    robot = _PoseTargetRobot({"init_joint": [0.0, 0.0]})

    state = robot.sample_state()

    assert state[robot.KEY_POSE_TARGET].tolist() == [10.0, 11.0, 12.0, 13.0, 14.0, 15.0]
    np.testing.assert_array_equal(robot.target_pose_joints, [1.0, 2.0])


def test_pose_action_robot_uses_commanded_joints_for_target_pose():
    robot = _PoseTargetRobot({"init_joint": [0.0, 0.0]})
    robot.set_target_action(np.array([3.0, 4.0, 0.5]))

    state = robot.sample_state()

    assert state[robot.KEY_POSE_TARGET].tolist() == [10.0, 11.0, 12.0, 13.0, 14.0, 15.0]
    np.testing.assert_array_equal(robot.target_pose_joints, [3.0, 4.0])


def test_shm_publisher_forwards_target_pose_from_robot_snapshot():
    robot = _PoseTargetRobot({"init_joint": [0.0, 0.0]})
    written = {}
    publisher = _ShmPublisher(robot)
    publisher._writer = SimpleNamespace(write=lambda **values: written.update(values))

    publisher.publish(robot.sample_state())

    assert written["pose_target"].tolist() == [10.0, 11.0, 12.0, 13.0, 14.0, 15.0]


def test_shm_publisher_keeps_last_successful_debug_frame_when_write_fails():
    robot = _PoseTargetRobot({"init_joint": [0.0, 0.0]})
    publisher = _ShmPublisher(robot)
    previous = {"sentinel": True}
    publisher.last_obs = previous

    def reject(**_values):
        raise ValueError("bad payload")

    publisher._writer = SimpleNamespace(write=reject)

    with pytest.raises(ValueError, match="bad payload"):
        publisher.publish(robot.sample_state())

    assert publisher.last_obs is previous


def test_observe_debug_exposes_target_pose(monkeypatch):
    robot = _PoseTargetRobot({"init_joint": [0.0, 0.0]})
    env = SimpleNamespace(
        robot=robot,
        start=lambda: None,
        stop=lambda: None,
        health=lambda: {"ready": True},
    )
    writer = SimpleNamespace(write=lambda **_values: None)
    monkeypatch.setattr(_ShmPublisher, "_create_writer", lambda _self: writer)
    app = create_app(env)

    env.on_frame(robot.sample_state())
    observe = next(route.endpoint for route in app.routes if getattr(route, "path", None) == "/observe")

    assert observe()["pose_target"] == [10.0, 11.0, 12.0, 13.0, 14.0, 15.0]


def test_server_closes_publisher_when_env_stop_fails(monkeypatch):
    robot = _SingleArmRobot()

    def fail_stop():
        raise TimeoutError("worker stuck")

    env = SimpleNamespace(
        robot=robot,
        start=lambda: None,
        stop=fail_stop,
        health=lambda: {"ready": True},
        on_frame=None,
    )
    closed = threading.Event()
    monkeypatch.setattr(_ShmPublisher, "close", lambda _self: closed.set())

    with pytest.raises(TimeoutError, match="worker stuck"):
        with TestClient(create_app(env)):
            pass

    assert closed.is_set()


def test_build_observation_timestamps_after_images_and_state_snapshot(monkeypatch):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    robot.sample_state()
    events = []

    class TracedLock:
        def __enter__(self):
            events.append("state snapshot")

        def __exit__(self, *_):
            events.append("snapshot released")

    robot._motion_lock = TracedLock()
    monkeypatch.setattr(robot, "capture_images", lambda: events.append("images") or {})
    monkeypatch.setattr("robot.base_robot.time.time", lambda: events.append("timestamp") or 123.0)

    observation = robot.build_observation()

    assert observation[robot.KEY_TIMESTAMP] == 123.0
    assert events == [
        "state snapshot",
        "snapshot released",
        "images",
        "state snapshot",
        "timestamp",
        "snapshot released",
    ]


def test_build_observation_skips_images_without_motion_state(monkeypatch):
    robot = _Robot({"init_joint": [0.0, 0.0]})
    capture_called = False

    def capture_images():
        nonlocal capture_called
        capture_called = True
        return {}

    monkeypatch.setattr(robot, "capture_images", capture_images)

    assert robot.build_observation() is None
    assert not capture_called


def test_single_thread_observation_excludes_recording_only_signals():
    robot = _MotorRobot()
    robot.configure_motor_telemetry(True)

    observation = robot.get_observation()

    assert isinstance(observation[robot.KEY_TIMESTAMP], float)
    assert "timestamps_ns" not in observation
    assert "timestamp_metadata" not in observation
    assert set(robot.RECORDING_ONLY_KEYS).isdisjoint(observation)


def test_discover_observation_keys_include_pose_when_published():
    robot = _Robot({"init_joint": [0.0, 0.0]})

    assert _robot_observation_keys(robot) == [
        robot.KEY_QPOS,
        robot.KEY_ACTION,
        robot.KEY_POSE,
    ]


def test_pose_observation_does_not_imply_pose_target():
    """只发布实测 FK 的机器人不应因 POSE > 0 被错误广告为有目标位姿。"""
    robot = _Robot({"init_joint": [0.0, 0.0]})

    assert _robot_observation_keys(robot) == ["observations/qpos", "action", "observations/pose"]


def test_pose_actions_advertise_pose_target():
    robot = _PoseTargetRobot({"init_joint": [0.0, 0.0]})

    assert _robot_observation_keys(robot) == [
        "observations/qpos",
        "action",
        "observations/pose",
        "observations/pose_target",
    ]


def test_server_uses_declared_action_space_dimensions():
    robot = _Robot({"init_joint": [0.0, 0.0]})

    assert robot.JOINT == 2
    assert robot.action_dim() == 3
    assert _robot_action_dims(robot) == {"joint": 2, "gripper": 1}


def test_state_layout_uses_actual_value_width_for_non_six_joint_robot():
    robot = _Robot({"init_joint": [0.0, 0.0]})

    layout = robot.state_layout()

    assert layout["state_dims"] == [
        {"index": 0, "arm": "arm_1", "kind": "joint", "name": "j1"},
        {"index": 1, "arm": "arm_1", "kind": "joint", "name": "j2"},
        {"index": 2, "arm": "arm_1", "kind": "gripper", "name": "gripper"},
    ]
    assert layout["action_dims"] == layout["state_dims"]


def test_state_layout_fills_missing_value_labels_for_seven_joint_robot():
    robot = _SevenJointRobot({"init_joint": [0.0] * 7})

    layout = robot.state_layout()

    assert [entry["name"] for entry in layout["state_dims"]] == [
        "j1",
        "j2",
        "j3",
        "j4",
        "j5",
        "j6",
        "joint_7",
        "gripper",
    ]
    assert [entry["index"] for entry in layout["state_dims"]] == list(range(8))
    assert layout["action_dims"] == layout["state_dims"]


def test_legacy_init_qpos_is_split_without_losing_user_home(monkeypatch):
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    robot = _Robot({"init_qpos": [0.1, 0.2, 0.7]})

    assert robot.init_joint.tolist() == [0.1, 0.2]
    assert robot.init_gripper.tolist() == [0.7]
    assert any("init_qpos is deprecated" in str(args) for args in warnings)


def test_complete_new_init_ignores_invalid_legacy_value():
    robot = _Robot(
        {
            "init_joint": [0.1, 0.2],
            "init_gripper": [0.7],
            "init_qpos": [np.nan],
        }
    )

    assert robot.init_joint.tolist() == [0.1, 0.2]
    assert robot.init_gripper.tolist() == [0.7]


@pytest.mark.parametrize("legacy", [[0.1, 0.2], [0.1, np.nan, 0.7]])
def test_legacy_init_qpos_rejects_invalid_values(legacy):
    with pytest.raises(ValueError, match="exactly 3 finite values"):
        _Robot({"init_qpos": legacy})


def test_init_gripper_is_clipped_and_warned(monkeypatch):
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    robot = _Robot({"init_joint": [0.0, 0.0], "init_gripper": [1.5]})

    assert robot.init_gripper.tolist() == [1.0]
    assert any("init_gripper clipped to [0, 1]" in str(args) for args in warnings)


def test_init_vectors_validate_joint_and_default_gripper():
    with pytest.raises(ValueError, match="init_joint is not set"):
        _Robot({})
    with pytest.raises(ValueError, match="init_joint dim 1 != 2"):
        _Robot({"init_joint": [0.0]})

    robot = _Robot({"init_joint": [0.0, 0.0]})

    assert robot.init_gripper.tolist() == [1.0]


def test_controller_backed_observation_rejects_missing_hardware_state():
    robot = _ControllerBackedRobot({"init_joint": [0.0, 0.0]})

    with pytest.raises(RuntimeError, match="is not assembled"):
        robot.get_observation_joint()

    robot.controllers = {"left_arm": _StateController(None, 0.5)}
    with pytest.raises(RuntimeError, match="joint read failed"):
        robot.get_observation_joint()

    robot.controllers["left_arm"] = _StateController([0.0, 0.0], 0.5)
    robot.sample_state()
    assert robot.motion_state is not None

    robot.controllers["left_arm"].gripper = None
    with pytest.raises(RuntimeError, match="finite values"):
        robot.sample_state()
    assert robot.motion_state is None


def test_dual_arm_state_interleave_round_trip():
    class DualArmRobot(BaseRobot):
        JOINT = 4
        GRIPPER = 2

    joints = np.array([1.0, 2.0, 3.0, 4.0])
    gripper = np.array([0.25, 0.75])

    state = DualArmRobot.interleave_state(joints, gripper)

    np.testing.assert_array_equal(state, [1.0, 2.0, 0.25, 3.0, 4.0, 0.75])
    restored_joints, restored_gripper = DualArmRobot.split_state(state)
    np.testing.assert_array_equal(restored_joints, joints)
    np.testing.assert_array_equal(restored_gripper, gripper)


@pytest.mark.parametrize(
    ("joint", "gripper", "arm_names", "joints_per_arm", "arm_controllers", "message"),
    [
        (2, 0, (), 0, {}, "GRIPPER must be positive"),
        (5, 2, (), 0, {}, "divisible"),
        (4, 2, ("left",), 4, {"left": "left_arm"}, "expected GRIPPER"),
        (4, 2, ("left", "right"), 3, {"left": "left_arm", "right": "right_arm"}, "must equal JOINT"),
        (4, 2, ("left", "right"), 2, {"left": "left_arm"}, "missing arms"),
    ],
)
def test_robot_layout_is_validated_at_construction(joint, gripper, arm_names, joints_per_arm, arm_controllers, message):
    class InvalidLayoutRobot(BaseRobot):
        JOINT = joint
        GRIPPER = gripper
        ARM_NAMES = arm_names
        JOINTS_PER_ARM = joints_per_arm
        ARM_CONTROLLERS = arm_controllers

    with pytest.raises(ValueError, match=message):
        InvalidLayoutRobot({"init_joint": [0.0] * joint})


def test_default_robot_does_not_publish_pose_observations():
    robot = _SingleArmRobot()

    state = robot.sample_state()

    assert robot.POSE == 0
    assert robot.KEY_POSE not in state
    assert _robot_observation_keys(robot) == [robot.KEY_QPOS, robot.KEY_ACTION]


@pytest.mark.parametrize(
    ("method", "value"),
    [
        ("get_observation_joint", np.full(_SingleArmRobot.JOINT, np.nan)),
        ("get_observation_gripper", np.full(_SingleArmRobot.GRIPPER, np.inf)),
        ("get_observation_joint", np.zeros(_SingleArmRobot.JOINT - 1)),
        ("get_observation_gripper", np.ones(_SingleArmRobot.GRIPPER + 1)),
    ],
)
def test_sample_state_rejects_invalid_observed_state(monkeypatch, method, value):
    robot = _SingleArmRobot()
    robot.sample_state()
    assert robot.motion_state is not None
    monkeypatch.setattr(robot, method, lambda: value)

    with pytest.raises(RuntimeError):
        robot.sample_state()
    assert robot.motion_state is None


def test_failed_control_step_invalidates_cached_state(tmp_path, monkeypatch):
    robot = _SingleArmRobot()
    robot.sample_state()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    def fail_step():
        raise RuntimeError("hardware write failed")

    monkeypatch.setattr(robot, "step", fail_step)

    with pytest.raises(RuntimeError, match="hardware write failed"):
        env.step_control()

    assert robot.motion_state is None


def test_env_records_state_layout_in_collector_metadata(tmp_path):
    robot = _SingleArmRobot()

    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    assert env._collector._state_layout == robot.state_layout()
    assert env._collector.meta["state_layout"] == "joint+gripper"
    assert env._collector.meta["action_layout"] == "joint+gripper"
    assert env._collector.meta["state_dims"] == robot.state_layout()["state_dims"]
    assert env._collector.meta["action_dims"] == robot.state_layout()["action_dims"]
    assert env.capture_status()["meta"]["state_layout"] == "joint+gripper"
    assert env.capture_status()["meta"]["action_layout"] == "joint+gripper"


def test_capture_status_exposes_recorder_diagnostics_without_duplicating_summary_in_meta(tmp_path):
    env = BaseEnv(_SingleArmRobot(), {"type": "act_mcap", "save_dir": str(tmp_path)})
    env._recorder._meta_snapshot["recording"] = {"accepted": {"state": 10}}

    status = env.capture_status()

    assert "recording" not in status["meta"]
    assert env._recorder.meta["recording"] == {"accepted": {"state": 10}}
    assert status["recording"] == env._recorder.status()


def test_env_start_injects_connected_control_layout_into_collector_metadata(tmp_path, monkeypatch):
    class ControlRobot(_SingleArmRobot):
        def __init__(self):
            super().__init__()
            self.connected = False

        def connect(self):
            self.connected = True

        def control_layout(self):
            mode = "mit+gravity" if self.connected else "mit"
            return {"arms": {"follower": {"mode": mode, "role": "follower"}}}

    robot = ControlRobot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})

    thread = SimpleNamespace(start=lambda: None, join=lambda timeout: None)
    monkeypatch.setattr("env.base_env.threading.Thread", lambda **_kwargs: thread)
    env.start()

    expected = {"mode": "mit+gravity", "role": "follower"}
    assert env._collector.meta["control"]["follower"] == expected
    assert env.capture_status()["meta"]["control"]["follower"] == expected


def test_control_layout_uses_controller_names_for_arm_keys():
    robot = _SingleArmRobot()
    robot.controllers = {
        "left_arm": SimpleNamespace(
            name="left",
            robot=object(),
            control_detail={"mode": "mit+gravity", "role": "follower"},
        ),
        "left_master": SimpleNamespace(
            name="left_master",
            robot=None,
            control_detail={"mode": "mit", "role": "follower"},
        ),
    }

    assert robot.control_layout()["arms"] == {"left": {"mode": "mit+gravity", "role": "follower"}}


def test_observe_during_successful_control_update_uses_previous_complete_snapshot(tmp_path, monkeypatch):
    robot = _SingleArmRobot()
    previous = robot.sample_state()[robot.KEY_QPOS].copy()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    frames = []
    env.on_frame = frames.append

    monkeypatch.setattr(robot, "step", env.step_observe)
    env.step_control()

    assert len(frames) == 1
    np.testing.assert_allclose(frames[0][robot.KEY_QPOS], previous)


def test_capture_end_finishes_episode_without_valid_state(tmp_path):
    class RecordingCollector:
        def __init__(self):
            self.finish_calls = 0
            self.settling = False
            self.error = None

        def finish(self, *, wait=True, timeout=None):
            del wait, timeout
            self.finish_calls += 1

    robot = _SingleArmRobot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    collector = RecordingCollector()
    env._recorder = collector
    env.capturing = True
    env._episode_open = True
    env.robot_capture_end()

    env.step_observe()

    assert collector.finish_calls == 1
    assert env._episode_open is False


def test_capture_cancel_discards_episode_without_valid_state(tmp_path):
    class RecordingCollector:
        def __init__(self):
            self.cancel_calls = 0
            self.settling = False
            self.error = None

        def cancel(self, *, wait=True, timeout=None):
            del wait, timeout
            self.cancel_calls += 1

    robot = _SingleArmRobot()
    env = BaseEnv(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    collector = RecordingCollector()
    env._recorder = collector
    env.capturing = True
    env._episode_open = True
    env.robot_capture_cancel()

    env.step_observe()

    assert collector.cancel_calls == 1
    assert env._episode_open is False


def test_robot_name_falls_back_for_null_or_blank_config():
    assert _Robot({"name": None, "init_joint": [0.0, 0.0]}).name == _Robot.NAME
    assert _Robot({"name": "  ", "init_joint": [0.0, 0.0]}).name == _Robot.NAME


@pytest.mark.parametrize("key", ["max_joint_speed_rad_s", "step_rad"])
@pytest.mark.parametrize("value", [-0.1, float("nan"), float("inf")])
def test_robot_rejects_invalid_joint_speed_at_construction(key, value):
    with pytest.raises(ValueError, match=rf"robot\.{key} must be finite and non-negative"):
        _Robot({"init_joint": [0.0, 0.0], key: value})


def test_required_devices_reject_missing_or_blank_values():
    robot = _Robot({"init_joint": [0.0, 0.0], "ports": {"left": "can0", "right": ""}})

    try:
        robot._required_devices("ports", ("left", "right"))
    except ValueError as exc:
        assert "right" in str(exc)
    else:
        raise AssertionError("blank required device must be rejected")


def test_required_devices_returns_trimmed_declared_values():
    robot = _Robot(
        {
            "init_joint": [0.0, 0.0],
            "ports": {"left": " can0 ", "right": "can1", "typo": "ignored"},
        }
    )

    assert robot._required_devices("ports", ("left", "right")) == {"left": "can0", "right": "can1"}


def test_exact_vector_accepts_scalar_gripper_but_rejects_matrix_feedback():
    robot = _Robot({"init_joint": [0.0, 0.0]})

    np.testing.assert_array_equal(robot._exact_vector(0.5, 1, "gripper"), [0.5])
    with pytest.raises(RuntimeError, match="shape"):
        robot._exact_vector(np.zeros((1, 2)), 2, "joint")


def test_default_gripper_reader_reports_missing_arm_layout():
    class MissingArmLayout(BaseRobot):
        pass

    robot = MissingArmLayout({"init_joint": [0.0] * MissingArmLayout.JOINT})

    with pytest.raises(NotImplementedError, match="ARM_NAMES.*ARM_CONTROLLERS"):
        robot.get_observation_gripper()


def test_default_joint_reader_reports_missing_arm_layout():
    class MissingArmLayout(BaseRobot):
        def get_observation_joint(self):
            return self._read_joints()

    robot = MissingArmLayout({"init_joint": [0.0] * MissingArmLayout.JOINT})

    with pytest.raises(NotImplementedError, match="ARM_NAMES.*JOINTS_PER_ARM"):
        robot.get_observation_joint()


def test_test_robot_apply_action_validates_internal_vector():
    robot = VirtualTestRobot({"init_joint": [0.0] * VirtualTestRobot.JOINT})
    valid = np.concatenate([np.linspace(0.0, 1.0, robot.JOINT), [0.25, 0.75]])

    robot._apply_action(valid)

    np.testing.assert_array_equal(robot.controllers["left_arm"].state["joint"], valid[:6])
    np.testing.assert_array_equal(robot.controllers["right_arm"].state["joint"], valid[6:12])
    assert robot.controllers["left_arm"].state["gripper"] == pytest.approx(0.25)
    assert robot.controllers["right_arm"].state["gripper"] == pytest.approx(0.75)
    for invalid in (np.zeros(robot.JOINT), np.full(robot.JOINT + robot.GRIPPER, np.nan)):
        with pytest.raises(ValueError, match="exactly 14 finite values"):
            robot._apply_action(invalid)


def test_test_robot_pose_requires_pure_joint_segment():
    robot = VirtualTestRobot({"init_joint": [0.0] * VirtualTestRobot.JOINT})
    joints = np.linspace(0.0, 1.0, robot.JOINT)
    public_qpos = robot.interleave_state(joints, np.array([0.25, 0.75]))

    assert np.all(np.isfinite(robot.get_observation_pose(joints)))
    assert np.all(np.isnan(robot.get_observation_pose(public_qpos)))


def test_dual_arm_public_action_reaches_matching_controllers():
    robot = VirtualTestRobot({"init_joint": [0.0] * VirtualTestRobot.JOINT})
    public_action = np.array([0.05] * 6 + [0.25] + [-0.05] * 6 + [0.75])

    robot.execute(public_action, commit_guard=_commit_now)
    robot.step()

    np.testing.assert_allclose(robot.controllers["left_arm"].state["joint"], [0.05] * 6)
    np.testing.assert_allclose(robot.controllers["right_arm"].state["joint"], [0.0] * 6)
    assert robot.controllers["left_arm"].state["gripper"] == pytest.approx(0.25)
    assert robot.controllers["right_arm"].state["gripper"] == pytest.approx(0.75)
    np.testing.assert_allclose(robot.action[: robot.JOINT], [0.05] * 6 + [0.0] * 6)


def test_step_supports_single_arm_layout():
    robot = _SingleArmRobot()
    robot.execute(np.array([0.2] * 6 + [0.5]), commit_guard=_commit_now)

    robot.step()

    np.testing.assert_allclose(robot.applied, [0.1] * 6 + [0.5])


def test_public_action_reports_limited_command_actually_applied():
    robot = _SingleArmRobot()
    robot.execute(np.array([1.0] * robot.JOINT + [0.5]), commit_guard=_commit_now)

    robot.step()
    state = robot.sample_state()

    np.testing.assert_allclose(robot.target_action, [1.0] * robot.JOINT + [0.5])
    np.testing.assert_allclose(robot.applied, [0.1] * robot.JOINT + [0.5])
    np.testing.assert_allclose(state[robot.KEY_ACTION], [0.1] * robot.JOINT + [0.5])


def test_public_action_reports_hardware_normalized_command():
    class NormalizingRobot(_SingleArmRobot):
        def _apply_action(self, action):
            action[: self.JOINT] = np.clip(action[: self.JOINT], -0.05, 0.05)
            action[self.JOINT :] = 0.0
            self.applied = action.copy()

    robot = NormalizingRobot()
    robot.execute(np.array([0.2] * robot.JOINT + [0.1]), commit_guard=_commit_now)

    robot.step()
    state = robot.sample_state()

    expected = np.array([0.05] * robot.JOINT + [0.0])
    np.testing.assert_allclose(robot.applied, expected)
    np.testing.assert_allclose(state[robot.KEY_ACTION], expected)


def test_teleop_maps_joint_and_gripper_segments_atomically(monkeypatch):
    robot = _SingleArmRobot()
    master = {"joint": np.array([0.2] * robot.JOINT), "gripper": np.array([0.6])}
    monkeypatch.setattr(robot, "_get_teleop_target", lambda: master["joint"].copy())
    monkeypatch.setattr(robot, "_get_teleop_gripper", lambda: master["gripper"].copy())

    assert robot.enable_teleop(robot.TELEOP_MODE_ABSOLUTE)
    robot._refresh_teleop_target(robot._read_control_state())
    np.testing.assert_allclose(robot.target_action, [0.2] * robot.JOINT + [0.6])

    robot.action = np.array([0.3] * robot.JOINT + [0.4])
    assert robot.enable_teleop(robot.TELEOP_MODE_DELTA)
    robot._refresh_teleop_target(robot.action)
    np.testing.assert_allclose(robot.target_action, robot.action)

    master["joint"][:] = 0.5
    master["gripper"][:] = 0.8
    robot._refresh_teleop_target(robot.action)
    np.testing.assert_allclose(robot.target_action, [0.6] * robot.JOINT + [0.6])


def test_step_can_interpolate_cached_teleop_target_without_rereading_master(monkeypatch):
    robot = _SingleArmRobot()
    master = {"joint": np.array([0.3] * robot.JOINT), "gripper": np.array([0.6])}
    reads = {"joint": 0, "gripper": 0}

    def read_joint():
        reads["joint"] += 1
        return master["joint"].copy()

    def read_gripper():
        reads["gripper"] += 1
        return master["gripper"].copy()

    monkeypatch.setattr(robot, "_get_teleop_target", read_joint)
    monkeypatch.setattr(robot, "_get_teleop_gripper", read_gripper)
    assert robot.enable_teleop(robot.TELEOP_MODE_ABSOLUTE)

    robot.step(refresh_teleop=True)
    master["joint"][:] = 0.9
    master["gripper"][:] = 0.2
    robot.step(refresh_teleop=False)

    assert reads == {"joint": 1, "gripper": 1}
    np.testing.assert_allclose(robot.target_action, [0.3] * robot.JOINT + [0.6])
    np.testing.assert_allclose(robot.action, [0.2] * robot.JOINT + [0.6])


@pytest.mark.parametrize(
    ("segment", "invalid"),
    [
        ("joint", np.array([0.1])),
        ("joint", np.full(6, np.nan)),
        ("joint", np.zeros((1, 6))),
        ("joint", [10**400] * 6),
        ("gripper", np.array([np.nan])),
        ("gripper", np.array([0.1, 0.2])),
    ],
)
def test_teleop_ignores_invalid_segment_without_repeating_warning(monkeypatch, segment, invalid):
    robot = _SingleArmRobot()
    robot.execute(np.array([0.2] * robot.JOINT + [0.5]), commit_guard=_commit_now)
    expected = robot.target_action.copy()
    master = {"joint": np.zeros(robot.JOINT), "gripper": np.array([0.5])}
    master[segment] = invalid
    monkeypatch.setattr(robot, "_get_teleop_target", lambda: master["joint"])
    monkeypatch.setattr(robot, "_get_teleop_gripper", lambda: master["gripper"])
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    assert robot.enable_teleop()
    control_state = robot._read_control_state()
    robot._refresh_teleop_target(control_state)
    robot._refresh_teleop_target(control_state)

    np.testing.assert_array_equal(robot.target_action, expected)
    assert len([args for args in warnings if "Ignoring invalid teleop target" in str(args)]) == 1


@pytest.mark.parametrize("missing", ["joint", "gripper"])
def test_teleop_keeps_complete_target_when_one_segment_is_missing(monkeypatch, missing):
    robot = _SingleArmRobot()
    robot.execute(np.array([0.2] * robot.JOINT + [0.5]), commit_guard=_commit_now)
    expected = robot.target_action.copy()
    master = {"joint": np.zeros(robot.JOINT), "gripper": np.array([0.5])}
    master[missing] = None
    monkeypatch.setattr(robot, "_get_teleop_target", lambda: master["joint"])
    monkeypatch.setattr(robot, "_get_teleop_gripper", lambda: master["gripper"])

    assert robot.enable_teleop()
    robot._refresh_teleop_target(robot._read_control_state())

    np.testing.assert_array_equal(robot.target_action, expected)


def test_legacy_set_target_action_keeps_public_interleaved_contract():
    robot = VirtualTestRobot({"init_joint": [0.0] * VirtualTestRobot.JOINT})
    left_joint = np.arange(1.0, 7.0)
    right_joint = np.arange(11.0, 17.0)
    public_action = np.concatenate([left_joint, [0.25], right_joint, [0.75]])

    robot.set_target_action(public_action)

    np.testing.assert_allclose(robot.target_action, np.concatenate([left_joint, right_joint, [0.25, 0.75]]))

    robot.set_target_action(None)
    assert robot.target_action is None


def test_get_action_keeps_public_interleaved_contract():
    robot = VirtualTestRobot({"init_joint": [0.0] * VirtualTestRobot.JOINT})
    left_joint = np.arange(1.0, 7.0)
    right_joint = np.arange(11.0, 17.0)
    robot.action = np.concatenate([left_joint, right_joint, [0.25, 0.75]])

    np.testing.assert_array_equal(
        robot.get_action(),
        np.concatenate([left_joint, [0.25], right_joint, [0.75]]),
    )


def test_teleop_delta_rejects_broadcastable_wrong_shape():
    robot = _SingleArmRobot()
    robot.teleop_slave_ref = np.zeros(robot.action_dim())

    with pytest.raises(ValueError, match="exactly 7 finite values"):
        robot.set_target_action_delta(np.array([0.1]))

    assert robot.target_action is None


def test_execute_clips_gripper_with_warning_without_mutating_public_action(monkeypatch):
    robot = _SingleArmRobot()
    action = np.array([0.2] * robot.JOINT + [1.5])
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    robot.execute(action, commit_guard=_commit_now)
    robot.execute(action, commit_guard=_commit_now)

    np.testing.assert_array_equal(action, [0.2] * robot.JOINT + [1.5])
    np.testing.assert_allclose(robot.target_action, [0.2] * robot.JOINT + [1.0])
    assert len([args for args in warnings if "gripper target clipped" in str(args)]) == 1

    robot.execute(np.array([0.2] * robot.JOINT + [0.5]), commit_guard=_commit_now)
    robot.execute(action, commit_guard=_commit_now)
    assert len([args for args in warnings if "gripper target clipped" in str(args)]) == 2


@pytest.mark.parametrize("operation", ["reset", "safe_stop", "clear_target"])
def test_target_reset_starts_a_new_gripper_clipping_period(monkeypatch, operation):
    robot = _SingleArmRobot()
    action = np.array([0.2] * robot.JOINT + [1.5])
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    robot.execute(action, commit_guard=_commit_now)
    if operation == "clear_target":
        robot.set_target_action(None)
    else:
        getattr(robot, operation)()
    robot.execute(action, commit_guard=_commit_now)

    assert len([args for args in warnings if "gripper target clipped" in str(args)]) == 2


def test_step_rejects_invalid_initial_hardware_feedback(monkeypatch):
    robot = _SingleArmRobot()
    robot.execute(np.array([0.2] * robot.JOINT + [0.5]), commit_guard=_commit_now)

    monkeypatch.setattr(robot, "get_observation_joint", lambda: np.zeros(robot.JOINT - 1))
    monkeypatch.setattr(robot, "get_observation_gripper", lambda: np.zeros(robot.GRIPPER + 1))
    with pytest.raises(RuntimeError, match="initial control state dim"):
        robot.step()

    monkeypatch.setattr(robot, "get_observation_joint", lambda: np.zeros(robot.JOINT))
    monkeypatch.setattr(robot, "get_observation_gripper", lambda: np.array([np.nan]))
    with pytest.raises(RuntimeError, match="non-finite initial control state"):
        robot.step()

    assert robot.action is None
    assert robot.applied is None


def test_failed_hardware_write_is_not_published_as_executed_action(monkeypatch):
    robot = _SingleArmRobot()
    robot.execute(np.array([0.3] * robot.JOINT + [0.5]), commit_guard=_commit_now)
    robot.step()
    np.testing.assert_allclose(robot.action, [0.1] * robot.JOINT + [0.5])

    def fail_write(_action):
        raise RuntimeError("write failed")

    monkeypatch.setattr(robot, "_apply_action", fail_write)
    with pytest.raises(RuntimeError, match="write failed"):
        robot.step()

    assert robot.action is None
    robot.safe_stop()
    state = robot.sample_state()
    np.testing.assert_allclose(state[robot.KEY_ACTION], state[robot.KEY_QPOS])


def test_delta_teleop_after_failed_write_anchors_to_hardware_state(monkeypatch):
    robot = _SingleArmRobot()
    robot.execute(np.array([0.3] * robot.JOINT + [0.5]), commit_guard=_commit_now)
    robot.step()
    original_apply = robot._apply_action

    def fail_write(_action):
        raise RuntimeError("write failed")

    monkeypatch.setattr(robot, "_apply_action", fail_write)
    with pytest.raises(RuntimeError, match="write failed"):
        robot.step()
    robot.safe_stop()

    observed_joints = np.array([0.4] * robot.JOINT)
    observed_gripper = np.array([0.7])
    master_joint = np.array([0.9] * robot.JOINT)
    master_gripper = np.array([0.2])
    monkeypatch.setattr(robot, "get_observation_joint", lambda: observed_joints.copy())
    monkeypatch.setattr(robot, "get_observation_gripper", lambda: observed_gripper.copy())
    monkeypatch.setattr(robot, "_get_teleop_target", lambda: master_joint.copy())
    monkeypatch.setattr(robot, "_get_teleop_gripper", lambda: master_gripper.copy())
    monkeypatch.setattr(robot, "_apply_action", original_apply)

    assert robot.enable_teleop(robot.TELEOP_MODE_DELTA)
    robot.step()

    expected_anchor = np.concatenate([observed_joints, observed_gripper])
    np.testing.assert_allclose(robot.teleop_slave_ref, expected_anchor)
    np.testing.assert_allclose(robot.target_action, expected_anchor)
    np.testing.assert_allclose(robot.applied, expected_anchor)


def test_teleop_without_master_target_keeps_action_fallback_live(monkeypatch):
    robot = _SingleArmRobot()
    observed_joints = np.array([0.4] * robot.JOINT)
    observed_gripper = np.array([0.7])
    monkeypatch.setattr(robot, "get_observation_joint", lambda: observed_joints.copy())
    monkeypatch.setattr(robot, "get_observation_gripper", lambda: observed_gripper.copy())
    monkeypatch.setattr(robot, "_get_teleop_target", lambda: None)
    monkeypatch.setattr(robot, "_get_teleop_gripper", lambda: None)

    assert robot.enable_teleop(robot.TELEOP_MODE_DELTA)
    robot.step()

    assert robot.action is None
    assert robot.target_action is None
    first = robot.sample_state()
    np.testing.assert_allclose(first[robot.KEY_ACTION], first[robot.KEY_QPOS])

    observed_joints[:] = 0.5
    observed_gripper[:] = 0.8
    second = robot.sample_state()
    np.testing.assert_allclose(second[robot.KEY_ACTION], second[robot.KEY_QPOS])
    assert not np.array_equal(first[robot.KEY_ACTION], second[robot.KEY_ACTION])


def test_delta_anchor_is_not_partially_committed_when_hardware_read_fails(monkeypatch):
    robot = _SingleArmRobot()
    master_joint = np.array([0.2] * robot.JOINT)
    master_gripper = np.array([0.6])
    monkeypatch.setattr(robot, "_get_teleop_target", lambda: master_joint.copy())
    monkeypatch.setattr(robot, "_get_teleop_gripper", lambda: master_gripper.copy())

    def fail_read():
        raise RuntimeError("read failed")

    monkeypatch.setattr(robot, "_read_control_state", fail_read)
    assert robot.enable_teleop(robot.TELEOP_MODE_DELTA)

    with pytest.raises(RuntimeError, match="read failed"):
        robot.step()

    assert robot.teleop_master_ref is None
    assert robot.teleop_slave_ref is None
    assert robot.target_action is None


def test_target_action_rejects_non_finite_values_without_poisoning_control_state():
    robot = _SingleArmRobot()
    valid = np.array([0.2] * robot.JOINT)
    robot.execute(np.concatenate([valid, [0.5]]), commit_guard=_commit_now)
    expected = robot.target_action.copy()

    for invalid in (np.full(robot.action_dim(), np.nan), np.full(robot.action_dim(), np.inf)):
        try:
            robot.execute(invalid, commit_guard=_commit_now)
        except ValueError as exc:
            assert "finite" in str(exc)
        else:
            raise AssertionError("non-finite target_action must be rejected")

    np.testing.assert_array_equal(robot.target_action, expected)
    robot.step()
    assert np.all(np.isfinite(robot.applied))


def test_build_observation_discards_snapshot_invalidated_while_capturing_images():
    robot = _Robot({"init_joint": [0.0, 0.0]})
    robot.sample_state()
    capture_started = threading.Event()
    release_capture = threading.Event()
    result = []

    def capture_images():
        capture_started.set()
        assert release_capture.wait(timeout=1)
        return {}

    robot.capture_images = capture_images
    observe_thread = threading.Thread(target=lambda: result.append(robot.build_observation()))
    observe_thread.start()
    assert capture_started.wait(timeout=1)
    robot.get_observation_pose = lambda qpos=None: np.full(robot.POSE, np.nan)
    with pytest.raises(RuntimeError, match="pose.*finite"):
        robot.sample_state()
    release_capture.set()
    observe_thread.join(timeout=1)

    assert result == [None]


def test_build_observation_uses_successful_resample_while_capturing_images():
    robot = _Robot({"init_joint": [0.0, 0.0]})
    robot.sample_state()
    capture_started = threading.Event()
    release_capture = threading.Event()
    result = []

    def capture_images():
        capture_started.set()
        assert release_capture.wait(timeout=1)
        return {}

    robot.capture_images = capture_images
    observe_thread = threading.Thread(target=lambda: result.append(robot.build_observation()))
    observe_thread.start()
    assert capture_started.wait(timeout=1)
    robot.get_observation_joint = lambda: np.array([3.0, 4.0])
    robot.sample_state()
    release_capture.set()
    observe_thread.join(timeout=1)

    assert result[0][robot.KEY_QPOS].tolist() == [3.0, 4.0, 0.5]
