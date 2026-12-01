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

"""Piper 硬件命令规范化契约的无设备测试。"""

import importlib
import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest
from robot.base_robot import BaseRobot, CameraReadError


@pytest.fixture(scope="module")
def piper_modules():
    """只替代未随项目分发的 pyAgxArm；测试不调用连接与设备 API。"""
    previous_sdk = sys.modules.get("pyAgxArm")
    sdk = ModuleType("pyAgxArm")
    sdk.AgxArmFactory = SimpleNamespace()
    sdk.ArmModel = SimpleNamespace(PIPER="piper")
    sdk.PiperFW = SimpleNamespace(V188="v188")
    sdk.create_agx_arm_config = lambda **kwargs: kwargs
    sys.modules["pyAgxArm"] = sdk
    try:
        controller_module = importlib.import_module("robot.controller.piper_controller")
        robot_module = importlib.import_module("robot.dual_piper_robot")
        yield controller_module, robot_module
    finally:
        if previous_sdk is None:
            sys.modules.pop("pyAgxArm", None)
        else:
            sys.modules["pyAgxArm"] = previous_sdk


@pytest.fixture(scope="module")
def dual_alicia_module(piper_modules):
    """替代 DualAlicia 导入所需的现场硬件模块；测试只验证数据路由。"""
    module_names = (
        "robot.controller.alicia_teach_controller",
        "robot.sensor.cv2_sensor",
        "robot.sensor.realsense_sensor",
        "robot.sensor.v4l2_sensor",
    )
    previous = {name: sys.modules.get(name) for name in module_names}

    alicia = ModuleType(module_names[0])
    alicia.AliciaTeachController = type("AliciaTeachController", (), {"__init__": lambda self, name=None: None})
    cv2_sensor = ModuleType(module_names[1])
    cv2_sensor.Cv2Sensor = type(
        "Cv2Sensor",
        (),
        {"__init__": lambda self, name=None: None, "PIXEL_FORMAT_JPG": "jpg", "PIXEL_FORMAT_RAW": "raw"},
    )
    realsense = ModuleType(module_names[2])
    realsense.RealsenseSensor = type(
        "RealsenseSensor",
        (),
        {"__init__": lambda self, name=None: None, "PIXEL_FORMAT_JPG": "jpg", "PIXEL_FORMAT_RAW": "raw"},
    )
    v4l2 = ModuleType(module_names[3])
    v4l2.V4l2Sensor = type("V4l2Sensor", (), {"__init__": lambda self, name=None: None, "PIXEL_FORMAT_JPG": "jpg"})
    sys.modules.update(dict(zip(module_names, (alicia, cv2_sensor, realsense, v4l2), strict=True)))
    try:
        sys.modules.pop("robot.dual_alicia_piper_robot", None)
        yield importlib.import_module("robot.dual_alicia_piper_robot")
    finally:
        sys.modules.pop("robot.dual_alicia_piper_robot", None)
        for name, module in previous.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module


@pytest.fixture(scope="module")
def single_piper_module(piper_modules):
    """导入真实单臂类；pyAgxArm 仍由 piper_modules 替代。"""
    return importlib.import_module("robot.single_piper_robot")


class _JointRobot:
    def __init__(self):
        self.commands = []

    def move_j(self, joint):
        self.commands.append(joint)


class _FailingCameraSensor:
    def get_information(self):
        raise OSError("camera offline")


def _assert_compatibility_camera_error_preserves_name(robot):
    first_camera = robot.IMAGE_NAMES[0]
    robot.sensors = {first_camera: _FailingCameraSensor()}

    with pytest.raises(CameraReadError, match=first_camera) as raised:
        robot.get_observation_images()

    assert raised.value.camera_name == first_camera
    assert isinstance(raised.value.cause, OSError)


def test_dual_piper_compatibility_camera_error_preserves_name(piper_modules):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)

    _assert_compatibility_camera_error_preserves_name(robot)


def test_dual_alicia_compatibility_camera_error_preserves_name(dual_alicia_module):
    robot = dual_alicia_module.DualAliciaPiperRobot.__new__(dual_alicia_module.DualAliciaPiperRobot)

    _assert_compatibility_camera_error_preserves_name(robot)


class _MitRobot:
    OPTIONS = SimpleNamespace(EFFECTOR=SimpleNamespace(AGX_GRIPPER="gripper"))

    def __init__(self):
        self.commands = []

    def set_joint_limits_enabled(self, enabled):
        self.joint_limits_enabled = enabled

    def init_effector(self, kind):
        return kind

    def connect(self, *, start_read_thread):
        self.start_read_thread = start_read_thread

    def get_joint_angles(self):
        return SimpleNamespace(msg=np.arange(6, dtype=np.float64))

    def set_follower_mode(self):
        self.follower_mode = True

    def enable(self):
        return True

    def move_mit(self, **command):
        self.commands.append(command)


class _RecordingController:
    def __init__(self, joint_offset=0.0):
        self.joint_offset = joint_offset
        self.joints = []
        self.grippers = []

    def set_joint(self, joint):
        command = np.asarray(joint, dtype=np.float64)
        self.joints.append(command.copy())
        return command + self.joint_offset

    def set_gripper(self, gripper):
        self.grippers.append(gripper)


class _GripperRobot:
    def __init__(self):
        self.commands = []

    def move_gripper_m(self, value):
        self.commands.append(value)


class _MasterController:
    def __init__(self, joint, gripper):
        self.joint = joint
        self.gripper = gripper

    def get_joint(self):
        return self.joint

    def get_gripper(self):
        return self.gripper


class _FollowerController(_RecordingController):
    def __init__(self, joint=None, gripper=None, joint_offset=0.0):
        super().__init__(joint_offset)
        self.joint = joint
        self.gripper = gripper

    def get_joint(self):
        return self.joint

    def get_gripper(self):
        return self.gripper


def _assert_invalid_teleop_input_is_ignored(robot, monkeypatch, *, warns):
    robot.target_action = np.full(robot.JOINT + robot.GRIPPER, 0.5)
    expected = robot.target_action.copy()
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    assert robot.enable_teleop()
    control_state = np.zeros(robot.JOINT + robot.GRIPPER)
    robot._refresh_teleop_target(control_state)
    robot._refresh_teleop_target(control_state)

    np.testing.assert_array_equal(robot.target_action, expected)
    warning_count = len([args for args in warnings if "Ignoring invalid teleop target" in str(args)])
    assert warning_count == int(warns)


def test_pose_teleop_absolute_locks_unselected_axes(piper_modules, monkeypatch):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    BaseRobot.__init__(robot, {"init_joint": [0.0] * robot.JOINT})
    master_joint = np.arange(robot.JOINT, dtype=np.float64)
    slave_joint = np.arange(robot.JOINT, dtype=np.float64) + 20.0
    master_pose = np.array([1, 2, 3, 0.1, 0.2, 0.3, 4, 5, 6, 0.4, 0.5, 0.6], dtype=np.float64)
    slave_pose = np.array([10, 11, 12, 1.1, 1.2, 1.3, 13, 14, 15, 1.4, 1.5, 1.6], dtype=np.float64)
    monkeypatch.setattr(
        robot, "_pose_of_joints", lambda q: master_pose if np.array_equal(q, master_joint) else slave_pose
    )
    seen = {}
    assert robot.enable_teleop("absolute", "pose", ["x", "yaw"])
    robot._capture_teleop_anchor(
        robot.interleave_state(master_joint, np.array([0.25, 0.75])),
        robot.interleave_state(slave_joint, np.array([0.5, 0.5])),
    )

    def solve(pose, kind, **kwargs):
        del kind, kwargs
        seen["pose"] = np.asarray(pose).copy()
        return slave_joint

    monkeypatch.setattr(robot, "_prepare_target", solve)
    robot._pose_teleop_target(master_joint)
    expected = slave_pose.copy()
    expected[[0, 6]] = master_pose[[0, 6]]
    expected[[5, 11]] = master_pose[[5, 11]]
    np.testing.assert_allclose(seen["pose"], expected)


def test_pose_teleop_delta_uses_pose_anchor_and_wraps_rotation(piper_modules, monkeypatch):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    BaseRobot.__init__(robot, {"init_joint": [0.0] * robot.JOINT})
    master_ref_joint = np.zeros(robot.JOINT)
    master_now_joint = np.ones(robot.JOINT)
    slave_joint = np.full(robot.JOINT, 2.0)
    master_ref_pose = np.zeros(robot.POSE)
    master_now_pose = np.zeros(robot.POSE)
    master_now_pose[[0, 6]] = [0.2, -0.1]
    master_now_pose[[5, 11]] = [np.pi + 0.2, -np.pi - 0.3]
    slave_pose = np.full(robot.POSE, 0.5)

    def fk(q):
        if np.array_equal(q, master_ref_joint):
            return master_ref_pose
        if np.array_equal(q, master_now_joint):
            return master_now_pose
        return slave_pose

    monkeypatch.setattr(robot, "_pose_of_joints", fk)
    seen = {}

    def solve(pose, kind, **kwargs):
        del kind, kwargs
        seen["pose"] = np.asarray(pose).copy()
        return slave_joint

    monkeypatch.setattr(robot, "_prepare_target", solve)
    assert robot.enable_teleop("delta", "pose", ["x", "yaw"])
    robot._capture_teleop_anchor(
        robot.interleave_state(master_ref_joint, np.array([0.25, 0.75])),
        robot.interleave_state(slave_joint, np.array([0.5, 0.5])),
    )
    robot._pose_teleop_target(master_now_joint)

    expected = slave_pose.copy()
    expected[[0, 6]] += [0.2, -0.1]
    expected[[5, 11]] += [-np.pi + 0.2, np.pi - 0.3]
    expected[[5, 11]] = (expected[[5, 11]] + np.pi) % (2 * np.pi) - np.pi
    np.testing.assert_allclose(seen["pose"], expected)


@pytest.mark.parametrize(
    ("joint", "torque_ff", "message"),
    [
        (np.zeros(5), None, "input size must be 6"),
        (np.zeros(6), np.zeros(5), "torque_ff size must be 6"),
    ],
)
def test_piper_set_joint_rejects_invalid_dimensions_before_sdk_call(piper_modules, joint, torque_ff, message):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    robot = _JointRobot()
    controller.robot = robot

    with pytest.raises(ValueError, match=message):
        controller.set_joint(joint, torque_ff)

    assert robot.commands == []


def test_piper_set_joint_returns_the_clipped_sdk_command(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    robot = _JointRobot()
    controller.robot = robot
    controller.ctrl_mode = "joint"
    limits = controller_module._KINEMATICS.joint_limits
    requested = limits[:, 1] + 1.0

    actual = controller.set_joint(requested)

    np.testing.assert_allclose(actual, limits[:, 1])
    np.testing.assert_allclose(robot.commands, [limits[:, 1]])


def test_piper_rejects_internal_non_finite_feedforward_before_sdk_call(piper_modules, monkeypatch):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    robot = _MitRobot()
    controller.robot = robot
    controller.gravity = SimpleNamespace(active=True)
    monkeypatch.setattr(controller, "_gravity_torque_ff", lambda: np.full(6, np.nan))

    with pytest.raises(ValueError, match="non-finite torque"):
        controller.set_joint(np.zeros(6))

    assert robot.commands == []


def test_inactive_gravity_keeps_mit_profile_torque_reference(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    controller.robot = _MitRobot()
    controller.gravity = SimpleNamespace(active=False)
    controller.mit_profile = SimpleNamespace(
        joints=[SimpleNamespace(vel_ref=0.0, kp=10.0, kd=1.0, t_ref=0.1 * (index + 1)) for index in range(6)]
    )

    controller.set_joint(np.zeros(6))

    np.testing.assert_allclose([command["t_ff"] for command in controller.robot.commands], np.arange(1, 7) * 0.1)
    np.testing.assert_allclose(controller.last_tau_ff, np.arange(1, 7) * 0.1)


def test_tau_ff_snapshot_updates_only_after_complete_sdk_submission(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    robot = _MitRobot()
    controller.robot = robot
    controller.last_tau_ff = np.full(6, -1.0)
    calls = 0

    def fail_mid_command(**command):
        nonlocal calls
        calls += 1
        robot.commands.append(command)
        if calls == 3:
            raise RuntimeError("CAN write failed")

    robot.move_mit = fail_mid_command
    with pytest.raises(RuntimeError, match="CAN write failed"):
        controller.set_joint(np.zeros(6), torque_ff=np.arange(6, dtype=np.float64))

    np.testing.assert_allclose(controller.last_tau_ff, -1.0)


@pytest.mark.parametrize(("key", "value"), [("alpha", float("nan")), ("alpha", -1.0), ("t_ff_limit", float("nan"))])
def test_piper_rejects_invalid_gravity_config(piper_modules, key, value):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")

    with pytest.raises(ValueError, match="有限"):
        controller.enable_gravity_compensation({key: value})


@pytest.mark.parametrize(("key", "value"), [("alpha", "bad"), ("t_ff_limit", "bad")])
def test_piper_gravity_number_errors_name_the_invalid_key(piper_modules, key, value):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")

    with pytest.raises(ValueError, match=rf"robot\.gravity\.{key} "):
        controller.enable_gravity_compensation({key: value})


@pytest.mark.parametrize("value", [False, 0, [], ""])
def test_piper_rejects_invalid_gravity_params_type(piper_modules, value):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")

    with pytest.raises(ValueError, match=r"robot\.gravity\.params"):
        controller.enable_gravity_compensation({"params": value})


def test_piper_rejects_invalid_selected_gravity_params_path(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")

    with pytest.raises(ValueError, match=r"robot\.gravity\.params"):
        controller.enable_gravity_compensation({"params": {"test": False, "default": "gravity/piper_6dof.json"}})


@pytest.mark.parametrize("params", ["../gravity.json", "/tmp/gravity.json"])
def test_piper_rejects_gravity_params_outside_config_dir(piper_modules, params):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")

    with pytest.raises(ValueError, match=r"robot\.gravity\.params 路径不合法"):
        controller.enable_gravity_compensation({"params": params})


def test_control_detail_reuses_resolved_mit_profile_snapshot(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    expected = [{"source": "profile"}]
    controller.mit_profile = SimpleNamespace(name="capture", params=lambda: expected)

    assert controller.control_detail["mit_params"] is expected


def test_piper_connect_uses_resolved_mit_profile(piper_modules, monkeypatch):
    controller_module, _ = piper_modules
    profile_module = importlib.import_module("robot.controller.piper_mit_profiles")
    selected = profile_module.resolve_mit_profiles(
        {
            "mit": {
                "profile": "capture",
                "profiles": {
                    "capture": [
                        {"vel_ref": 0.1 * (i + 1), "kp": i + 1, "kd": 0.5 + i, "t_ref": 0.01 * (i + 1)}
                        for i in range(6)
                    ]
                },
            }
        },
        ("follower",),
    )["follower"]
    robot = _MitRobot()
    monkeypatch.setattr(controller_module.AgxArmFactory, "create_arm", lambda config: robot, raising=False)
    controller = controller_module.PiperController("test")
    controller._gravity_warned = "stale gravity warning"
    controller._motor_state_error = "stale motor-state warning"

    # 旧公开契约的第 5 个位置参数是 mit_profile；新增 gravity 不能占掉这个位置。
    controller.connect("can0", "mit", "follower", controller_module.PiperFW.V188, selected)
    controller.set_joint(np.zeros(6))

    assert controller.mit_profile.name == "capture"
    assert controller._gravity_warned is None
    assert controller._motor_state_error is None
    # 四个字段全部进入 move_mit：只断言 kp 会漏掉 v_des / kd / t_ff 回落。
    assert [command["v_des"] for command in robot.commands] == [0.1 * (i + 1) for i in range(6)]
    assert [command["kp"] for command in robot.commands] == [float(i + 1) for i in range(6)]
    assert [command["kd"] for command in robot.commands] == [0.5 + i for i in range(6)]
    assert [command["t_ff"] for command in robot.commands] == [0.01 * (i + 1) for i in range(6)]


def test_piper_rejects_invalid_gravity_config_before_creating_sdk_arm(piper_modules, monkeypatch):
    controller_module, _ = piper_modules
    created = []
    monkeypatch.setattr(
        controller_module.AgxArmFactory,
        "create_arm",
        lambda config: created.append(config),
        raising=False,
    )
    controller = controller_module.PiperController("test")

    with pytest.raises(ValueError, match="有限"):
        controller.connect(role="follower", gravity={"alpha": float("nan")})

    assert created == []
    assert controller.robot is None


def test_piper_rejects_invalid_control_mode_before_creating_sdk_arm(piper_modules, monkeypatch):
    controller_module, _ = piper_modules
    created = []
    monkeypatch.setattr(
        controller_module.AgxArmFactory,
        "create_arm",
        lambda config: created.append(config),
        raising=False,
    )

    with pytest.raises(ValueError, match="expected mit or joint"):
        controller_module.PiperController("test").connect(ctrl_mode="unsupported")

    assert created == []


def test_piper_connect_failure_rolls_back_sdk_connection(piper_modules, monkeypatch):
    controller_module, _ = piper_modules

    class FailingModeRobot(_MitRobot):
        def __init__(self):
            super().__init__()
            self.disconnect_calls = 0

        def set_follower_mode(self):
            raise RuntimeError("mode switch failed")

        def disconnect(self):
            self.disconnect_calls += 1

    robot = FailingModeRobot()
    monkeypatch.setattr(controller_module.AgxArmFactory, "create_arm", lambda config: robot, raising=False)
    controller = controller_module.PiperController("test")

    with pytest.raises(RuntimeError, match="mode switch failed"):
        controller.connect(role="follower")

    assert robot.disconnect_calls == 1
    assert controller.robot is None
    assert controller.gripper is None


def test_piper_disconnect_failure_preserves_handle_for_retry(piper_modules, monkeypatch):
    controller_module, _ = piper_modules

    class FlakyDisconnectRobot:
        def __init__(self):
            self.disconnect_calls = 0

        def disconnect(self):
            self.disconnect_calls += 1
            if self.disconnect_calls == 1:
                raise RuntimeError("disconnect failed")

    messages = []
    monkeypatch.setattr(controller_module, "debug_print", lambda *args: messages.append(args))
    robot = FlakyDisconnectRobot()
    controller = controller_module.PiperController("test")
    controller.robot = robot
    controller.gripper = object()

    with pytest.raises(RuntimeError, match="disconnect failed"):
        controller.disconnect()

    assert controller.robot is robot
    assert controller.gripper is not None
    assert not any("Disconnected from Piper" in str(message) for message in messages)

    controller.disconnect()
    assert robot.disconnect_calls == 2
    assert controller.robot is None
    assert controller.gripper is None
    assert sum("Disconnected from Piper" in str(message) for message in messages) == 1


def test_piper_observer_connect_does_not_configure_or_enable_motion(piper_modules, monkeypatch):
    controller_module, _ = piper_modules
    robot = _MitRobot()
    monkeypatch.setattr(controller_module.AgxArmFactory, "create_arm", lambda config: robot, raising=False)

    controller = controller_module.PiperController("observer")
    controller.connect(role="observer")

    assert controller.role == "observer"
    assert robot.start_read_thread is True
    assert not hasattr(robot, "joint_limits_enabled")
    assert controller.gripper is None
    np.testing.assert_array_equal(controller.get_joint(), np.arange(6))
    with pytest.raises(RuntimeError, match="read-only"):
        controller.set_joint(np.zeros(6))

    for switch in (controller.set_leader_mode, controller.set_follower_mode):
        with pytest.raises(RuntimeError, match="cannot switch hardware roles"):
            switch()
    for write in (controller.move_leader_to_home, controller.restore_leader_drag_mode, controller.set_speed_percent):
        with pytest.raises(RuntimeError, match="observer connection is read-only"):
            write()
    assert not hasattr(robot, "leader_mode")
    assert not hasattr(robot, "follower_mode")


@pytest.mark.parametrize(
    "command",
    [
        lambda controller: controller.set_joint(np.zeros(6)),
        lambda controller: controller.set_pose(np.zeros(6)),
        lambda controller: controller.set_gripper(0.5),
    ],
)
def test_piper_leader_connection_rejects_follower_motion_commands(piper_modules, command):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("leader")
    controller.robot = _MitRobot()
    controller.gripper = _GripperRobot()
    controller.role = "leader"

    with pytest.raises(RuntimeError, match="leader connection is read-only"):
        command(controller)

    assert controller.robot.commands == []
    assert controller.gripper.commands == []


def test_motor_state_snapshot_reports_values_and_controller_read_interval(piper_modules, monkeypatch):
    controller_module, _ = piper_modules

    class CachedMotorRobot:
        def get_motor_states(self, index):
            return SimpleNamespace(
                msg=SimpleNamespace(position=index, velocity=[index * 2], torque=np.array([index * 3]))
            )

    times = iter((10.0, 10.006))
    monkeypatch.setattr(controller_module.time, "monotonic", lambda: next(times))
    controller = controller_module.PiperController("test")
    controller.robot = CachedMotorRobot()

    snapshot = controller.get_motor_state_snapshot()

    assert snapshot is not None
    np.testing.assert_array_equal(snapshot.q, np.arange(1, 7))
    np.testing.assert_array_equal(snapshot.vel, np.arange(1, 7) * 2)
    np.testing.assert_array_equal(snapshot.tau, np.arange(1, 7) * 3)
    assert snapshot.read_started_s == 10.0
    assert snapshot.read_finished_s == 10.006
    assert snapshot.read_duration_s == pytest.approx(0.006)


def test_motor_state_snapshot_turns_sdk_exception_into_missing_sample(piper_modules):
    controller_module, _ = piper_modules

    class BrokenRobot:
        def get_motor_states(self, index):
            raise RuntimeError("CAN cache unavailable")

    controller = controller_module.PiperController("test")
    controller.robot = BrokenRobot()

    assert controller.get_motor_state_snapshot() is None


def test_follower_joint_observation_keeps_sdk_batch_read_path(piper_modules):
    controller_module, _ = piper_modules

    class JointRobot:
        def __init__(self):
            self.motor_reads = 0

        def get_joint_angles(self):
            return SimpleNamespace(msg=np.arange(6, dtype=np.float64))

        def get_motor_states(self, index):
            self.motor_reads += 1
            raise AssertionError("ordinary joint observation must not use per-motor reads")

    controller = controller_module.PiperController("test")
    controller.robot = JointRobot()

    np.testing.assert_array_equal(controller.get_joint(), np.arange(6))
    assert controller.robot.motor_reads == 0


class _RecordingConnect:
    def __init__(self):
        self.calls = []
        self.disconnect_calls = 0

    def connect(self, **kwargs):
        self.calls.append(kwargs)

    def disconnect(self):
        self.disconnect_calls += 1


def _dual_piper_config(robot_module, mit):
    return {
        "init_joint": [0.0] * 12,
        "init_gripper": [1.0, 1.0],
        "ports": {"left_master": "m_left", "right_master": "m_right", "left": "left", "right": "right"},
        "cameras": {name: f"sn-{name}" for name in robot_module.DualPiperRobot.IMAGE_NAMES},
        "mit": mit,
    }


def test_dual_piper_resolves_and_forwards_per_arm_mit_profiles(piper_modules):
    _, robot_module = piper_modules
    profile_module = importlib.import_module("robot.controller.piper_mit_profiles")
    config = _dual_piper_config(
        robot_module,
        {
            "profile": {"left": "compliant", "right": "default"},
            "profiles": {"compliant": [{"vel_ref": 0.0, "kp": 2.0, "kd": 0.5, "t_ref": 0.0}] * 6},
        },
    )
    robot = robot_module.DualPiperRobot(config)

    assert robot.mit_profiles_by_arm["left"].name == "compliant"
    assert robot.mit_profiles_by_arm["right"] is profile_module.DEFAULT_MIT_PROFILE

    # connect 的最后一跳：漏传 mit_profile 会让双臂静默回落 default，这里直接断言实际转发值。
    robot.controllers = {name: _RecordingConnect() for name in robot.controllers}
    robot.sensors = {name: _RecordingConnect() for name in robot.IMAGE_NAMES}
    robot.connect()

    assert robot.controllers["left_arm"].calls[0]["mit_profile"].name == "compliant"
    assert robot.controllers["right_arm"].calls[0]["mit_profile"].name == "default"


def test_dual_piper_camera_pixel_format_preserves_compatibility_mode(piper_modules):
    _, robot_module = piper_modules
    config = _dual_piper_config(robot_module, {"profile": "default"})

    compatibility_robot = robot_module.DualPiperRobot(config)
    compatibility_robot.controllers = {name: _RecordingConnect() for name in compatibility_robot.controllers}
    compatibility_robot.sensors = {name: _RecordingConnect() for name in compatibility_robot.IMAGE_NAMES}
    compatibility_robot.connect()

    assert all(
        sensor.calls[0]["pixel_format"] == robot_module.RealsenseSensor.PIXEL_FORMAT_JPG
        for sensor in compatibility_robot.sensors.values()
    )

    multirate_robot = robot_module.DualPiperRobot(config)
    profile = {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
    multirate_robot.configure_camera_profiles({name: profile for name in multirate_robot.IMAGE_NAMES})
    multirate_robot.controllers = {name: _RecordingConnect() for name in multirate_robot.controllers}
    multirate_robot.sensors = {name: _RecordingConnect() for name in multirate_robot.IMAGE_NAMES}
    multirate_robot.connect()

    assert all(
        sensor.calls[0]
        == {
            "device": multirate_robot.camera_devices[name],
            "pixel_format": robot_module.RealsenseSensor.PIXEL_FORMAT_RAW,
            "enable_depth": False,
            "align_depth": False,
            "color_size": (640, 480),
            "color_fps": 30,
        }
        for name, sensor in multirate_robot.sensors.items()
    )


@pytest.mark.parametrize(
    ("mode", "enable_depth", "align_depth"),
    [("off", False, False), ("stream_only", True, False), ("aligned", True, True)],
)
def test_dual_piper_forwards_separate_depth_stream_and_alignment_modes(piper_modules, mode, enable_depth, align_depth):
    _, robot_module = piper_modules
    config = _dual_piper_config(robot_module, {"profile": "default"})
    robot = robot_module.DualPiperRobot(config)
    profile = {
        "width": 640,
        "height": 480,
        "stream_fps": 30,
        "read_hz": 30,
        "depth_mode": mode,
    }
    robot.configure_camera_profiles({name: profile for name in robot.IMAGE_NAMES})
    robot.controllers = {name: _RecordingConnect() for name in robot.controllers}
    robot.sensors = {name: _RecordingConnect() for name in robot.IMAGE_NAMES}

    robot.connect()

    assert all(sensor.calls[0]["enable_depth"] is enable_depth for sensor in robot.sensors.values())
    assert all(sensor.calls[0]["align_depth"] is align_depth for sensor in robot.sensors.values())


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("color_size", ("640", 480)),
        ("color_size", (640.5, 480)),
        ("color_size", ()),
        ("color_size", 640),
        ("color_fps", "30"),
        ("color_fps", 30.5),
    ],
)
def test_realsense_rejects_non_integer_color_profile(piper_modules, field, value):
    _, robot_module = piper_modules
    sensor = robot_module.RealsenseSensor("test")

    with pytest.raises(ValueError, match=f"Invalid {field}"):
        sensor.connect(device="unused", **{field: value})


def test_dual_piper_single_camera_uses_realsense_pixel_format_constant(piper_modules, monkeypatch):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    order = []
    sensor = SimpleNamespace(
        pixel_format="realsense-jpeg",
        get_information=lambda: (
            order.append("read")
            or {
                "color": b"jpeg",
                "timestamp_ns": 456,
                "timestamps_ns": {"color": 789},
                "timestamp_metadata": {"color": {"source": "global_time"}},
            }
        ),
    )
    robot.sensors = {"head": sensor}
    monkeypatch.setattr(robot_module.RealsenseSensor, "PIXEL_FORMAT_JPG", "realsense-jpeg")
    decoded = np.zeros((1, 1, 3), dtype=np.uint8)
    monkeypatch.setattr(robot_module.cv2, "imdecode", lambda color, mode: decoded)

    result = robot.get_observation_frame("head")

    assert order == ["read"]
    assert result["color"].shape == (1, 1, 3)
    assert result["timestamp_ns"] == 456
    assert result["timestamps_ns"] == {"color": 789}
    assert result["timestamp_metadata"] == {"color": {"source": "global_time"}}


def test_dual_piper_rejects_incomplete_arm_mapping_before_connecting(piper_modules):
    _, robot_module = piper_modules
    config = _dual_piper_config(robot_module, {"profile": {"left": "default"}})

    with pytest.raises(ValueError, match="must match"):
        robot_module.DualPiperRobot(config)


def test_single_piper_forwards_resolved_mit_profile_to_follower(single_piper_module):
    robot = single_piper_module.SinglePiperRobot(
        {
            "ports": {"left_master": "can0", "right": "can1"},
            "cameras": {"cam_head": "head", "cam_right_wrist": "wrist"},
            "mit": {
                "profile": "compliant",
                "profiles": {"compliant": [{"vel_ref": 0.0, "kp": 2.0, "kd": 0.5, "t_ref": 0.0}] * 6},
            },
        }
    )

    assert robot.mit_profiles_by_arm["right"].name == "compliant"

    robot.controllers = {name: _RecordingConnect() for name in robot.controllers}
    robot.sensors = {name: _RecordingConnect() for name in robot.IMAGE_NAMES}
    robot.connect()

    # 漏传 mit_profile 时控制器会静默回落 default，故断言实际转发值。
    assert robot.controllers["right_arm"].calls[0]["mit_profile"].name == "compliant"
    assert "mit_profile" not in robot.controllers["left_master"].calls[0]


def test_single_piper_connect_failure_rolls_back_all_controllers(single_piper_module):
    class FailingConnect(_RecordingConnect):
        def connect(self, **kwargs):
            super().connect(**kwargs)
            raise RuntimeError("follower connect failed")

    class FailingDisconnect(_RecordingConnect):
        def disconnect(self):
            super().disconnect()
            raise RuntimeError("leader disconnect failed")

    robot = single_piper_module.SinglePiperRobot(
        {
            "ports": {"left_master": "can0", "right": "can1"},
            "cameras": {"cam_head": "head", "cam_right_wrist": "wrist"},
        }
    )
    leader = FailingDisconnect()
    follower = FailingConnect()
    robot.controllers = {"left_master": leader, "right_arm": follower}
    robot.sensors = {name: _RecordingConnect() for name in robot.IMAGE_NAMES}

    # 清理自身失败不能覆盖原始连接错误，也不能阻止其余组件断开。
    with pytest.raises(RuntimeError, match="follower connect failed"):
        robot.connect()

    assert leader.disconnect_calls == 1
    assert follower.disconnect_calls == 1
    assert robot.ready is False


def test_dual_alicia_resolves_and_forwards_per_arm_mit_profiles(dual_alicia_module):
    robot = dual_alicia_module.DualAliciaPiperRobot(
        {
            "init_joint": [0.0] * 12,
            "init_gripper": [1.0, 1.0],
            "ports": {"left_master": "m_left", "right_master": "m_right", "left": "left", "right": "right"},
            "cameras": {name: f"dev-{name}" for name in dual_alicia_module.DualAliciaPiperRobot.IMAGE_NAMES},
            "mit": {
                "profile": {"left": "default", "right": "compliant"},
                "profiles": {"compliant": [{"vel_ref": 0.0, "kp": 2.0, "kd": 0.5, "t_ref": 0.0}] * 6},
            },
        }
    )

    assert robot.mit_profiles_by_arm["left"].name == "default"
    assert robot.mit_profiles_by_arm["right"].name == "compliant"

    robot.controllers = {name: _RecordingConnect() for name in robot.controllers}
    robot.sensors = {name: _RecordingConnect() for name in robot.IMAGE_NAMES}
    robot.connect()

    assert robot.controllers["left_arm"].calls[0]["mit_profile"].name == "default"
    assert robot.controllers["right_arm"].calls[0]["mit_profile"].name == "compliant"


def test_piper_set_joint_rejects_unsupported_mode_without_sdk_call(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    robot = _JointRobot()
    controller.robot = robot
    controller.ctrl_mode = "unsupported"

    with pytest.raises(RuntimeError, match="unsupported control mode"):
        controller.set_joint(np.zeros(6))

    assert robot.commands == []


def test_piper_set_gripper_rejects_non_finite_value_before_sdk_call(piper_modules):
    controller_module, _ = piper_modules
    controller = controller_module.PiperController("test")
    controller.robot = object()
    gripper = _GripperRobot()
    controller.gripper = gripper

    with pytest.raises(ValueError, match="must be finite"):
        controller.set_gripper(np.nan)

    assert gripper.commands == []


def test_dual_piper_deadzone_is_reflected_in_public_action(piper_modules):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    robot.name = "dual_piper"
    left = _RecordingController()
    right = _RecordingController()
    robot.controllers = {"left_arm": left, "right_arm": right}
    action = np.array([0.0] * robot.JOINT + [robot.GRIPPER_DEADZONE / 2, robot.GRIPPER_DEADZONE])

    robot._apply_action(action)

    assert left.grippers == [0.0]
    assert right.grippers == [robot.GRIPPER_DEADZONE]
    np.testing.assert_allclose(action[-2:], [0.0, robot.GRIPPER_DEADZONE])


def test_dual_piper_routes_joint_reads_and_identifies_failed_arm(piper_modules):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    robot.name = "dual_piper"
    left = _FollowerController(joint=np.arange(6), gripper=0.25)
    right = _FollowerController(joint=np.arange(6, 12), gripper=0.75)
    robot.controllers = {
        "left_arm": left,
        "right_arm": right,
    }

    np.testing.assert_allclose(robot.get_observation_joint(), np.arange(robot.JOINT))

    right.joint = None
    with pytest.raises(RuntimeError, match="arm 'right' joint read failed"):
        robot.get_observation_joint()


@pytest.mark.parametrize(
    ("side", "joint", "gripper", "warns"),
    [
        ("left", None, 0.25, False),
        ("left", np.zeros(6), None, False),
        ("left", np.zeros(1), 0.25, True),
        ("right", np.zeros(1), 0.75, True),
        ("left", [10**400] * 6, 0.25, True),
        ("left", np.full(6, np.nan), 0.25, True),
        ("right", np.full(6, np.inf), 0.75, True),
        ("left", np.zeros(6), "invalid", True),
        ("left", np.zeros(6), np.nan, True),
        ("right", np.zeros(6), np.inf, True),
    ],
)
def test_dual_piper_rejects_invalid_master_state_before_applying_offset(
    piper_modules, monkeypatch, side, joint, gripper, warns
):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    BaseRobot.__init__(robot, {"init_joint": [0.0] * robot.JOINT})
    robot.controllers = {
        "left_master": _MasterController(np.zeros(6), 0.25),
        "right_master": _MasterController(np.zeros(6), 0.75),
    }
    controller = robot.controllers[f"{side}_master"]
    controller.joint = joint
    controller.gripper = gripper
    _assert_invalid_teleop_input_is_ignored(robot, monkeypatch, warns=warns)


def test_dual_piper_master_target_returns_separate_segments(piper_modules):
    _, robot_module = piper_modules
    robot = robot_module.DualPiperRobot.__new__(robot_module.DualPiperRobot)
    left_joint = np.arange(6, dtype=np.float64)
    right_joint = np.arange(6, 12, dtype=np.float64)
    robot.controllers = {
        "left_master": _MasterController(left_joint, 0.25),
        "right_master": _MasterController(right_joint, 0.75),
    }

    joints = robot._get_teleop_target()
    gripper = robot._get_teleop_gripper()

    assert joints.dtype == np.float32
    assert gripper.dtype == np.float32
    np.testing.assert_allclose(joints, [0, 1.1, 2, 3, 4, 5, 6, 7.1, 8, 9, 10, 11])
    np.testing.assert_allclose(gripper, [0.25, 0.75])
    np.testing.assert_array_equal(left_joint, np.arange(6))
    np.testing.assert_array_equal(right_joint, np.arange(6, 12))


@pytest.mark.parametrize(
    ("side", "joint", "gripper", "warns"),
    [
        ("left", None, 0.25, False),
        ("left", np.zeros(6), None, False),
        ("right", np.zeros(1), 0.75, True),
        ("left", [10**400] * 6, 0.25, True),
        ("left", np.full(6, np.nan), 0.25, True),
        ("left", np.zeros(6), "invalid", True),
        ("right", np.zeros(6), np.inf, True),
    ],
)
def test_dual_alicia_invalid_master_segment_keeps_target(dual_alicia_module, monkeypatch, side, joint, gripper, warns):
    robot = dual_alicia_module.DualAliciaPiperRobot.__new__(dual_alicia_module.DualAliciaPiperRobot)
    BaseRobot.__init__(robot, {"init_joint": [0.0] * robot.JOINT})
    robot.controllers = {
        "left_master": _MasterController(np.zeros(6), 0.25),
        "right_master": _MasterController(np.zeros(6), 0.75),
    }
    controller = robot.controllers[f"{side}_master"]
    controller.joint = joint
    controller.gripper = gripper
    _assert_invalid_teleop_input_is_ignored(robot, monkeypatch, warns=warns)


@pytest.mark.parametrize(
    ("joint", "warns"),
    [
        (None, False),
        (np.zeros(1), True),
        ([10**400] * 6, True),
        (np.full(6, np.nan), True),
    ],
)
def test_single_piper_invalid_leader_joint_keeps_target(single_piper_module, monkeypatch, joint, warns):
    robot = single_piper_module.SinglePiperRobot.__new__(single_piper_module.SinglePiperRobot)
    BaseRobot.__init__(robot, {"init_joint": [0.0] * robot.JOINT})
    robot.controllers = {"left_master": SimpleNamespace(get_leader_joint_angles=lambda: joint)}
    _assert_invalid_teleop_input_is_ignored(robot, monkeypatch, warns=warns)


def test_single_piper_preserves_legacy_home_and_writes_back_normalized_action(single_piper_module):
    legacy_home = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.75]
    robot = single_piper_module.SinglePiperRobot(
        {
            "init_qpos": legacy_home,
            "ports": {"left_master": "can0", "right": "can1"},
            "cameras": {"cam_head": "head", "cam_right_wrist": "wrist"},
        }
    )
    follower = _FollowerController(joint=None, gripper=0.5, joint_offset=0.1)
    robot.controllers["right_arm"] = follower

    np.testing.assert_allclose(robot.init_joint, legacy_home[:6])
    np.testing.assert_allclose(robot.init_gripper, legacy_home[6:])
    follower.joint = np.zeros(robot.JOINT)
    np.testing.assert_allclose(robot.get_observation_joint(), 0.0)
    np.testing.assert_allclose(robot.get_observation_gripper(), [0.5])

    follower.joint = None
    with pytest.raises(RuntimeError, match="joint read failed"):
        robot.get_observation_joint()

    action = np.array([0.0] * robot.JOINT + [0.5])
    robot._apply_action(action)

    np.testing.assert_allclose(follower.joints, [np.zeros(robot.JOINT)])
    np.testing.assert_allclose(action[: robot.JOINT], 0.1)
    assert follower.grippers == [0.5]
    assert action[-1] == 0.5


def test_dual_alicia_routes_slave_commands_and_master_target(dual_alicia_module):
    robot = dual_alicia_module.DualAliciaPiperRobot.__new__(dual_alicia_module.DualAliciaPiperRobot)
    robot.name = "dual_alicia_piper"
    left = _RecordingController(0.1)
    right = _RecordingController(0.2)
    robot.controllers = {
        "left_arm": left,
        "right_arm": right,
        "left_master": _MasterController(np.arange(6), 0.25),
        "right_master": _MasterController(np.arange(6, 12), 0.75),
    }
    action = np.arange(robot.JOINT + robot.GRIPPER, dtype=np.float64)

    robot._apply_action(action)
    joints = robot._get_teleop_target()
    gripper = robot._get_teleop_gripper()

    np.testing.assert_array_equal(left.joints, [np.arange(6)])
    np.testing.assert_array_equal(right.joints, [np.arange(6, 12)])
    assert left.grippers == [12.0]
    assert right.grippers == [13.0]
    np.testing.assert_allclose(action[:6], np.arange(6) + 0.1)
    np.testing.assert_allclose(action[6:12], np.arange(6, 12) + 0.2)
    np.testing.assert_array_equal(action[12:], [12, 13])
    np.testing.assert_array_equal(joints, np.arange(robot.JOINT))
    np.testing.assert_array_equal(gripper, [0.25, 0.75])


# ---- 重力前馈装载（运动学必须提供 model_sha256 / prefix_transforms）-----------------------------


def test_enable_gravity_compensation_loads_shipped_params(piper_modules, tmp_path, monkeypatch):
    """默认配置应能装载，且回归器依赖的运动学指纹与逐连杆位姿契约都可用。"""
    controller_module, _ = piper_modules
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))  # 无本地副本 → 读包内随包参数
    controller = controller_module.PiperController("test")

    assert controller.enable_gravity_compensation({}) is True
    assert controller.gravity is not None and controller.gravity.active
    assert controller.control_detail["gravity"]["params"] == "gravity/piper_6dof.json"
    np.testing.assert_allclose(controller.gravity.torque(np.zeros(6)), controller.gravity.model.torque(np.zeros(6)))
    assert controller.control_mode == "mit+gravity"


def test_enable_gravity_compensation_degrades_on_missing_params(piper_modules, tmp_path, monkeypatch):
    """参数不可用 → 返回 False 且不留下半装状态（``t_ff`` 回落纯位置环），控制照跑。"""
    controller_module, _ = piper_modules
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    controller = controller_module.PiperController("test")

    assert controller.enable_gravity_compensation({"params": "gravity/does_not_exist.json"}) is False
    assert controller.gravity is None
    assert controller.control_mode == "mit"


def test_enable_gravity_compensation_honours_per_arm_override(piper_modules, tmp_path, monkeypatch):
    """``arms.<控制器名>.params`` 覆盖缺省路径；``enabled: false`` 直接不装（连参数都不读）。"""
    controller_module, _ = piper_modules
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    controller = controller_module.PiperController("test")

    assert controller.enable_gravity_compensation({"enabled": False}) is False
    assert controller.gravity is None

    section = {"params": "gravity/does_not_exist.json", "arms": {"test": {"params": "gravity/piper_6dof.json"}}}
    assert controller.enable_gravity_compensation(section) is True
    assert controller.gravity.active
