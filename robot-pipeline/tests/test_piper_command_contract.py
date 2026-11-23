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
from robot.base_robot import BaseRobot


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
    cv2_sensor.Cv2Sensor = type("Cv2Sensor", (), {"__init__": lambda self, name=None: None})
    realsense = ModuleType(module_names[2])
    realsense.RealsenseSensor = type("RealsenseSensor", (), {"__init__": lambda self, name=None: None})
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

    controller.connect(role="test", mit_profile=selected)
    controller.set_joint(np.zeros(6))

    assert controller.mit_profile.name == "capture"
    # 四个字段全部进入 move_mit：只断言 kp 会漏掉 v_des / kd / t_ff 回落。
    assert [command["v_des"] for command in robot.commands] == [0.1 * (i + 1) for i in range(6)]
    assert [command["kp"] for command in robot.commands] == [float(i + 1) for i in range(6)]
    assert [command["kd"] for command in robot.commands] == [0.5 + i for i in range(6)]
    assert [command["t_ff"] for command in robot.commands] == [0.01 * (i + 1) for i in range(6)]


class _RecordingConnect:
    def __init__(self):
        self.calls = []

    def connect(self, **kwargs):
        self.calls.append(kwargs)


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


def test_dual_piper_rejects_incomplete_arm_mapping_before_connecting(piper_modules):
    _, robot_module = piper_modules
    config = _dual_piper_config(robot_module, {"profile": {"left": "default"}})

    with pytest.raises(ValueError, match="must match"):
        robot_module.DualPiperRobot(config)


def test_single_piper_forwards_resolved_mit_profile_to_follower(single_piper_module):
    robot = single_piper_module.SinglePiperRobot(
        {
            "ports": {"leader": "can0", "follower": "can1"},
            "mit": {
                "profile": "compliant",
                "profiles": {"compliant": [{"vel_ref": 0.0, "kp": 2.0, "kd": 0.5, "t_ref": 0.0}] * 6},
            },
        }
    )

    assert robot.mit_profiles_by_arm["follower"].name == "compliant"

    robot.controllers = {name: _RecordingConnect() for name in robot.controllers}
    robot.connect()

    # 漏传 mit_profile 时控制器会静默回落 default，故断言实际转发值。
    assert robot.controllers["follower"].calls[0]["mit_profile"].name == "compliant"
    assert "mit_profile" not in robot.controllers["leader"].calls[0]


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
    robot.controllers = {"leader": SimpleNamespace(get_leader_joint_angles=lambda: joint)}
    _assert_invalid_teleop_input_is_ignored(robot, monkeypatch, warns=warns)


def test_single_piper_preserves_legacy_home_and_writes_back_normalized_action(single_piper_module):
    legacy_home = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.75]
    robot = single_piper_module.SinglePiperRobot(
        {"init_qpos": legacy_home, "ports": {"leader": "can0", "follower": "can1"}}
    )
    follower = _FollowerController(joint=None, gripper=0.5, joint_offset=0.1)
    robot.controllers["follower"] = follower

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
