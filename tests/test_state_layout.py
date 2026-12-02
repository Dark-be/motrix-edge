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

"""状态 / 实际执行向量的布局（robot-pipeline 侧）。

钉住现行观测契约：

- ``observations/qpos``（状态）与 ``action``（实际执行指令）**同维同布局**——每臂「**值 + 夹爪**」交错
  （双臂 7 + 7 = 14、单臂 7）；夹爪**不再单独成观测键**，就是每臂块的末位；
- 逐维含义由 ``state_layout()`` 自描述（``{index, arm, kind, name}``）；
- ``dual_piper`` 声明并执行 ``pose`` / ``pose_delta``；非 Piper 机器人保持 ``joint`` / ``gripper``，
  不得因共享基类或测试用虚拟运动学而意外广告 Cartesian 能力。

硬件 SDK 只装在机器人端；本文件由 ``_stub_hardware_sdks()`` 注入离线占位模块。
"""

import importlib
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from motrix_edge.adapter.base import ActionSpace
from motrix_edge.adapter.dual_alicia_piper_adapter import DualAliciaPiperAdapter

_REPO_ROOT = Path(__file__).resolve().parents[1]
_ROBOT_PIPELINE_SRC = _REPO_ROOT / "robot-pipeline" / "src"
_QPOS = [0.0] * 12  # joint 空间：每臂 6 关节角 × 2 臂
_GRIPPER = [1.0, 1.0]  # gripper 空间：每臂 1 夹爪 × 2 臂（1 = 张开）
# 硬件接线必填（robot.ports / robot.cameras）：离线测试给占位值（不连真机）
_DEVICES = {
    "ports": {"left_master": "can0", "right_master": "can1", "left": "can2", "right": "can3"},
    "cameras": {"cam_head": "cam-head", "cam_left_wrist": "cam-lw", "cam_right_wrist": "cam-rw"},
}
_ROBOT_PIPELINE_MODULE_PREFIXES = ("config", "robot", "utils")
_STUB_MODULE_NAMES = {
    "alicia_d_sdk",
    "alicia_d_sdk.utils",
    "alicia_d_sdk.utils.logger",
    "pyAgxArm",
    "pyrealsense2",
    "v4l2",
}


@pytest.fixture(scope="module", autouse=True)
def _restore_robot_pipeline_import_state():
    """模块结束后移除本文件注入的导入路径与占位模块，避免污染根测试会话。"""
    original_path = list(sys.path)
    original_modules = set(sys.modules)
    yield
    sys.path[:] = original_path
    for name in set(sys.modules) - original_modules:
        if name in _STUB_MODULE_NAMES or any(
            name == prefix or name.startswith(f"{prefix}.") for prefix in _ROBOT_PIPELINE_MODULE_PREFIXES
        ):
            sys.modules.pop(name, None)


def _stub_hardware_sdks() -> None:
    """硬件 SDK 只装在机器人端：本机离线测试用占位模块（导入期只需这些名字存在）。"""
    if "alicia_d_sdk" not in sys.modules:
        sdk = types.ModuleType("alicia_d_sdk")
        sdk.__path__ = []
        sdk.create_robot = lambda *args, **kwargs: None
        utils = types.ModuleType("alicia_d_sdk.utils")
        utils.__path__ = []
        logger = types.ModuleType("alicia_d_sdk.utils.logger")
        logger.BeautyLogger = type("BeautyLogger", (), {"__init__": lambda self, **kwargs: None})
        logger.LogLevel = type("LogLevel", (), {"ERROR": "ERROR"})
        sys.modules["alicia_d_sdk"] = sdk
        sys.modules["alicia_d_sdk.utils"] = utils
        sys.modules["alicia_d_sdk.utils.logger"] = logger
    if "pyAgxArm" not in sys.modules:
        sdk = types.ModuleType("pyAgxArm")
        sdk.AgxArmFactory = type("AgxArmFactory", (), {})
        sdk.ArmModel = type("ArmModel", (), {})
        sdk.PiperFW = type("PiperFW", (), {"V188": "V188"})
        sdk.create_agx_arm_config = lambda *args, **kwargs: {}
        sys.modules["pyAgxArm"] = sdk
    for name in ("pyrealsense2", "v4l2"):
        if name not in sys.modules:
            sys.modules[name] = types.ModuleType(name)


def _load(module_name: str):
    """从 robot-pipeline/src 导入模块（离线，占位硬件 SDK）。"""
    _stub_hardware_sdks()
    if str(_ROBOT_PIPELINE_SRC) not in sys.path:
        sys.path.insert(0, str(_ROBOT_PIPELINE_SRC))
    return importlib.import_module(module_name)


class _FakeArm:
    """假 PiperController：只做关节 / 夹爪读写（布局测试不碰运动学）。"""

    def __init__(self, joint=None, gripper=1.0):
        self.joint = None if joint is None else np.asarray(joint, dtype=np.float64)
        self.gripper = None if gripper is None else float(gripper)

    def get_joint(self):
        return None if self.joint is None else self.joint.copy()

    def get_gripper(self):
        return None if self.gripper is None else self.gripper

    def set_joint(self, joint, torque_ff=None):
        self.joint = np.asarray(joint, dtype=np.float64).copy()
        return self.joint.copy()

    def set_gripper(self, value):
        self.gripper = float(value)


@pytest.fixture(scope="module")
def dual_piper():
    """导入 robot-pipeline 的 DualPiperRobot。"""
    return _load("robot.dual_piper_robot")


@pytest.fixture(scope="module")
def single_piper():
    """导入 robot-pipeline 的 SinglePiperRobot。"""
    return _load("robot.single_piper_robot")


@pytest.fixture(scope="module")
def dual_alicia_piper():
    """导入 robot-pipeline 的 DualAliciaPiperRobot。"""
    return _load("robot.dual_alicia_piper_robot")


def _robot(module, *, left_joint=(0.0,) * 6, right_joint=(0.0,) * 6, grippers=(0.4, 0.6)):
    robot = module.DualPiperRobot(robot_config={"init_joint": _QPOS, "init_gripper": _GRIPPER, **_DEVICES})
    robot.controllers = {
        "left_arm": _FakeArm(left_joint, grippers[0]),
        "right_arm": _FakeArm(right_joint, grippers[1]),
        "left_master": _FakeArm(None),
        "right_master": _FakeArm(None),
    }
    return robot


def _commit_now(commit):
    commit()


def _cartesian_test_robot(module, *, grippers=(0.2, 0.8)):
    """用显式测试子类开启虚拟 Cartesian 后端，不改变生产 TestRobot 的公开能力。"""

    class CartesianTestRobot(module.TestRobot):
        ACTION_SPACES = (
            module.BaseRobot.ACTION_SPACE_JOINT,
            module.BaseRobot.ACTION_SPACE_POSE,
            module.BaseRobot.ACTION_SPACE_POSE_DELTA,
            module.BaseRobot.ACTION_SPACE_GRIPPER,
        )

    return CartesianTestRobot({"init_joint": [0.0] * 12, "init_gripper": list(grippers)})


# ---- 状态 / 实际执行向量：每臂「值 + 夹爪」--------------------------------------


def test_state_vector_is_per_arm_value_then_gripper(dual_piper):
    """状态向量 = 每臂「关节 6 + 夹爪 1」交错（左先右后），夹爪不再单独成键。"""
    robot = _robot(dual_piper, left_joint=np.arange(6), right_joint=np.arange(6) + 10, grippers=(0.4, 0.6))
    state = robot.sample_state()

    assert state[robot.KEY_QPOS].tolist() == pytest.approx([0, 1, 2, 3, 4, 5, 0.4, 10, 11, 12, 13, 14, 15, 0.6])
    assert "observations/gripper" not in state  # 夹爪就在状态向量里，不再有独立键
    assert robot.state_vector_dim() == 14 and robot.state_value_dim_per_arm() == 6


def test_single_piper_hardware_boundary_rejects_non_finite_gripper(single_piper):
    robot = single_piper.SinglePiperRobot(
        robot_config={
            "ports": {"left_master": "can0", "right": "can1"},
            "cameras": {"cam_head": "head", "cam_right_wrist": "right-wrist"},
        }
    )
    follower = _FakeArm(np.zeros(6), 1.0)
    robot.controllers = {"left_master": _FakeArm(None), "right_arm": follower}

    with pytest.raises(ValueError, match="finite"):
        robot._apply_action(np.concatenate([np.zeros(6), [np.nan]]))

    assert follower.gripper == 1.0


def test_single_piper_declares_single_arm_pose_regions(single_piper):
    assert single_piper.SinglePiperRobot.POSE == 6
    assert single_piper.SinglePiperRobot.POSE_DIM_PER_ARM == 6


@pytest.mark.parametrize("mode", ["off", "stream_only", "aligned"])
def test_dual_alicia_all_cameras_use_realsense(dual_alicia_piper, monkeypatch, mode):
    from unittest.mock import Mock

    module = dual_alicia_piper
    robot = module.DualAliciaPiperRobot(robot_config={**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER})
    sensor_type = _load("robot.dual_piper_robot").RealsenseSensor
    assert all(isinstance(sensor, sensor_type) for sensor in robot.sensors.values())
    assert robot.CAMERA_KINDS == dict.fromkeys(robot.IMAGE_NAMES, "realsense")
    assert tuple(robot.IMAGE_NAMES) == robot.DEPTH_CAMERAS == DualAliciaPiperAdapter.DEPTH_CAMERAS
    robot.configure_camera_profiles(
        {
            name: {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30, "depth_mode": mode}
            for name in robot.IMAGE_NAMES
        }
    )
    for controller in robot.controllers.values():
        monkeypatch.setattr(controller, "connect", Mock())
    for sensor in robot.sensors.values():
        monkeypatch.setattr(sensor, "connect", Mock())
    robot.connect()
    for name, sensor in robot.sensors.items():
        sensor.connect.assert_called_once_with(
            device=_DEVICES["cameras"][name],
            pixel_format=sensor_type.PIXEL_FORMAT_RAW,
            enable_depth=mode != "off",
            align_depth=mode == "aligned",
            color_size=(640, 480),
            color_fps=30,
        )


@pytest.mark.parametrize(
    "fixture_name, class_name", [("dual_piper", "DualPiperRobot"), ("dual_alicia_piper", "DualAliciaPiperRobot")]
)
@pytest.mark.parametrize("mode", ["default", "mit", "joint"])
def test_dual_piper_arm_control_mode(request, monkeypatch, fixture_name, class_name, mode):
    from unittest.mock import Mock

    robot_class = getattr(request.getfixturevalue(fixture_name), class_name)
    gravity = {"enabled": True, "params": "missing-gravity-file.json"}
    config = {**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER, "gravity": gravity}
    if mode != "default":
        config["arm_control_mode"] = mode
    robot = robot_class(robot_config=config)
    for device in (*robot.controllers.values(), *robot.sensors.values()):
        monkeypatch.setattr(device, "connect", Mock())
    robot.connect()
    expected_mode = "mit" if mode == "default" else mode
    for arm in robot.ARM_NAMES:
        robot.controllers[f"{arm}_arm"].connect.assert_called_once_with(
            port=_DEVICES["ports"][arm],
            ctrl_mode=expected_mode,
            gravity=gravity if expected_mode == "mit" else None,
            mit_profile=robot.mit_profiles_by_arm[arm],
        )
    for master in ("left_master", "right_master"):
        kwargs = {"port": _DEVICES["ports"][master]}
        if fixture_name == "dual_piper":
            kwargs["role"] = "leader"
        robot.controllers[master].connect.assert_called_once_with(**kwargs)


@pytest.mark.parametrize(
    "fixture_name, class_name", [("dual_piper", "DualPiperRobot"), ("dual_alicia_piper", "DualAliciaPiperRobot")]
)
@pytest.mark.parametrize("mode", [None, "movej", "", True, [], {}, 1])
def test_dual_piper_rejects_invalid_arm_control_mode(request, monkeypatch, fixture_name, class_name, mode):
    from unittest.mock import Mock

    robot_class = getattr(request.getfixturevalue(fixture_name), class_name)
    create_masters = Mock()
    monkeypatch.setattr(robot_class, "_create_masters", create_masters)
    with pytest.raises(ValueError, match="robot.arm_control_mode must be mit or joint"):
        robot_class(robot_config={**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER, "arm_control_mode": mode})
    create_masters.assert_not_called()


@pytest.mark.parametrize("raw", [[0.0] * 6, [0.1, 0.2, -0.3, 0.4, -0.5, 0.6]])
def test_alicia_sdk_calibrated_joint_mapping(dual_alicia_piper, monkeypatch, raw):
    from unittest.mock import Mock

    controller_class = _load("robot.controller.alicia_controller").AliciaController
    robot = dual_alicia_piper.DualAliciaPiperRobot(
        robot_config={**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER}
    )
    raw_angles = np.array(raw)
    for name in ("left_master", "right_master"):
        controller = controller_class(name)
        controller.robot = Mock()
        controller.robot.get_robot_state.return_value = types.SimpleNamespace(angles=raw_angles, gripper=500)
        state = controller._get_state()
        controller.robot.get_robot_state.assert_called_once_with("joint_gripper")
        assert state["gripper"] == 0.5
        monkeypatch.setattr(robot.controllers[name], "get_joint", lambda state=state: state["joint"])
    expected = raw_angles * [1, -1.6, -1, -1, -1, -1]
    for _ in range(2):
        np.testing.assert_allclose(robot._get_teleop_target(), np.tile(expected, 2), atol=1e-7)
    np.testing.assert_array_equal(raw_angles, raw)


def test_piper_master_retains_j2_offset(dual_piper, monkeypatch):
    robot = dual_piper.DualPiperRobot(robot_config={**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER})
    raw = np.zeros(6)
    for name in ("left_master", "right_master"):
        monkeypatch.setattr(robot.controllers[name], "get_joint", lambda: raw)
    for _ in range(2):
        np.testing.assert_allclose(robot._get_teleop_target(), np.tile([0, 0.1, 0, 0, 0, 0], 2))
    np.testing.assert_array_equal(raw, np.zeros(6))


def test_dual_alicia_hardware_boundary_rejects_non_finite_gripper(dual_alicia_piper):
    robot = dual_alicia_piper.DualAliciaPiperRobot(
        robot_config={"init_joint": _QPOS, "init_gripper": _GRIPPER, **_DEVICES}
    )
    left = _FakeArm(np.zeros(6), 1.0)
    right = _FakeArm(np.zeros(6), 1.0)
    robot.controllers = {
        "left_arm": left,
        "right_arm": right,
        "left_master": _FakeArm(None),
        "right_master": _FakeArm(None),
    }

    with pytest.raises(ValueError, match="finite"):
        robot._apply_action(np.concatenate([np.zeros(12), [np.nan, 0.5]]))

    assert [left.gripper, right.gripper] == [1.0, 1.0]


@pytest.mark.parametrize("layout", ["pose", "pose_delta"])
def test_dual_alicia_uses_piper_solver_and_gripper_deadzone(dual_alicia_piper, monkeypatch, layout):
    shared = _load("robot.dual_piper_robot")
    robot = dual_alicia_piper.DualAliciaPiperRobot(
        robot_config={**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER}
    )
    robot.controllers["left_arm"] = _FakeArm(np.zeros(6))
    robot.controllers["right_arm"] = _FakeArm(np.zeros(6))
    robot.target_action = np.concatenate([np.zeros(12), [0.1, 0.5]])
    calls = []

    def solve(pose, seed, **kwargs):
        calls.append(np.asarray(pose).copy())
        return types.SimpleNamespace(ok=True, q=np.full(6, 0.2), describe=lambda: "ok")

    monkeypatch.setattr(shared.PiperController, "pose_to_joint", staticmethod(solve))
    monkeypatch.setattr(shared.PiperController, "joint_to_pose", staticmethod(lambda q: np.zeros(6)))
    robot.execute(np.full(6, 0.01), layout=layout, arms=["right"], commit_guard=_commit_now)
    assert len(calls) == 1
    np.testing.assert_allclose(robot.target_action[:6], 0)
    np.testing.assert_allclose(robot.target_action[6:12], 0.2)
    robot._apply_action(robot.target_action)
    assert robot.controllers["left_arm"].gripper == 0
    assert robot.controllers["right_arm"].gripper == 0.5


def test_dual_alicia_master_connection_is_serial_only(dual_alicia_piper, monkeypatch):
    from unittest.mock import Mock

    robot = dual_alicia_piper.DualAliciaPiperRobot(
        robot_config={**_DEVICES, "init_joint": _QPOS, "init_gripper": _GRIPPER}
    )
    for name in ("left_master", "right_master"):
        assert isinstance(robot.controllers[name], dual_alicia_piper.AliciaTeachController)
        monkeypatch.setattr(robot.controllers[name], "connect", Mock())
    robot._connect_masters()
    for name in ("left_master", "right_master"):
        robot.controllers[name].connect.assert_called_once_with(port=_DEVICES["ports"][name])


def test_dual_alicia_robot_binds_cartesian_edge_adapter(dual_alicia_piper):
    """保留类型入口，同时广告共享 Piper 执行能力。"""
    robot_type = dual_alicia_piper.DualAliciaPiperRobot.ADAPTER_TYPE

    assert robot_type == DualAliciaPiperAdapter.ADAPTER_TYPE == "dual_alicia_piper"
    assert ActionSpace.POSE in DualAliciaPiperAdapter.ACTION_SPACES
    assert ActionSpace.POSE_DELTA in DualAliciaPiperAdapter.ACTION_SPACES


def test_dual_alicia_publishes_same_sample_pose_with_cartesian_actions(dual_alicia_piper, monkeypatch):
    robot = dual_alicia_piper.DualAliciaPiperRobot(
        robot_config={"init_joint": _QPOS, "init_gripper": _GRIPPER, **_DEVICES}
    )
    joints = np.arange(12, dtype=np.float64)
    robot.controllers = {
        "left_arm": _FakeArm(joints[:6]),
        "right_arm": _FakeArm(joints[6:]),
        "left_master": _FakeArm(None),
        "right_master": _FakeArm(None),
    }
    monkeypatch.setattr(
        _load("robot.dual_piper_robot").PiperController,
        "joint_to_pose",
        staticmethod(lambda arm: np.asarray(arm, dtype=np.float64) + 0.25),
    )

    np.testing.assert_allclose(robot.get_observation_pose(joints), joints + 0.25)
    assert "pose" in robot.action_layouts()
    assert "pose_delta" in robot.action_layouts()
    with pytest.raises(ValueError, match="follow_space"):
        robot.resolve_teleop_follow("pose")


def test_dual_alicia_direct_pose_read_failure_returns_nan_and_limits_warning(dual_alicia_piper, monkeypatch):
    robot = dual_alicia_piper.DualAliciaPiperRobot(
        robot_config={"init_joint": _QPOS, "init_gripper": _GRIPPER, **_DEVICES}
    )
    robot.controllers = {
        "left_arm": _FakeArm(None),
        "right_arm": _FakeArm(np.zeros(6)),
        "left_master": _FakeArm(None),
        "right_master": _FakeArm(None),
    }
    warnings = []
    monkeypatch.setattr(_load("robot.dual_piper_robot"), "debug_print", lambda *args: warnings.append(args))

    assert np.all(np.isnan(robot.get_observation_pose()))
    assert np.all(np.isnan(robot.get_observation_pose()))
    assert len(warnings) == 1

    robot.controllers["left_arm"].joint = np.zeros(6)
    monkeypatch.setattr(
        _load("robot.dual_piper_robot").PiperController,
        "joint_to_pose",
        staticmethod(lambda arm: np.asarray(arm, dtype=np.float64)),
    )
    assert np.all(np.isfinite(robot.get_observation_pose()))

    robot.controllers["left_arm"].joint = None
    assert np.all(np.isnan(robot.get_observation_pose()))
    assert len(warnings) == 2


@pytest.mark.parametrize(
    ("joint", "torque", "message"),
    [
        (np.array([0.0, np.nan, 0.0, 0.0, 0.0, 0.0]), None, "joint target"),
        (np.zeros(6), np.array([0.0, 0.0, np.inf, 0.0, 0.0, 0.0]), "torque feed-forward"),
    ],
)
def test_piper_hardware_boundary_refuses_non_finite_commands(dual_piper, joint, torque, message):
    class _Sdk:
        def __init__(self):
            self.commands = []

        def move_mit(self, **kwargs):
            self.commands.append(kwargs)

    controller = dual_piper.PiperController("finite-guard")
    controller.robot = _Sdk()

    with pytest.raises(ValueError, match=message):
        controller.set_joint(joint, torque_ff=torque)

    assert controller.robot.commands == []


def test_piper_hardware_boundary_refuses_non_finite_gripper(dual_piper):
    controller = dual_piper.PiperController("finite-guard")
    controller.robot = object()

    with pytest.raises(ValueError, match="gripper target"):
        controller.set_gripper(np.nan)


def test_step_retries_after_non_finite_initial_feedback(dual_piper):
    robot = _robot(dual_piper, left_joint=[np.nan] * 6)
    robot.reset()

    with pytest.raises(RuntimeError, match="non-finite initial control state"):
        robot.step()
    assert robot.action is None

    robot.controllers["left_arm"].joint = np.zeros(6)
    robot.step()
    assert robot.action is not None and np.all(np.isfinite(robot.action))


def test_action_vector_matches_state_layout(dual_piper):
    """``action`` = 同维同布局的本拍实际执行向量；无可信指令时回退状态。"""
    robot = _robot(dual_piper, left_joint=np.arange(6), right_joint=np.arange(6) + 10)
    targets = np.arange(12, dtype=np.float64) + 100

    robot.action = np.concatenate([targets, [0.1, 0.2]])
    state = robot.sample_state()

    assert state[robot.KEY_ACTION].shape == state[robot.KEY_QPOS].shape == (14,)
    assert state[robot.KEY_ACTION].tolist() == pytest.approx(
        [100, 101, 102, 103, 104, 105, 0.1, 106, 107, 108, 109, 110, 111, 0.2]
    )
    # 交错 ↔ 分段可逆（展示 / 桥接用）
    values, gripper = robot.split_state(state[robot.KEY_ACTION])
    assert values.tolist() == pytest.approx(list(targets))
    assert gripper.tolist() == pytest.approx([0.1, 0.2])


def test_omitted_layout_keeps_interleaved_joint_gripper_contract(dual_piper):
    robot = _robot(dual_piper)
    action = [1, 2, 3, 4, 5, 6, 0.25, 7, 8, 9, 10, 11, 12, 0.75]

    robot.execute(action, commit_guard=_commit_now)

    assert robot.target_action.tolist() == pytest.approx([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0.25, 0.75])


@pytest.mark.parametrize("layout", [None, "joint+gripper"])
def test_complete_combined_target_does_not_read_existing_state(dual_piper, monkeypatch, layout):
    robot = _robot(dual_piper)
    action = [1, 2, 3, 4, 5, 6, 0.25, 7, 8, 9, 10, 11, 12, 0.75]
    monkeypatch.setattr(robot, "_target_snapshot", lambda: pytest.fail("complete target must not read old state"))

    robot.execute(action, layout=layout, commit_guard=_commit_now)

    assert robot.target_action.tolist() == pytest.approx([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0.25, 0.75])


def test_omitted_layout_with_arm_scope_uses_joint_gripper_blocks(dual_piper):
    robot = _robot(dual_piper)
    robot.target_action = np.concatenate([np.arange(12, dtype=np.float64), [0.2, 0.8]])

    robot.execute([10, 11, 12, 13, 14, 15, 0.5], arms=["right"], commit_guard=_commit_now)

    assert robot.target_action.tolist() == pytest.approx([0, 1, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15, 0.2, 0.5])


# ---- 逐维自描述 -----------------------------------------------------------------


# ---- 按臂子集的组合下发（layout="joint+gripper" + arms）-------------------------


def test_rollout_layout_writes_selected_arm_only(dual_piper):
    """layout="joint+gripper" + arms：只写所选臂的「关节 + 夹爪」，其余臂目标**原样保留**（不补 home）。"""
    robot = _robot(dual_piper)
    robot.target_action = np.concatenate([np.arange(12, dtype=np.float64) + 1.0, [0.2, 0.8]])

    assert (
        robot.rollout(
            [10, 11, 12, 13, 14, 15, 0.5],
            layout="joint+gripper",
            arms=["right"],
            commit_guard=_commit_now,
        )
        is True
    )

    target = robot.target_action
    assert target[:6].tolist() == pytest.approx(list(np.arange(6) + 1.0))  # 左臂关节未被覆盖
    assert target[6:12].tolist() == pytest.approx([10, 11, 12, 13, 14, 15])  # 右臂 = 模型关节
    assert target[12] == pytest.approx(0.2)  # 左夹爪未被覆盖
    assert target[13] == pytest.approx(0.5)  # 右夹爪 = 块末位


def test_executor_action_group_commits_once_and_updates_heterogeneous_arm_layouts(dual_piper):
    robot = _robot(dual_piper)
    robot.target_action = np.concatenate([np.arange(12, dtype=np.float64), [0.2, 0.8]])
    commits = []
    actions = [
        {"executor": "arm/left", "layout": "gripper", "values": [0.4]},
        {"executor": "arm/right", "layout": "joint", "values": [10, 11, 12, 13, 14, 15]},
    ]

    robot.execute_actions(actions, commit_guard=lambda commit: (commits.append(commit), commit()))

    assert len(commits) == 1
    assert robot.target_action.tolist() == pytest.approx([0, 1, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15, 0.4, 0.8])


def test_executor_action_group_validates_every_item_before_commit(dual_piper):
    robot = _robot(dual_piper)
    before = np.concatenate([np.arange(12, dtype=np.float64), [0.2, 0.8]])
    robot.target_action = before.copy()
    actions = [
        {"executor": "arm/left", "layout": "gripper", "values": [0.4]},
        {"executor": "arm/right", "layout": "joint", "values": [0.0]},
    ]

    with pytest.raises(ValueError, match="action dim"):
        robot.execute_actions(actions, commit_guard=lambda _commit: pytest.fail("invalid group must not commit"))

    np.testing.assert_allclose(robot.target_action, before)


def test_base_executor_is_reserved_until_a_mobile_driver_overrides_it(dual_piper):
    robot = _robot(dual_piper)

    with pytest.raises(ValueError, match="base.*reserved.*not implemented"):
        robot.plan_action_group([{"executor": "base", "layout": "twist", "values": [0.3, 0.0, 0.2]}])


def test_rollout_layout_block_order_follows_arms_and_warns_when_clipping_gripper(dual_piper, monkeypatch):
    """layout="joint+gripper" + arms：块序 = ``arms`` 顺序；夹爪越界钳到 [0, 1]（同 gripper 空间）。"""
    robot = _robot(dual_piper)
    action = [1, 2, 3, 4, 5, 6, 1.5, 7, 8, 9, 10, 11, 12, -0.5]
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    assert (
        robot.rollout(
            action,
            layout="joint+gripper",
            arms=["left", "right"],
            commit_guard=_commit_now,
        )
        is True
    )
    assert robot.target_action.tolist() == pytest.approx([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 1.0, 0.0])
    assert any("gripper target clipped" in str(args) for args in warnings)


def test_joint_delta_adds_to_joint_target_and_preserves_gripper(dual_piper):
    """``joint_delta``：叠加在机器人当前关节目标上（基准归机器人），夹爪目标不变。"""
    robot = _robot(dual_piper)
    robot.target_action = np.concatenate([np.full(12, 0.2), np.array([0.5, 0.6])])

    assert robot.rollout(
        np.full(12, 0.1),
        layout="joint_delta",
        commit_guard=_commit_now,
    )
    assert robot.target_action[:12].tolist() == pytest.approx([0.3] * 12)
    assert robot.target_action[12:].tolist() == pytest.approx([0.5, 0.6])


def test_robot_arm_scope_preserves_declared_case(dual_piper):
    """robot 与 Edge 一样按广播臂名精确匹配，只 trim 请求值，不 lower。"""
    robot = _robot(dual_piper)
    robot.ARM_NAMES = ("Left", "Right")

    plan = robot.plan_layout([0.0] * 7, layout="joint+gripper", arms=[" Right "])

    assert plan.scope == ["Right"]
    with pytest.raises(ValueError, match="nonempty unique subset"):
        robot.plan_layout([0.0] * 7, layout="joint+gripper", arms=["right"])


def test_reverse_segment_order_is_advertised_and_applied(dual_piper):
    robot = _robot(dual_piper)

    assert "gripper+joint" in robot.action_layouts()
    assert robot.rollout(
        [0.25, 10, 11, 12, 13, 14, 15],
        layout="gripper+joint",
        arms=["right"],
        commit_guard=_commit_now,
    )

    assert robot.target_action[6:12].tolist() == pytest.approx([10, 11, 12, 13, 14, 15])
    assert robot.target_action[13] == pytest.approx(0.25)


@pytest.mark.parametrize(
    "action_spaces",
    [("joint",), ("joint", "joint")],
    ids=["missing-gripper", "duplicate-joint"],
)
def test_action_spaces_must_preserve_joint_gripper_compatibility(action_spaces):
    base_robot = _load("robot.base_robot")

    class InvalidActionSpacesRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1
        ACTION_SPACES = action_spaces

    with pytest.raises(ValueError, match="ACTION_SPACES must declare joint and gripper exactly once"):
        InvalidActionSpacesRobot()


def test_action_spaces_reject_unknown_extensions_at_startup():
    base_robot = _load("robot.base_robot")

    class UnknownActionSpaceRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1
        ACTION_SPACES = ("joint", "bogus", "gripper")

    with pytest.raises(ValueError, match=r"unsupported spaces \['bogus'\]"):
        UnknownActionSpaceRobot({"init_joint": [0.0]})


def test_pose_observation_requires_hook_at_startup():
    base_robot = _load("robot.base_robot")

    class MissingPoseObservationRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1
        POSE = 6

    with pytest.raises(ValueError, match="must implement pose observation when POSE > 0"):
        MissingPoseObservationRobot({"init_joint": [0.0]})


def test_cartesian_action_spaces_require_pose_dimensions_and_hooks():
    base_robot = _load("robot.base_robot")

    class ZeroPoseDimensionRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1
        POSE = 0
        POSE_DIM_PER_ARM = 0
        ACTION_SPACES = ("joint", "pose", "gripper")

        def _prepare_target(self, values, kind, *, scope=None, seed=None):
            del kind, scope, seed
            return np.asarray(values)

    with pytest.raises(ValueError, match="POSE_DIM_PER_ARM must be positive"):
        ZeroPoseDimensionRobot({"init_joint": [0.0]})

    class UnsupportedPoseDimensionRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1
        POSE = 7
        POSE_DIM_PER_ARM = 7
        ACTION_SPACES = ("joint", "pose", "gripper")

        def get_observation_pose(self, joints=None):
            del joints
            return np.zeros(self.POSE)

        def _prepare_target(self, values, kind, *, scope=None, seed=None):
            del kind, scope, seed
            return np.asarray(values)

    with pytest.raises(ValueError, match=r"POSE_DIM_PER_ARM must equal 6 \(xyz \+ rpy\)"):
        UnsupportedPoseDimensionRobot({"init_joint": [0.0]})

    class MissingPoseDimensionsRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1
        ACTION_SPACES = ("joint", "pose", "pose_delta", "gripper")

        def get_observation_pose(self, joints=None):
            del joints
            return np.zeros(self.POSE)

    with pytest.raises(ValueError, match="POSE .* must equal POSE_DIM_PER_ARM"):
        MissingPoseDimensionsRobot({"init_joint": [0.0]})

    class MissingCartesianHooksRobot(MissingPoseDimensionsRobot):
        POSE = 6

    with pytest.raises(ValueError, match="must implement Cartesian target preparation"):
        MissingCartesianHooksRobot({"init_joint": [0.0]})

    class PoseOnlyRobot(MissingPoseDimensionsRobot):
        ACTION_SPACES = ("joint", "pose", "gripper")
        POSE = 6

        def _prepare_target(self, values, kind, *, scope=None, seed=None):
            del kind, scope, seed
            return np.asarray(values)

    with pytest.raises(ValueError, match="must implement target FK"):
        PoseOnlyRobot({"init_joint": [0.0]})

    class CompletePoseRobot(PoseOnlyRobot):
        def get_target_pose(self, joints=None):
            del joints
            return np.zeros(self.POSE)

    CompletePoseRobot({"init_joint": [0.0]})

    class MissingDeltaTargetFkRobot(PoseOnlyRobot):
        ACTION_SPACES = ("joint", "pose_delta", "gripper")

    with pytest.raises(ValueError, match="must implement target FK"):
        MissingDeltaTargetFkRobot({"init_joint": [0.0]})


def test_complete_joint_gripper_layout_does_not_pass_uninitialized_seed():
    base_robot = _load("robot.base_robot")

    class SeedProbeRobot(base_robot.BaseRobot):
        JOINT = 1
        GRIPPER = 1

        def _prepare_target(self, values, kind, *, scope=None, seed=None):
            del kind, scope
            self.received_seed = seed
            return np.asarray(values)

    robot = SeedProbeRobot({"init_joint": [0.0]})
    robot.execute([0.25, 0.75], commit_guard=_commit_now)

    assert robot.received_seed is None
    np.testing.assert_allclose(robot.target_action, [0.25, 0.75])


def test_arm_names_must_be_unique():
    base_robot = _load("robot.base_robot")

    class DuplicateArmNamesRobot(base_robot.BaseRobot):
        JOINT = 2
        GRIPPER = 2
        ARM_NAMES = ("left", "left")
        ARM_CONTROLLERS = {"left": "left"}
        JOINTS_PER_ARM = 1

    with pytest.raises(ValueError, match="ARM_NAMES must contain unique names"):
        DuplicateArmNamesRobot({"init_joint": [0.0, 0.0]})


def test_omitted_layout_stays_joint_gripper_when_action_space_order_is_reversed(dual_piper, monkeypatch):
    monkeypatch.setattr(
        dual_piper.DualPiperRobot,
        "ACTION_SPACES",
        (
            dual_piper.DualPiperRobot.ACTION_SPACE_GRIPPER,
            dual_piper.DualPiperRobot.ACTION_SPACE_JOINT,
        ),
    )
    robot = _robot(dual_piper)  # 反序声明须通过启动期校验，但不能改变缺省 wire layout。

    assert robot.rollout(
        [10, 11, 12, 13, 14, 15, 0.25],
        arms=["right"],
        commit_guard=_commit_now,
    )
    assert robot.target_action[6:12].tolist() == pytest.approx([10, 11, 12, 13, 14, 15])
    assert robot.target_action[13] == pytest.approx(0.25)


def test_scoped_gripper_clipping_is_deduplicated_per_arm(dual_piper, monkeypatch):
    robot = _robot(dual_piper)
    warnings = []
    monkeypatch.setattr("robot.base_robot.debug_print", lambda *args: warnings.append(args))

    robot.rollout([1.5], layout="gripper", arms=["left"], commit_guard=_commit_now)
    robot.rollout([0.5], layout="gripper", arms=["right"], commit_guard=_commit_now)
    robot.rollout([1.5], layout="gripper", arms=["left"], commit_guard=_commit_now)
    assert len([args for args in warnings if "gripper target clipped" in str(args)]) == 1

    robot.rollout([0.5], layout="gripper", arms=["left"], commit_guard=_commit_now)
    robot.rollout([1.5], layout="gripper", arms=["left"], commit_guard=_commit_now)
    assert len([args for args in warnings if "gripper target clipped" in str(args)]) == 2


def test_rollout_layout_validates_before_touching_target(dual_piper):
    """layout + arms：臂名 / 维度 / 有限性非法 → ValueError，且**不改动目标**（校验只读）。"""
    robot = _robot(dual_piper)

    for layout in ("", "unknown", "pose+joint", "pose+pose"):
        with pytest.raises(ValueError, match="invalid layout"):
            robot.rollout([0.0] * 14, layout=layout, commit_guard=_commit_now)
    with pytest.raises(ValueError, match="unique subset"):
        robot.rollout([0.0] * 7, layout="joint+gripper", arms=[], commit_guard=_commit_now)  # 空 arms
    with pytest.raises(ValueError, match="unique subset"):
        robot.rollout(
            [0.0] * 7,
            layout="joint+gripper",
            arms=["right", "right"],
            commit_guard=_commit_now,
        )  # 重复臂
    with pytest.raises(ValueError, match="unique subset"):
        robot.rollout(
            [0.0] * 7,
            layout="joint+gripper",
            arms=["arm_9"],
            commit_guard=_commit_now,
        )  # 未知臂
    with pytest.raises(ValueError, match="action dim"):
        robot.rollout(
            [0.0] * 6,
            layout="joint+gripper",
            arms=["right"],
            commit_guard=_commit_now,
        )  # 单臂 = 6 关节 + 1 夹爪
    with pytest.raises(ValueError, match="non-finite"):
        robot.rollout(
            [0.0] * 6 + [float("nan")],
            layout="joint+gripper",
            arms=["right"],
            commit_guard=_commit_now,
        )  # 非有限

    assert robot.target_action is None  # 一条坏动作不会写目标


def test_rollout_rejects_nested_action_vector(dual_piper):
    robot = _robot(dual_piper)
    with pytest.raises(ValueError, match="flat 1-D"):
        robot.rollout([[0.0] * 7], layout="joint+gripper", arms=["right"], commit_guard=_commit_now)
    assert robot.target_action is None


def test_first_partial_command_preserves_measured_unselected_arm(dual_piper):
    robot = _robot(dual_piper, left_joint=np.arange(6) + 20, right_joint=np.arange(6) + 40)
    robot.rollout([0.5], layout="gripper", arms=["right"], commit_guard=_commit_now)
    assert robot.target_action[:6].tolist() == pytest.approx(list(np.arange(6) + 20))
    assert robot.target_action[6:12].tolist() == pytest.approx(list(np.arange(6) + 40))


def test_rollout_layout_refuses_during_teleop(dual_piper):
    """layout + arms 的 rollout：遥操作（人工接管）中 → False（让位，不改目标）。"""
    robot = _robot(dual_piper)
    robot.teleop_enabled = True

    assert (
        robot.rollout(
            [0.0] * 7,
            layout="joint+gripper",
            arms=["right"],
            commit_guard=_commit_now,
        )
        is False
    )
    assert robot.target_action is None


def test_state_layout_describes_every_dim(dual_piper):
    """``state_layout()`` 逐维给 {index, arm, kind, name}——下游按它解释每个下标。"""
    robot = _robot(dual_piper)
    layout = robot.state_layout()

    assert layout["state_layout"] == layout["action_layout"] == "joint+gripper"
    assert "state_space" not in layout and "action_space" not in layout
    assert len(layout["state_dims"]) == len(layout["action_dims"]) == 14
    assert layout["state_dims"][0] == {"index": 0, "arm": "left", "kind": "joint", "name": "j1"}
    assert layout["state_dims"][6] == {"index": 6, "arm": "left", "kind": "gripper", "name": "gripper"}
    assert layout["state_dims"][7] == {"index": 7, "arm": "right", "kind": "joint", "name": "j1"}
    assert layout["state_dims"][13] == {"index": 13, "arm": "right", "kind": "gripper", "name": "gripper"}
    assert [d["index"] for d in layout["state_dims"]] == list(range(14))


def test_cartesian_layouts_are_advertised_for_dual_piper(dual_piper):
    layouts = dual_piper.DualPiperRobot.action_layouts()

    assert {"pose", "pose_delta", "pose+gripper", "gripper+pose_delta"} <= set(layouts)
    assert dual_piper.DualPiperRobot.action_dims() == {
        "joint": 12,
        "joint_delta": 12,
        "pose": 12,
        "pose_delta": 12,
        "gripper": 2,
    }


def test_dual_piper_scoped_pose_uses_static_solver_and_preserves_other_arm(dual_piper, monkeypatch):
    robot = _robot(dual_piper)
    left = np.full(6, 0.2)
    right = np.full(6, 0.3)
    robot.target_action = np.concatenate([left, right, [0.4, 0.6]])

    def unexpected_target_fk(joints=None):
        del joints
        raise AssertionError("absolute pose must not require target FK")

    monkeypatch.setattr(robot, "get_target_pose", unexpected_target_fk)
    calls = []

    def solve(pose, seed, fallback_seeds=(), **kwargs):
        calls.append((np.asarray(pose).copy(), np.asarray(seed).copy(), fallback_seeds, kwargs))
        return types.SimpleNamespace(ok=True, q=np.full(6, 0.9), describe=lambda: "ok")

    monkeypatch.setattr(dual_piper.PiperController, "pose_to_joint", staticmethod(solve))
    right_pose = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    robot.execute(right_pose, layout="pose", arms=["right"], commit_guard=_commit_now)

    np.testing.assert_allclose(robot.target_action, np.concatenate([left, np.full(6, 0.9), [0.4, 0.6]]))
    assert len(calls) == 1
    np.testing.assert_allclose(calls[0][0], right_pose)
    np.testing.assert_allclose(calls[0][1], right)


def test_dual_piper_rejects_unknown_ik_config_keys(dual_piper):
    config = {
        "init_joint": _QPOS,
        "init_gripper": _GRIPPER,
        "cartesian": {"ik": {"max_iter": 10}},
        **_DEVICES,
    }

    with pytest.raises(ValueError, match=r"robot\.cartesian\.ik has unknown keys \['max_iter'\]"):
        dual_piper.DualPiperRobot(config)


def test_dual_piper_rejects_bad_feedback_shape(dual_piper):
    robot = _robot(dual_piper, left_joint=np.zeros(7))

    with pytest.raises(RuntimeError, match=r"left joint shape \(7,\) != \(6,\)"):
        robot.get_observation_joint()


def test_dual_piper_solver_failure_is_atomic(dual_piper, monkeypatch):
    robot = _robot(dual_piper)
    robot.target_action = np.concatenate([np.full(12, 0.25), [0.4, 0.6]])
    before = robot.target_action.copy()
    monkeypatch.setattr(
        dual_piper.PiperController,
        "pose_to_joint",
        staticmethod(lambda *args, **kwargs: types.SimpleNamespace(ok=False, describe=lambda: "no_solution")),
    )

    with pytest.raises(dual_piper.CartesianActionError, match="no_solution"):
        robot.execute(np.zeros(6), layout="pose", arms=["right"], commit_guard=_commit_now)

    np.testing.assert_array_equal(robot.target_action, before)


def test_first_pose_delta_reuses_one_control_snapshot(monkeypatch):
    test_robot = _load("robot.test_robot")
    robot = _cartesian_test_robot(test_robot)
    snapshot = np.concatenate([np.full(12, 0.25), [0.2, 0.8]])
    reads = []

    def read_control_state():
        reads.append(True)
        return snapshot.copy()

    monkeypatch.setattr(robot, "_read_control_state", read_control_state)

    robot.execute(np.zeros(6), layout="pose_delta", arms=["right"], commit_guard=_commit_now)

    assert len(reads) == 1
    np.testing.assert_allclose(robot.target_action, snapshot)


def test_test_robot_applies_full_and_scoped_absolute_pose_targets():
    test_robot = _load("robot.test_robot")
    robot = _cartesian_test_robot(test_robot)
    robot.reset()
    left = np.array([0.25, 0.5, 0.75, 0.1, 0.2, 0.3])
    right = np.array([0.5, 0.75, 1.0, 0.4, 0.5, 0.6])
    full_pose = np.concatenate(
        [test_robot.TestArmController.joint_to_pose(left), test_robot.TestArmController.joint_to_pose(right)]
    )

    robot.execute(full_pose, layout="pose", commit_guard=_commit_now)

    np.testing.assert_allclose(robot.target_action, np.concatenate([left, right, [0.2, 0.8]]))

    next_right = np.array([1.0, 1.25, 1.5, 0.7, 0.8, 0.9])
    robot.execute(
        test_robot.TestArmController.joint_to_pose(next_right),
        layout="pose",
        arms=["right"],
        commit_guard=_commit_now,
    )

    np.testing.assert_allclose(robot.target_action, np.concatenate([left, next_right, [0.2, 0.8]]))


def test_test_robot_pose_delta_uses_target_fk_not_measured_pose():
    test_robot = _load("robot.test_robot")
    robot = _cartesian_test_robot(test_robot)
    left = np.full(6, 0.25)
    right = np.full(6, 0.5)
    robot.target_action = np.concatenate([left, right, [0.2, 0.8]])
    robot.controllers["right_arm"].state["joint"] = np.full(6, 1.5)  # 与 target 故意不同
    delta = np.array([0.02, 0.04, 0.06, 0.1, 0.2, 0.3])

    robot.execute(delta, layout="pose_delta", arms=["right"], commit_guard=_commit_now)

    expected_right = right + np.array([0.1, 0.2, 0.3, 0.1, 0.2, 0.3])
    np.testing.assert_allclose(robot.target_action, np.concatenate([left, expected_right, [0.2, 0.8]]))


def test_pose_delta_wraps_rpy_to_signed_pi_range(monkeypatch):
    test_robot = _load("robot.test_robot")
    robot = _cartesian_test_robot(test_robot)
    left = np.zeros(6)
    right = np.array([0.0, 0.0, 0.0, 1.9, 0.1, 0.5])
    robot.target_action = np.concatenate([left, right, [0.2, 0.8]])
    solved_poses = []

    def solve(pose, seed, fallback_seeds=(), **kwargs):
        del fallback_seeds, kwargs
        solved_poses.append(np.asarray(pose, dtype=np.float64).copy())
        return types.SimpleNamespace(ok=True, q=np.asarray(seed, dtype=np.float64).copy(), describe=lambda: "ok")

    monkeypatch.setattr(test_robot.TestArmController, "pose_to_joint", staticmethod(solve))
    delta = np.array([0.0, 0.0, 0.0, 1.5, -3.5, 2 * np.pi])

    robot.execute(delta, layout="pose_delta", arms=["right"], commit_guard=_commit_now)

    expected_rpy = (right[3:] + delta[3:] + np.pi) % (2 * np.pi) - np.pi
    np.testing.assert_allclose(solved_poses[0][3:], expected_rpy)


def test_test_robot_publishes_pose_without_advertising_cartesian_actions():
    test_robot = _load("robot.test_robot")
    robot = test_robot.TestRobot({"init_joint": [0.0] * 12, "init_gripper": [0.2, 0.8]})
    joints = np.zeros(12)

    np.testing.assert_allclose(robot.get_observation_pose(joints=joints), np.zeros(12))
    assert "pose" not in robot.action_layouts()
    assert "pose_delta" not in robot.action_layouts()


def test_test_robot_pose_gripper_failure_is_atomic_including_clip_state():
    test_robot = _load("robot.test_robot")
    robot = _cartesian_test_robot(test_robot)
    robot.reset()
    robot._gripper_target_clipped_arms.add("left")
    before = robot.target_action.copy()
    before_clip_state = robot._gripper_target_clipped_arms.copy()
    unreachable_pose_and_gripper = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.5])

    with pytest.raises(test_robot.CartesianActionError, match="joint_limit"):
        robot.execute(
            unreachable_pose_and_gripper,
            layout="pose+gripper",
            arms=["right"],
            commit_guard=_commit_now,
        )

    np.testing.assert_array_equal(robot.target_action, before)
    assert robot._gripper_target_clipped_arms == before_clip_state


def test_test_robot_rejects_unreachable_pose_without_changing_target():
    test_robot = _load("robot.test_robot")
    robot = _cartesian_test_robot(test_robot, grippers=(1.0, 1.0))
    robot.reset()
    before = robot.target_action.copy()
    pose = np.zeros(12)
    pose[0] = 1.0

    with pytest.raises(test_robot.CartesianActionError, match="joint_limit"):
        robot.execute(pose, layout="pose", commit_guard=_commit_now)

    assert np.array_equal(robot.target_action, before)
