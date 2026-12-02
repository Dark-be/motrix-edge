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

"""SingleRmMobileRobot 干跑单测（假 controller，全离线）：布局常量、限速下发、夹爪直跟、
连续限速复位、safe_stop 底盘兜底、健康降级路径、观测契约键。
"""

import numpy as np
import pytest
from robot.single_rm_mobile_robot import SingleRmMobileRobot, _parse_endpoint

INIT_JOINT = [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0]
CONFIG = {
    "name": "rm_test",
    "init_joint": INIT_JOINT,
    "init_gripper": [1.0],
    "max_joint_speed_rad_s": 1.5,
    "ports": {"arm": "192.168.10.18:8080", "udp": "8089", "chassis": "192.168.10.10:31001", "master": "/dev/ttyUSB0"},
    "cameras": {"cam_wrist": "346522073029"},
}


class FakeRmController:
    """替换 controllers["arm"] 的假控制器：记录下发、可编排健康与读数。"""

    def __init__(self, joint_rad=None):
        self.chassis = self
        self.healthy_ok = True
        self.healthy_reason = ""
        self.joint_rad = np.asarray(joint_rad if joint_rad is not None else INIT_JOINT, dtype=np.float64)
        self.joint_sends: list[np.ndarray] = []
        self.gripper_sends: list[float] = []
        self.movej_calls: list[np.ndarray] = []
        self.movej_reply: dict | None = {"command": "movej", "state": True}
        self.chassis_calls: list[str] = []
        self.joint_err_codes: list[int] = [0] * 6  # 逐关节错误码（UDP 快照语义）

    def healthy(self):
        # 错误码非零 = 不健康（与真控制器 healthy 的 err 分支同语义）
        if any(v != 0 for v in self.joint_err_codes):
            return False, f"arm error flag: {self.joint_err_codes}"
        return self.healthy_ok, self.healthy_reason

    def get_joint(self):
        if not self.healthy_ok or any(v != 0 for v in self.joint_err_codes):
            raise RuntimeError("rm arm unhealthy")
        return self.joint_rad.copy()

    def set_joint(self, joint):
        self.joint_sends.append(np.asarray(joint, dtype=np.float64).copy())

    def get_gripper(self):
        return 1.0 if not self.gripper_sends else self.gripper_sends[-1]

    def set_gripper(self, value):
        self.gripper_sends.append(float(value))

    def movej(self, joint, speed=0.2):
        self.movej_calls.append(np.asarray(joint, dtype=np.float64).copy())
        self.joint_rad = np.asarray(joint, dtype=np.float64).copy()  # 模拟规划旅行（瞬达）
        return self.movej_reply

    def joy_once(self, angular, linear):
        assert angular == linear == 0
        return self.chassis_zero()

    def chassis_zero(self):
        self.chassis_calls.append("zero")
        return True

    def disconnect(self):
        pass


def _make_robot(joint_rad=None, **config_overrides):
    config = {**CONFIG, **config_overrides}
    robot = SingleRmMobileRobot(config)
    fake = FakeRmController(joint_rad=joint_rad)
    robot.controllers["arm"] = fake
    robot._fake = fake
    return robot, fake


# ---- 构造 / 常量 ---------------------------------------------------------------


def test_class_constants_and_adapter_mirror():
    from motrix_edge.adapter.single_rm_mobile_adapter import RM_ACTION_DIM, RM_JOINT_LIMITS

    assert SingleRmMobileRobot.ARM_NAMES == ("arm",)
    assert SingleRmMobileRobot.ADAPTER_TYPE == "single_rm_mobile"
    assert SingleRmMobileRobot.SHM_NAME == "single_rm_mobile_obs"
    assert SingleRmMobileRobot.IMAGE_NAMES == ["cam_wrist"]
    assert SingleRmMobileRobot.POSE == 6
    assert (
        SingleRmMobileRobot.JOINT == 6 and SingleRmMobileRobot.GRIPPER == 1 and SingleRmMobileRobot.JOINTS_PER_ARM == 6
    )
    assert set(SingleRmMobileRobot.ACTION_SPACES) == {"joint", "pose", "pose_delta", "gripper"}
    assert RM_ACTION_DIM["joint"] == 6 and RM_ACTION_DIM["gripper"] == 1
    assert [tuple(row) for row in RM_JOINT_LIMITS] == [tuple(row) for row in SingleRmMobileRobot.JOINT_LIMITS_RAD]


def test_parse_endpoint():
    assert _parse_endpoint("192.168.10.18:8080", "x") == ("192.168.10.18", 8080)
    with pytest.raises(ValueError):
        _parse_endpoint("192.168.10.18", "x")
    with pytest.raises(ValueError):
        _parse_endpoint(":8080", "x")


def test_construction_requires_wiring():
    bad = {**CONFIG, "ports": {"arm": "", "udp": "8089", "chassis": "1.2.3.4:31001"}}
    with pytest.raises(ValueError):
        SingleRmMobileRobot(bad)
    bad_udp = {**CONFIG, "ports": {**CONFIG["ports"], "udp": "not-a-port"}}
    with pytest.raises(ValueError):
        SingleRmMobileRobot(bad_udp)


# ---- 取数 / 健康降级 ------------------------------------------------------------


def test_get_observation_joint_and_unhealthy_raise():
    robot, fake = _make_robot()
    q = robot.get_observation_joint()
    assert q.shape == (6,)
    fake.healthy_ok = False
    with pytest.raises(RuntimeError):
        robot.get_observation_joint()


def test_get_observation_gripper_reports_commanded():
    robot, fake = _make_robot()
    assert robot.get_observation_gripper()[0] == pytest.approx(1.0)
    fake.gripper_sends.append(0.4)
    assert robot.get_observation_gripper()[0] == pytest.approx(0.4)


# ---- step / 限速下发 ------------------------------------------------------------


def test_step_rate_limited_and_applies_commands():
    robot, fake = _make_robot(joint_rad=np.zeros(6))  # 当前实测 = 全零
    robot.target_action = np.asarray([0.3] * 6 + [0.5])
    robot.step()
    # 每拍步长 = 1.5 rad/s ÷ 30 Hz = 0.05 rad
    assert fake.joint_sends, "step 应下发一帧透传"
    assert np.allclose(fake.joint_sends[-1], np.asarray([0.05] * 6), atol=1e-9)
    assert fake.gripper_sends[-1] == pytest.approx(0.5)
    assert np.allclose(robot.action, [0.05] * 6 + [0.5])


def test_apply_action_clamps_to_vendor_limits_and_writes_back():
    """透传无规划、控制器侧不拦越界：下发值钳制在厂商限位内，且真实下发值原地写回 action。"""
    robot, fake = _make_robot()
    action = np.asarray([2.5, 2.5, 2.5, 2.5, 2.5, 2.5, 0.5])  # 各关节分别越过/未越限
    robot._apply_action(action)
    expected = np.asarray([2.5, 2.2689, 2.356, 2.5, 2.23, 2.5])
    assert np.allclose(action[:6], expected, atol=1e-9), "钳制后的真实下发值必须写回 action"
    assert np.allclose(fake.joint_sends[-1], expected, atol=1e-9)
    assert action[6] == pytest.approx(fake.get_gripper()), "夹爪段写回量化后的行程"


def test_joint_limits_config_override_and_invalid():
    overrides = [[-0.5, 0.5]] * 6
    robot, fake = _make_robot(joint_rad=np.zeros(6), joint_limits_rad=overrides)
    action = np.asarray([1.0] * 6 + [0.5])  # 已越过收窄上限 → 钳到 0.5
    robot._apply_action(action)
    assert np.allclose(action[:6], np.asarray([0.5] * 6), atol=1e-9)
    for bad in ([[-1.0, 1.0]] * 5, [[1.0, -1.0]] * 6):  # 行数不对 / min >= max
        with pytest.raises(ValueError):
            _make_robot(joint_limits_rad=bad)


def test_step_raises_when_unhealthy():
    robot, fake = _make_robot()
    robot.target_action = np.asarray([0.1] * 6 + [0.5])
    fake.healthy_ok = False
    with pytest.raises(RuntimeError):
        robot.step()


def test_step_clears_action_on_apply_failure():
    robot, fake = _make_robot(joint_rad=np.zeros(6))
    robot.target_action = np.asarray([0.1] * 6 + [0.5])

    def broken_set_joint(_joint):
        raise RuntimeError("channel down")

    fake.set_joint = broken_set_joint
    with pytest.raises(RuntimeError):
        robot.step()
    assert robot.action is None, "下发中断后不得把候选值宣称为已执行"


# ---- 连续复位 --------------------------------------------------------------------


def test_reset_sets_target_then_streams_from_feedback():
    robot, fake = _make_robot()
    fake.joint_rad = np.asarray([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])  # 折叠位姿
    robot.action = np.zeros(7)  # 旧指令不能成为复位起点
    robot.teleop_enabled = True
    robot.configure_control_hz(30)
    robot.reset()
    assert not fake.movej_calls
    assert not fake.joint_sends, "reset 只设目标，不直接发送机械臂运动"
    assert fake.chassis_calls[-1] == "zero"
    assert not robot.teleop_enabled
    assert robot.target_action is not None
    assert np.allclose(robot.target_action, INIT_JOINT + [1.0], atol=1e-9)
    assert robot.action is None  # 强制下一拍重读实测
    previous = fake.joint_rad.copy()
    for _ in range(100):
        robot.step()
        current = fake.joint_sends[-1]
        assert np.max(np.abs(current - previous)) <= robot.step_rad + 1e-9
        previous = current
    assert np.allclose(previous, INIT_JOINT)
    assert not fake.movej_calls


def test_reset_base_stop_failure_does_not_start_arm():
    robot, fake = _make_robot()
    fake.joy_once = lambda angular, linear: False
    with pytest.raises(RuntimeError, match="unconfirmed"):
        robot.reset()
    assert robot.target_action is None
    assert not fake.movej_calls
    assert not fake.joint_sends


def test_reset_invalid_feedback_does_not_send():
    robot, fake = _make_robot()
    robot.reset()
    fake.joint_rad[0] = np.nan
    with pytest.raises(RuntimeError, match="non-finite"):
        robot.step()
    assert robot.action is None
    assert robot.target_action is None
    assert not fake.joint_sends


# ---- safe_stop / 观测契约 ---------------------------------------------------------


def test_safe_stop_clears_target_and_zeroes_chassis():
    robot, fake = _make_robot()
    robot.target_action = np.asarray([0.1] * 6 + [0.5])
    robot.safe_stop()
    assert robot.target_action is None
    assert fake.chassis_calls == ["zero"]


def test_observation_keys_contract():
    from server.contract_server import _robot_observation_keys

    robot, _ = _make_robot()
    keys = _robot_observation_keys(robot)
    assert keys[0] == "observations/qpos" and keys[1] == "action"
    assert "observations/pose" in keys
    assert "observations/pose_target" in keys
    assert "observations/images/cam_wrist" in keys
    assert robot.state_vector_dim() == 7  # 6 关节 + 1 夹爪


# ---- 遥操作守卫（无主手 / 不支持空间须抛错拒答而非假成功） ----


def test_enable_teleop_defaults_to_delta():
    robot, _ = _make_robot()
    assert SingleRmMobileRobot.HAS_TELEOP_MASTER is True
    assert robot.enable_teleop()
    assert robot.teleop_mode == "delta"


def test_enable_teleop_refuses_pose_follow_space():
    # Alicia 主手只允许关节跟随。
    assert SingleRmMobileRobot.TELEOP_FOLLOW_SPACES == (SingleRmMobileRobot.TELEOP_FOLLOW_JOINT,)
    robot, _ = _make_robot()
    with pytest.raises(ValueError, match="follow_space"):
        robot.enable_teleop("delta", follow_space="pose")
    assert robot.teleop_enabled is False


def test_shipped_defaults_inside_vendor_limits():
    """出厂 ``init_joint``（rm 系机型 yml）必须在厂商限位内：否则每次 reset 都会被裁一刀并告警。

    厂商限位表 = 官方 URDF 值（``SingleRmMobileRobot.JOINT_LIMITS_RAD``），与 Piper 限位无关；
    Piper 系出厂默认由上游运动学契约测试覆盖。
    """
    from pathlib import Path

    import yaml

    config_dir = Path(__file__).resolve().parents[1] / "src" / "config"
    for name in ("single_rm_mobile.yml",):
        config = yaml.safe_load((config_dir / name).read_text())["robot"] or {}
        init_joint = config.get("init_joint")
        assert init_joint is not None, f"{name} 缺 init_joint"
        assert len(init_joint) == len(SingleRmMobileRobot.JOINT_LIMITS_RAD)
        for i, (value, (low, high)) in enumerate(zip(init_joint, SingleRmMobileRobot.JOINT_LIMITS_RAD)):
            assert low <= value <= high, f"{name} init_joint[{i}]={value} 超出厂商限位 [{low}, {high}]"
