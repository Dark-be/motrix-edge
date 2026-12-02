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

"""SingleRmMobileRobot 干跑单测（假主手 + 假 rm controller，全离线）：
主手装配 / 常量镜像、遥操守卫（无主手拒答 / pose 空间拒答 / absolute 配置门）、
delta 关节跟随与卷绕感知累计角、单拍增量守门、夹爪直跟、主手读数丢失停止、
connect 先主手后从臂。
"""

import numpy as np
import pytest
from robot.single_rm_mobile_robot import SingleRmMobileRobot
from test_single_rm_mobile_arm import CONFIG, FakeRmController

MASTER_PORT = "/dev/ttyUSB0"


class FakeAliciaMaster:
    """替换 controllers["master"] 的假主手：可编排读数 / 掉线。"""

    def __init__(self, joint=None, gripper=1.0):
        self.joint = np.asarray(joint if joint is not None else [0.1, 0.2, -0.3, 0.4, 0.5, -0.6], dtype=np.float64)
        self.gripper = float(gripper)
        self.joint_returns_none = False
        self.connected_ports = []
        self.disconnected = False

    def connect(self, port, collect_frequency_hz=30.0):
        self.connected_ports.append((port, collect_frequency_hz))

    def read_sample(self, *, max_age_s=0.3):
        if self.joint_returns_none:
            raise RuntimeError("stale master")
        return {"joint": self.joint.copy(), "gripper": self.gripper}

    def get_joint(self):
        return None if self.joint_returns_none else self.joint.copy()

    def get_gripper(self):
        return None if self.joint_returns_none else self.gripper

    def get_position(self):
        return np.zeros(6)

    def disconnect(self):
        self.disconnected = True


class FakeSensor:
    """替换 RealsenseSensor 的假相机：只记录 connect 参数。"""

    def __init__(self, name):
        self.name = name
        self.connect_kwargs = None

    def connect(self, **kwargs):
        self.connect_kwargs = kwargs

    def disconnect(self):
        pass


class FakeRmSlave(FakeRmController):
    """补 connect 的假从臂（RmLifterRobot.connect 会调它）。"""

    def connect(self):
        pass


def _make_robot(slave_joint=None, master=None, **config_overrides):
    config = {
        **CONFIG,
        **config_overrides,
        "teleop": config_overrides.get("teleop", {}),
        "ports": {**CONFIG["ports"], "master": MASTER_PORT},
    }
    robot = SingleRmMobileRobot(config)
    fake_slave = FakeRmSlave(joint_rad=slave_joint)
    fake_master = master if master is not None else FakeAliciaMaster()
    robot.controllers["arm"] = fake_slave
    robot.controllers["master"] = fake_master
    robot.sensors = {name: FakeSensor(name) for name in robot.IMAGE_NAMES}
    robot._fake_slave = fake_slave
    robot._fake_master = fake_master
    return robot, fake_slave, fake_master


# ---- 注册 / 常量 ---------------------------------------------------------------


def test_required_master_preserves_robot_identity():
    robot, _, _ = _make_robot()
    assert robot.HAS_TELEOP_MASTER is True
    assert robot.ADAPTER_TYPE == "single_rm_mobile"
    assert robot.PORT_KINDS["master"] == "serial"
    assert set(robot.PORT_ROLES) == {"arm", "udp", "chassis", "master"}


# ---- 遥操守卫（主手在场后 pose 仍拒答） -----------------------------------------


def test_enable_teleop_delta_succeeds():
    robot, _, _ = _make_robot()
    assert robot.enable_teleop("delta") is True
    assert robot.teleop_enabled is True


def test_absolute_default_rejected_and_config_gate():
    """absolute 默认拒答，配置 allow_absolute 显式放开（未标定直映射不安全）。"""
    robot, _, _ = _make_robot()
    with pytest.raises(ValueError, match="allow_absolute"):
        robot.enable_teleop("absolute")
    assert robot.teleop_enabled is False
    # 配置放开后可用（代表完成标定后的有意行为）
    robot2, _, _ = _make_robot(teleop={"allow_absolute": True})
    assert robot2.enable_teleop("absolute") is True
    assert robot2.teleop_enabled is True


def test_pose_follow_refused_even_with_master():
    robot, _, _ = _make_robot()
    # RM FK/IK 不能用于 Alicia 主手：TELEOP_FOLLOW_SPACES 仍圈定 joint。
    with pytest.raises(ValueError, match="follow_space"):
        robot.enable_teleop("delta", follow_space="pose")
    assert robot.teleop_enabled is False


# ---- delta 跟随（absolute 默认拒绝，见 test_absolute_default_rejected_and_config_gate） ----


def test_delta_follow_first_tick_holds_anchor():
    """delta 开启后从臂静止（锚点=当前位），只有主臂动才跟——原地保持的安全语义。"""
    master_joints = [0.3, -0.2, 0.5, 0.0, 0.1, -0.4]
    robot, fake_slave, fake_master = _make_robot(slave_joint=np.zeros(6), master=FakeAliciaMaster(joint=master_joints))
    assert robot.enable_teleop("delta") is True
    robot.step()
    anchor = robot.teleop_slave_ref.copy()
    assert np.allclose(robot.target_action, anchor, atol=1e-6), "首拍目标=锚点（原地保持，不滑向主臂绝对位）"
    assert fake_slave.joint_sends, "step 应下发保持帧"
    assert robot.target_action[6] == pytest.approx(fake_master.gripper)


def test_delta_follow_uses_anchor():
    master0 = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]
    robot, _, fake_master = _make_robot(slave_joint=np.zeros(6), master=FakeAliciaMaster(joint=master0))
    assert robot.enable_teleop("delta") is True
    robot.step()  # 首拍采样锚点
    anchor = robot.teleop_slave_ref.copy()
    fake_master.joint = fake_master.joint + 0.1  # 主臂动 0.1 rad（夹爪不动 → 夹爪增量 0）
    robot.step()
    assert np.allclose(robot.target_action[:6], anchor[:6] + 0.1, atol=1e-6)
    assert robot.target_action[6] == pytest.approx(anchor[6])


def test_stale_master_stops_arm_and_base():
    robot, _, master = _make_robot(slave_joint=np.zeros(6))
    robot.enable_teleop("delta")
    robot.step()
    master.joint_returns_none = True
    with pytest.raises(RuntimeError, match="stale"):
        robot.step()
    assert robot.target_action is None
    assert robot.teleop_enabled is False


# ---- 装配 ----------------------------------------------------------------------


def test_connect_opens_master_serial_then_slave():
    robot, fake_slave, fake_master = _make_robot()
    robot.connect()
    assert fake_master.connected_ports == [(MASTER_PORT, 30.0)]
    assert robot.ready is True
    robot.disconnect()
    assert fake_master.disconnected


# ---- 卷绕感知累计角（J3/J6 连续旋转关节过 ±π 不产生假增量） ----


def test_unwrap_crosses_pi_without_fake_delta():
    """主臂读数卷绕（+3.1 → -3.1，物理上只多转了一点）：delta 应为小幅正值而非 -6.2。"""
    robot, _, fake_master = _make_robot(slave_joint=np.zeros(6), master=FakeAliciaMaster(joint=[3.1, 0, 0, 0, 0, 0]))
    assert robot.enable_teleop("delta") is True
    robot.step()  # 锚点采样
    anchor = robot.teleop_master_ref.copy()
    fake_master.joint = np.asarray([-3.1, 0, 0, 0, 0, 0])  # 原始读数卷绕跳变 -6.2
    robot.step()
    delta = robot.target_action - robot.teleop_slave_ref
    assert abs(float(delta[0])) < 0.5, f"卷绕不应产生大增量，实际 {float(delta[0]):.3f}"
    assert float(delta[0]) > 0, "物理上多转了一点 → 增量应为正"
    # 累计角连续：master_ref 是旧累计，target = slave_ref + (累计新 - 累计旧锚点)
    assert abs(float(anchor[0]) - 3.1) < 1e-6


def test_unwrap_accumulator_resets_when_disabled():
    robot, _, _ = _make_robot(slave_joint=np.zeros(6), master=FakeAliciaMaster(joint=[3.1, 0, 0, 0, 0, 0]))
    robot.enable_teleop("delta")
    robot.step()
    assert robot._master_input.unwrapped is not None
    robot.disable_teleop()
    assert robot._master_input.previous is None and robot._master_input.unwrapped is None


# ---- 主臂单拍增量守门（轴间串扰幻影防护） ----


def test_master_phantom_jump_rejected_and_frozen():
    """单拍 -131° 幻影（按住 J2 转 J1 的实测串扰形态）：本拍丢弃、目标保持、计数告警。"""
    master_joints = [0.5, 0, 0, 0, 0, 0]
    robot, fake_slave, fake_master = _make_robot(slave_joint=np.zeros(6), master=FakeAliciaMaster(joint=master_joints))
    assert robot.enable_teleop("delta") is True
    robot.step()  # 锚点
    target_before = robot.target_action.copy()
    fake_master.joint = np.asarray([-0.55, 0, 0, 0, 0, 0])  # 单拍 -60.5°（> 30° 阈值）
    robot.step()
    assert np.allclose(robot.target_action, target_before, atol=1e-6), "脏读数被丢弃，目标保持"
    assert fake_slave.joint_sends, "step 仍应下发保持帧"
    assert robot._master_input.rejects == 1
    assert not np.allclose(robot._master_input.previous, [-0.55, 0, 0, 0, 0, 0]), "脏样本未被吞入累计器"
    # 冻结语义：prev_raw 保持旧值（未吞掉脏样本），恢复后按真实运动差分
    assert np.allclose(robot._master_input.previous, master_joints, atol=1e-6)
    fake_master.joint = np.asarray([0.55, 0, 0, 0, 0, 0])  # 恢复到 +0.55（相对旧 prev +0.05，正常）
    robot.step()
    assert robot._master_input.rejects == 1, "恢复后正常读数不再计数"
    expected = target_before.copy()
    expected[0] += 0.05
    assert np.allclose(robot.target_action, expected, atol=1e-6), "恢复后 J1 跟随真实运动 +0.05"


def test_master_fast_normal_motion_not_rejected():
    """正常带教单拍 6°（≈180°/s 快速甩动）不应误拒。"""
    robot, _, fake_master = _make_robot(slave_joint=np.zeros(6), master=FakeAliciaMaster(joint=[0, 0, 0, 0, 0, 0]))
    assert robot.enable_teleop("delta") is True
    robot.step()
    fake_master.joint = np.asarray([0.1, 0, 0, 0, 0, 0])  # 单拍 5.7° < 30° 阈值
    robot.step()
    assert robot._master_input.rejects == 0
    assert np.allclose(robot._master_input.unwrapped, [0.1, 0, 0, 0, 0, 0], atol=1e-6)


def test_master_connection_failure_cleans_all_devices():
    robot, _, master = _make_robot()

    def fail(**kwargs):
        raise RuntimeError("serial unavailable")

    master.connect = fail
    with pytest.raises(RuntimeError, match="serial unavailable"):
        robot.connect()
    assert not robot.ready
    assert master.disconnected


def test_master_port_and_absolute_flag_are_validated():
    with pytest.raises(ValueError, match="master"):
        SingleRmMobileRobot({**CONFIG, "ports": {k: v for k, v in CONFIG["ports"].items() if k != "master"}})
    with pytest.raises(ValueError, match="boolean"):
        _make_robot(teleop={"allow_absolute": "false"})


def test_master_required_and_following_initially_disabled():
    robot, _, _ = _make_robot()
    assert robot.HAS_TELEOP_MASTER
    assert "master" in robot.controllers
    assert not robot.teleop_enabled
    assert robot.enable_teleop()
    assert robot.teleop_mode == "delta"


@pytest.mark.parametrize("master", [None, "alicia", "piper"])
def test_removed_master_selector_rejected(master):
    with pytest.raises(ValueError, match="removed"):
        _make_robot(teleop={"master": master})


def test_persistent_invalid_input_stops_following(monkeypatch):
    robot, _, master = _make_robot(master=FakeAliciaMaster(joint=np.zeros(6)))
    robot.enable_teleop("delta")
    robot.step()
    master.joint = np.ones(6)
    robot._master_input.last_valid -= 1
    with pytest.raises(RuntimeError, match="no valid motion sample"):
        robot.step()
    assert robot.target_action is None
    assert not robot.teleop_enabled


def test_alicia_reader_rejects_initial_stale_and_dead_samples():
    import time
    from types import SimpleNamespace

    from robot.controller.alicia_teach_controller import AliciaTeachController

    controller = AliciaTeachController()
    controller.shared_array = np.zeros(13, dtype=np.float32)
    controller.collect_process = SimpleNamespace(is_alive=lambda: True)
    with pytest.raises(RuntimeError, match="stale"):
        controller.read_sample()
    controller.sample_time.value = time.monotonic() - 1
    with pytest.raises(RuntimeError, match="stale"):
        controller.read_sample()
    controller.sample_time.value = time.monotonic()
    assert np.allclose(controller.read_sample()["joint"], np.zeros(6))
    controller.collect_process = SimpleNamespace(is_alive=lambda: False)
    with pytest.raises(RuntimeError, match="exited"):
        controller.read_sample()
