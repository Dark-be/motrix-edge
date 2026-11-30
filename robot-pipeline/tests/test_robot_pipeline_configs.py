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

"""robot-pipeline 机型的配置文件：**能被解析** + 关键字段形状正确。

配置只在机器人进程启动时才被 yaml 解析——曾出现过 ``collector.skip_until_motion`` 缩进写坏、
``test_robot`` 启动直接失败而 CI 全绿的情况。本用例把「配置可解析 + 关键字段」纳入 CI
（配置是 YAML，不是代码，ruff 不会检查它）。
"""

import math
import re
from pathlib import Path

import pytest
import yaml
from config import load_config

_CONFIG_DIR = Path(__file__).resolve().parents[1] / "src" / "config"
_CONFIG_FILES = sorted(_CONFIG_DIR.glob("*.yml"))
# 需要「帧头跳过」配置的机型（遥操作系统；其余机型保留代码缺省 HEAD_SKIP_DEFAULTS）
_HEAD_SKIP_CONFIGS = ("test_robot.yml", "dual_piper.yml", "dual_alicia_piper.yml", "single_piper.yml")
# 声明深度观测的机型（见 wiki/design/robot_pipeline_depth.md）
_DEPTH_CONFIGS = ("test_robot.yml", "dual_piper.yml", "dual_alicia_piper.yml", "single_piper.yml")
# 机型 → 臂名（校验 ``robot.tcp.arms`` 的键名用；与机器人类的 ``ARM_NAMES`` 一致）
_TCP_ARMS = {
    "test_robot.yml": ("left", "right"),
    "dual_piper.yml": ("left", "right"),
    "dual_alicia_piper.yml": ("left", "right"),
    "single_piper.yml": ("right",),
}
# 出厂**开启** robot.tcp 的机型 → 公共偏移（米，法兰系；法兰 +z = 工具伸出方向）。
# dual piper 的末端实装长度固定，故默认开启；其余机型没有确定的装配长度 → 不带该段。
_TCP_SHIPPED_ON = {name: (0.0, 0.0, 0.12) for name in ("dual_piper.yml", "dual_alicia_piper.yml", "single_piper.yml")}


def _load(name: str) -> dict:
    return load_config(name)


def _raw(name: str) -> dict:
    return yaml.safe_load((_CONFIG_DIR / name).read_text())


def test_config_dir_is_populated():
    assert sorted(p.name for p in _CONFIG_FILES), f"未找到 robot-pipeline 机型配置：{_CONFIG_DIR}"


@pytest.mark.parametrize("name", ("dual_piper.yml", "dual_alicia_piper.yml"))
def test_multirate_camera_profiles_are_inline_and_match_robot_cameras(name):
    raw = _raw(name)
    assert "extends" not in raw
    assert "camera_config" not in raw["streams"]

    config = _load(name)
    assert config["streams"]["enabled"] is True
    assert config["streams"]["torque"] == {"enabled": True}
    assert config["robot"]["depth"]["enabled"] is False
    assert "step_rad" not in config["robot"]
    assert math.isclose(
        config["robot"]["max_joint_speed_rad_s"] / config["streams"]["control_hz"],
        2 * math.pi / 100,
    )
    profiles = config["streams"]["cameras"]["profiles"]
    assert set(profiles) == set(config["robot"]["cameras"])
    assert {(profile["width"], profile["height"]) for profile in profiles.values()} == {(640, 480)}
    for profile in profiles.values():
        assert all(isinstance(profile[key], int) and profile[key] > 0 for key in ("width", "height", "stream_fps"))
        assert 0 < float(profile["read_hz"]) <= profile["stream_fps"]
        assert profile["stream_fps"] == 30
        assert profile["read_hz"] == 30


def test_single_piper_reuses_dual_piper_cross_port_keys():
    """单臂与双臂机型共享机器档案键，只选择左主手 / 右从臂。"""
    single_ports = set(_load("single_piper.yml")["robot"]["ports"])
    dual_ports = set(_load("dual_piper.yml")["robot"]["ports"])

    assert single_ports == {"left_master", "right"}
    assert single_ports < dual_ports


@pytest.mark.parametrize("name", [p.name for p in _CONFIG_FILES])
def test_config_parses_and_declares_required_sections(name):
    data = _load(name)
    assert set(data) >= {"INFO_LEVEL", "server", "robot", "collector"}, f"{name} 缺少顶层段"
    assert data["server"]["host"], f"{name} 的 server.host 为空"
    assert int(data["server"]["port"]) > 0, f"{name} 的 server.port 非法"
    assert data["robot"].get("type"), f"{name} 的 robot.type 为空"


@pytest.mark.parametrize("name", [p.name for p in _CONFIG_FILES])
def test_collector_type_is_known(name):
    assert _load(name)["collector"]["type"] in ("act_mcap", "act_hdf5"), f"{name} 的 collector.type 未知"


@pytest.mark.parametrize("name", _HEAD_SKIP_CONFIGS)
def test_head_skip_block_shape(name):
    """遥操作机型必须显式带 ``collector.skip_until_motion``，且键名/取值范围与代码口径一致。"""
    block = _load(name)["collector"].get("skip_until_motion")
    assert isinstance(block, dict), f"{name} 缺少 collector.skip_until_motion"
    assert set(block) >= {"enabled", "joint_eps", "gripper_eps"}, f"{name} 的 skip_until_motion 键不全"
    assert block["enabled"] is True, f"{name} 的 skip_until_motion.enabled 应为 true"
    assert 0 < float(block["joint_eps"]) < 1, f"{name} 的 joint_eps 应落在 (0, 1) rad"
    assert 0 < float(block["gripper_eps"]) < 1, f"{name} 的 gripper_eps 应落在 (0, 1)"


@pytest.mark.parametrize("name", _DEPTH_CONFIGS)
def test_depth_block_shape(name):
    """有深度相机的机型显式带 ``robot.depth``：``enabled`` 是 bool、``cameras`` 是列表。

    相机名是否合法（必须属于该机型的 ``DEPTH_CAMERAS``）在启动时由
    ``BaseRobot._resolve_depth_cameras()`` 报错——这里只钉形状，避免配置写坏（如同款 YAML
    缩进事故）时 CI 发现不了。
    """
    block = _load(name)["robot"].get("depth")
    assert isinstance(block, dict), f"{name} 缺少 robot.depth"
    assert set(block) <= {"enabled", "cameras"}, f"{name} 的 robot.depth 有未知键：{set(block)}"
    assert isinstance(block["enabled"], bool), f"{name} 的 robot.depth.enabled 应为 bool"
    cameras = block.get("cameras")
    assert isinstance(cameras, list), f"{name} 的 robot.depth.cameras 应为列表（空 = 全部具备深度的相机）"
    assert all(isinstance(camera, str) and camera for camera in cameras), f"{name} 的 cameras 含空项"


@pytest.mark.parametrize("name", ("dual_piper.yml", "dual_alicia_piper.yml"))
def test_dual_arm_depth_is_disabled_by_default(name):
    """两种双臂采集机型默认不开深度，避免影响三路彩色采集。"""
    block = _load(name)["robot"]["depth"]
    assert block["enabled"] is False
    assert block["cameras"] == []  # 现场开启时，空列表 = 该机型声明的全部深度相机


def _resolve_tcp(section, arms):
    """调 robot-pipeline 的 ``robot.kinematics.tcp.resolve_tcp``（纯 numpy，无硬件依赖）。"""
    import importlib
    import sys

    src = str(_CONFIG_DIR.parent)  # robot-pipeline/src（配置目录的父目录）
    if src not in sys.path:
        sys.path.insert(0, src)
    return importlib.import_module("robot.kinematics.tcp").resolve_tcp(section, arms)


def test_tcp_block_shape_and_resolves():
    """``robot.tcp``（可选，见 wiki/design/robot_pipeline_tcp.md）：形状对 + 能被解析器接受。

    偏移写错（带旋转 / 不是 3 个数 / 臂名不认识）在启动期就报错（``BaseRobot`` 构造 →
    ``resolve_tcp``）；这里用**同一个解析器**把配置过一遗，避开「配置写坏但 CI 全绿」
    ——另外机型名到臂名的对应表也要同步，否则新开机型的 ``arms`` 覆盖会漏校验。
    """
    for path in _CONFIG_FILES:
        block = _load(path.name)["robot"].get("tcp")
        if block is None:
            continue
        assert path.name in _TCP_ARMS, f"{path.name} 带了 robot.tcp，但 _TCP_ARMS 没登记臂名"
        assert set(block) <= {"enabled", "offset", "arms"}, f"{path.name} 的 robot.tcp 有未知键：{set(block)}"
        resolved = _resolve_tcp(block, _TCP_ARMS[path.name])
        # 关闭 → 空（偏移不生效）；开启 → 逐臂都有值
        assert (resolved == {}) is not bool(block.get("enabled")), f"{path.name} 的 robot.tcp 解析结果与开关不符"


def test_tcp_offset_flag_matches_shipped_defaults():
    """出厂配置：两种双臂 Piper 机型 **默认开启**（尖端长度 = 该机型实装），其余机型不带 ``robot.tcp``。

    开启不等于随便开：offset 必须是与末端实装一致的量（dual piper 出厂 12 cm），换了末端 / 支架就得
    重验并改配置（现场改 ``<根>/config/dual_piper.yml`` 或机器档案，见 robot-pipeline/README.md）。
    没登记的机型（没有确定的装配长度）不带该段 → 法兰原点。
    """
    for name in _TCP_ARMS:
        block = _load(name)["robot"].get("tcp")
        shipped = _TCP_SHIPPED_ON.get(name)
        if shipped is None:
            assert block is None, f"{name} 出厂不该带 robot.tcp（没有确定的装配长度）"
            continue
        assert block is not None and block.get("enabled") is True, f"{name} 的 robot.tcp 出厂应为开启"
        assert tuple(block.get("offset") or ()) == shipped, f"{name} 的 robot.tcp.offset 与出厂尖端长度不符"


def test_teleop_block_shape_and_offsets():
    """``robot.teleop``（可选，见 wiki/design/robot_pipeline_teleop.md）形状校验。

    偏置长度 / 数值写错在机器人构造期报错；这里钉形状与臂名（与 ``_TCP_ARMS`` 同一份机器人类
    声明），避免配置写坏时 CI 全绿。
    """
    for path in _CONFIG_FILES:
        block = _load(path.name)["robot"].get("teleop")
        if block is None:
            continue
        assert set(block) <= {"joint_offset", "pose_offset", "follow_space", "follow_axes", "pose_position_scale"}, (
            f"{path.name} 的 robot.teleop 有未知键：{set(block)}"
        )
        follow_space = block.get("follow_space", "joint")
        assert follow_space in {"joint", "pose"}, f"{path.name} 的 follow_space 非法：{follow_space!r}"
        follow_axes = block.get("follow_axes")
        if follow_axes is not None:
            assert follow_space == "pose", f"{path.name} 只有 pose 跟随可配置 follow_axes"
            assert follow_axes and len(follow_axes) == len(set(follow_axes)), f"{path.name} 的 follow_axes 非空且不重复"
            assert set(follow_axes) <= {"x", "y", "z", "roll", "pitch", "yaw"}, (
                f"{path.name} 的 follow_axes 非法：{follow_axes!r}"
            )
        for key in ("joint_offset", "pose_offset", "pose_position_scale"):
            offset = block.get(key)
            if offset is None:
                continue
            if isinstance(offset, dict):
                assert path.name in _TCP_ARMS, f"{path.name} 带了逐臂 {key}，但 _TCP_ARMS 没登记臂名"
                assert set(offset) <= set(_TCP_ARMS[path.name]), f"{path.name} 的 {key} 含未知臂：{set(offset)}"
                per_arm = list(offset.values())
            else:
                per_arm = [offset]
            assert per_arm, f"{path.name} 的 {key} 为空"
            for values in per_arm:
                dim = 3 if key == "pose_position_scale" else 6
                assert isinstance(values, list) and len(values) == dim, (
                    f"{path.name} 的 {key} 每臂应为 {dim} 个值，实为 {values!r}"
                )
                assert all(isinstance(v, (int, float)) and math.isfinite(v) for v in values), (
                    f"{path.name} 的 {key} 含非数值项：{values!r}"
                )


def _registered_robot_types() -> set[str]:
    """``robot.type`` 的合法取值 = ``robot/__init__.py::ROBOT_REGISTRY`` 的键。

    只读源码文本、不 import（robot-pipeline 的 SDK 依赖不在当前环境里）；解析不到就跳过，
    避免用例因注册表写法变化而误报。
    """
    source = (_CONFIG_DIR.parent / "robot" / "__init__.py").read_text()
    if "ROBOT_REGISTRY" not in source:
        return set()
    block = source.split("ROBOT_REGISTRY", 1)[1].split("}", 1)[0]
    return set(re.findall(r'"([a-z][a-z0-9_]*)"\s*:', block))


@pytest.mark.parametrize("name", [p.name for p in _CONFIG_FILES])
def test_robot_type_is_registered(name):
    registered = _registered_robot_types()
    if not registered:
        pytest.skip("未解析到 ROBOT_REGISTRY")
    assert _load(name)["robot"]["type"] in registered, f"{name} 的 robot.type 不是已注册机型"


def test_dual_piper_variants_share_execution_and_capture_defaults():
    piper = _load("dual_piper.yml")
    alicia = _load("dual_alicia_piper.yml")
    for key in ("init_joint", "init_gripper", "gravity", "tcp", "teleop", "depth", "cameras"):
        assert alicia["robot"][key] == piper["robot"][key], key
    assert alicia["streams"] == piper["streams"]
    assert {k: v for k, v in alicia["collector"].items() if k != "save_dir"} == {
        k: v for k, v in piper["collector"].items() if k != "save_dir"
    }
    for arm in ("left", "right"):
        assert alicia["robot"]["ports"][arm] == piper["robot"]["ports"][arm]


def test_single_piper_matches_dual_operational_defaults():
    single = _load("single_piper.yml")
    dual = _load("dual_piper.yml")
    for key in ("tcp",):
        assert single["robot"][key] == dual["robot"][key]
    assert single["robot"]["depth"]["enabled"] is True
    assert single["robot"]["init_joint"] == dual["robot"]["init_joint"][6:]
    assert single["robot"]["teleop"]["joint_offset"]["right"] == dual["robot"]["teleop"]["joint_offset"]["right"]
    assert {key: value for key, value in single["collector"].items() if key != "save_dir"} == {
        key: value for key, value in dual["collector"].items() if key != "save_dir"
    }
