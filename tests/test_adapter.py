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

"""adapter 包测试 —— RobotAdapter 契约 + discover 驱动发现（不启动 SDK 进程）。

覆盖：discover_adapter（无进程 → None / 解析自描述）、get_adapter（按 discovered
实例化 / 未知类型报错 / 能力校验）、adapter_details（静态列出全部注册适配器）、
capabilities 能力声明、health / ready。机器人 SDK 进程（HTTP + 共享内存）集成不在常规
测试套件内。
"""

from types import SimpleNamespace

import numpy as np
import pytest
from fake_robot import FakeRobotAdapter

from motrix_edge.adapter import (
    DEFAULT_DISCOVER_HOST,
    DEFAULT_DISCOVER_PORT,
    adapter_details,
    discover_adapter,
    get_adapter,
    resolve_discover_host,
    resolve_discover_target,
    robot_adapters,
)
from motrix_edge.adapter import test_adapter as test_adapter_mod
from motrix_edge.adapter.base import (
    CAMERA_PREFIX,
    DEPTH_PREFIX,
    KEY_ACTION,
    KEY_POSE,
    KEY_POSE_TARGET,
    KEY_QPOS,
    ActionSpace,
    AdapterCapability,
    DiscoveredRobot,
    RobotAdapter,
    RobotCapabilities,
)
from motrix_edge.adapter.dual_piper_adapter import DualPiperAdapter
from motrix_edge.adapter.http_contract import (
    FIELD_ACTION,
    FIELD_ARMS,
    FIELD_DATA_DIR,
    FIELD_DETAIL,
    FIELD_HEAD_SKIP,
    FIELD_LAYOUT,
    FIELD_META,
    FIELD_OK,
    FIELD_RECORDING,
    FIELD_RUNNING,
    FIELD_STREAMS,
    FIELD_TELEOP_ENABLED,
    FIELD_TELEOP_FOLLOW_AXES,
    FIELD_TELEOP_FOLLOW_SPACE,
    FIELD_TELEOP_MODE,
    PATH_CAPTURE_CANCEL,
    PATH_CAPTURE_END,
    PATH_CAPTURE_START,
    PATH_CAPTURE_STATUS,
    PATH_CAPTURE_SYNC,
    PATH_EXECUTE,
    PATH_HEALTH,
    PATH_RESET,
    PATH_ROLLOUT,
    PATH_TELEOP,
)
from motrix_edge.adapter.single_piper_adapter import SinglePiperAdapter
from motrix_edge.errors import ErrorCode

# 一个标准的机器人进程 discover 响应 robot 块（身份 name / type + 自报连接参数）
_ROBOT_DICT = {
    "name": "Test Robot",
    "type": "test_robot",
    "running": True,  # 探活用：进程可达但未运行 → 未发现
}


# ---- discover_adapter（向固定端口发 discover）--------------------------------


def make_discovered(**overrides) -> DiscoveredRobot:
    """构造一个机器人进程 discover 结果（name / type + 可选自报连接参数）。"""
    base = {
        "name": "Test Robot",
        "type": "test_robot",
    }
    base.update(overrides)
    return DiscoveredRobot(**base)


def _patch_discover_client(monkeypatch, payload=None, error=None, seen=None):
    """把 discover_adapter 里的 ``httpx.Client`` 替换为桩（返回 canned 响应或抛错）。"""

    class _Resp:
        def __init__(self, payload):
            self._p = payload

        def raise_for_status(self):
            pass

        def json(self):
            return self._p

    class _Client:
        def __init__(self, *a, **k):
            self._payload = payload
            self._error = error
            if seen is not None:
                seen.update(k)

        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

        def post(self, *a, **k):
            if self._error is not None:
                raise self._error
            return _Resp(self._payload)

    monkeypatch.setattr("motrix_edge.adapter.httpx", SimpleNamespace(Client=_Client))


def test_discover_adapter_returns_none_when_no_process(monkeypatch):
    """discover_adapter(host, port)：进程不可达（网络错误）→ None（节点持续重试）。"""
    _patch_discover_client(monkeypatch, error=OSError("connection refused"))
    assert discover_adapter(host="127.0.0.1", port=1) is None


def test_discover_adapter_instantiates_adapter(monkeypatch):
    """discover_adapter(host, port)：发现 + 实例化一步完成，返回实例化后的 adapter。"""
    _patch_discover_client(monkeypatch, payload={"status": "accepted", "robot": _ROBOT_DICT})
    adapter = discover_adapter(host="127.0.0.1", port=8090)
    assert adapter is not None
    assert isinstance(adapter, test_adapter_mod.TestRobotAdapter)
    assert adapter.name == "Test Robot"  # 身份来自 discover（name 展示 / type 实例化）
    assert adapter.type == "test_robot"


def test_discover_adapter_uses_reported_connection_params(monkeypatch):
    """进程自报的 endpoint / shm_name 进 adapter 构造（类常量退化为缺省值）。

    回归：曾只取 name / type，导致换端口后「discover 成功、指令仍发往写死的 8090」。
    """
    robot = dict(
        _ROBOT_DICT,
        endpoint="http://127.0.0.1:8091",
        shm_name="reported_obs",
    )
    _patch_discover_client(monkeypatch, payload={"status": "accepted", "robot": robot})
    adapter = discover_adapter(host="127.0.0.1", port=8091)
    assert adapter is not None
    assert adapter.sdk_url == "http://127.0.0.1:8091"  # 不是类常量缺省 8090
    assert adapter.shm_name == "reported_obs"


def test_discover_tcp_status_overrides_pose_frame_and_offsets():
    """位姿系与 TCP 偏移以机器人上报为准：Edge 不再把 tcp 位姿误当 flange。"""
    adapter = get_adapter(
        make_discovered(
            type="dual_piper",
            pose_frame="tcp",
            tcp_offset={"left": [0.0, 0.0, 0.13], "right": [0.0, 0.0, 0.08]},
        )
    )

    assert adapter.pose_frame == "tcp"
    assert adapter.capabilities.pose_frame == "tcp"
    offsets = adapter.tcp_offset_by_arm()
    np.testing.assert_allclose(offsets["left"], [0.0, 0.0, 0.13])
    np.testing.assert_allclose(offsets["right"], [0.0, 0.0, 0.08])


def test_old_process_without_tcp_status_keeps_adapter_pose_frame():
    """旧机器人进程不带 pose_frame / tcp_offset：回退 adapter 类常量，不猜 TCP。"""
    adapter = get_adapter(make_discovered(type="dual_piper"))

    assert adapter.pose_frame == "flange"
    assert adapter.capabilities.pose_frame == "flange"
    assert adapter.tcp_offset_by_arm() == {}


def test_discover_adapter_uses_runtime_depth_publication_layout(monkeypatch):
    robot = dict(
        _ROBOT_DICT,
        observation_keys=[
            KEY_QPOS,
            KEY_ACTION,
            f"{CAMERA_PREFIX}cam_head",
            f"{CAMERA_PREFIX}cam_left_wrist",
            f"{CAMERA_PREFIX}cam_right_wrist",
        ],
    )
    _patch_discover_client(monkeypatch, payload={"status": "accepted", "robot": robot})

    adapter = discover_adapter(host="127.0.0.1", port=8090)

    assert adapter is not None
    assert not any(key.startswith(DEPTH_PREFIX) for key in adapter.capabilities.observation_keys)


def test_adapter_falls_back_to_class_constants():
    """无 discover 上报（如进程内测试 / 老进程）：连接参数回退 adapter 类常量。"""
    adapter = get_adapter(make_discovered())
    assert adapter.sdk_url == test_adapter_mod.TestRobotAdapter.SDK_URL.rstrip("/")
    assert adapter.shm_name == test_adapter_mod.TestRobotAdapter.SHM_NAME


def test_discover_adapter_none_when_not_running(monkeypatch):
    """discover_adapter(host, port)：进程可达但未运行 → None。"""
    robot = dict(_ROBOT_DICT, running=False)
    _patch_discover_client(monkeypatch, payload={"status": "accepted", "robot": robot})
    assert discover_adapter(host="127.0.0.1", port=8090) is None


def test_discover_adapter_none_when_unknown_type(monkeypatch):
    """discover_adapter(host, port)：discover 返回未注册 type → None（持续重试）。"""
    robot = dict(_ROBOT_DICT, type="no_such_adapter")
    _patch_discover_client(monkeypatch, payload={"status": "accepted", "robot": robot})
    assert discover_adapter(host="127.0.0.1", port=8090) is None


# ---- adapter_details（静态列出全部注册适配器，与 discover 无关）---------------


def test_adapter_details_lists_all_registered():
    """adapter_details：静态列出全部注册适配器（不 discover；缺 SDK / 导入失败跳过）。

    只列 type / available / capabilities（id / name 由 discover 赋予，静态列表不列）。
    """
    details = adapter_details()
    assert len(details) >= 1
    info = next(d for d in details if d["type"] == "test_robot")
    assert info["type"] == "test_robot"
    assert "id" not in info and "name" not in info  # id / name 非静态列表项
    assert info["available"] is True
    caps = info["capabilities"]
    assert caps["action_dim"] == 14  # 兼容字段 = 缺省 joint+gripper 布局（双臂 7 × 2）
    assert caps["action_dims"] == {"joint": 12, "gripper": 2}
    assert caps["action_spaces"] == ["joint", "gripper"]
    assert caps["pose_frame"] == "fk"
    assert caps["state_arms"] == ["left", "right"]
    assert any(item["name"] == "joint+gripper" for item in caps["action_layouts"])
    assert caps["image_names"] == ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    assert caps["capabilities"]["capture"] is True
    assert caps["capabilities"]["execute"] is True


# ---- FakeRobotAdapter 契约（health / ready）----------------------------------


def test_health_reflects_availability():
    """health / ready：机器人不可用（available=False）→ 不健康、未就绪。"""
    adapter = FakeRobotAdapter(available=False)
    assert adapter.health().ok is False
    assert adapter.ready is False


def test_fake_adapter_applies_combined_and_pose_delta_layouts():
    """进程内 fake 必须真实写入组合段与 pose_delta，不能只记录一次调用。"""
    adapter = FakeRobotAdapter()
    assert adapter.capabilities.pose_frame == "fk"
    joints = np.arange(12, dtype=float)
    gripper = np.array([0.25, 0.75])

    adapter.execute(np.concatenate([joints, gripper]), layout="joint+gripper")
    first = adapter.observe()
    assert np.array_equal(first[KEY_QPOS], np.concatenate([joints, gripper]))
    assert np.array_equal(first[KEY_ACTION], np.concatenate([joints, gripper]))

    delta = np.array([0.1, 0, 0, 0, 0, 0, -0.1, 0, 0, 0, 0, 0], dtype=float)
    adapter.rollout(delta, layout="pose_delta")
    second = adapter.observe()
    assert np.allclose(second[KEY_POSE], delta)

    with pytest.raises(ValueError, match="invalid layout"):
        adapter.execute([0.0], layout="wrench")


def test_fake_adapter_rejects_nested_action_vector():
    adapter = FakeRobotAdapter()

    with pytest.raises(ValueError, match="flat 1-D"):
        adapter.execute([[0.0] * 12], layout="joint")


def test_fake_adapter_reset_restores_observable_home_state():
    adapter = FakeRobotAdapter()
    adapter.execute(
        np.concatenate([np.arange(1, 13, dtype=float), np.array([0.25, 0.75])]),
        layout="joint+gripper",
    )
    adapter.execute(np.ones(12), layout="pose")

    adapter.reset()

    observation = adapter.observe()
    assert np.array_equal(observation[KEY_QPOS], np.concatenate([np.zeros(12), np.ones(2)]))
    assert np.array_equal(observation[KEY_ACTION], np.concatenate([np.zeros(12), np.ones(2)]))
    assert np.array_equal(observation[KEY_POSE], np.zeros(12))

    delta = np.array([0.1, 0, 0, 0, 0, 0, -0.1, 0, 0, 0, 0, 0], dtype=float)
    adapter.execute(delta, layout="pose_delta")
    assert np.allclose(adapter.observe()[KEY_POSE], delta)


# ---- get_adapter（discover 结果参数化）----------------------------------------


def test_get_adapter_parameterized_by_discovered():
    """get_adapter(discovered)：按进程 type 实例化，身份来自 discover、能力来自类常量。"""
    adapter = get_adapter(make_discovered())
    assert isinstance(adapter, test_adapter_mod.TestRobotAdapter)
    assert isinstance(adapter, RobotAdapter)
    assert adapter.name == "Test Robot"  # 身份来自 discover（name 展示 / type 实例化）
    assert adapter.type == "test_robot"
    # 能力与连接参数来自类级常量（不随 discover 传输）
    assert adapter.action_dim == 14
    assert adapter.action_dims == {"joint": 12, "gripper": 2}
    assert adapter.images == ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    assert adapter.sdk_url == "http://127.0.0.1:8090"
    assert adapter.shm_name == "test_robot_obs"


def test_get_adapter_requires_discovered():
    """get_adapter 只做实例化：须传 discovered（discover 由调用方完成）。"""
    with pytest.raises(TypeError):
        get_adapter()  # type: ignore[call-arg]


def test_get_adapter_unknown_type_raises():
    """discover 返回未注册的 type → ValueError。"""
    discovered = make_discovered(type="no_such_adapter")
    with pytest.raises(ValueError):
        get_adapter(discovered)


def test_capabilities_declares_action_dim_and_observation_keys():
    adapter = get_adapter(make_discovered())
    caps = adapter.capabilities
    assert caps.action_dim == 14
    assert caps.action_dims == {"joint": 12, "gripper": 2}
    assert caps.action_spaces == ["joint", "gripper"]
    assert caps.pose_dim == 12
    assert caps.pose_frame == "fk"
    assert caps.observation_keys == [
        KEY_QPOS,
        KEY_ACTION,
        KEY_POSE,
        f"{CAMERA_PREFIX}cam_head",
        f"{CAMERA_PREFIX}cam_left_wrist",
        f"{CAMERA_PREFIX}cam_right_wrist",
    ]
    assert KEY_POSE_TARGET not in caps.observation_keys
    assert caps.image_names == ["cam_head", "cam_left_wrist", "cam_right_wrist"]


_VALID_DUAL_ARM_POSE = np.asarray(
    [0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 0.4, 0.5, 0.6, 0.04, 0.05, 0.06],
    dtype=np.float32,
)


@pytest.mark.parametrize(
    ("enabled_arms", "expected_pose"),
    [
        (None, _VALID_DUAL_ARM_POSE),
        (["right"], _VALID_DUAL_ARM_POSE[6:]),
    ],
)
def test_test_robot_observe_returns_pose_for_enabled_arms(monkeypatch, enabled_arms, expected_pose):
    """TestRobot 的 pose 能力声明与 observe 输出一致，并与 qpos/action 同步按臂裁剪。"""

    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            return {
                "qpos": np.arange(14, dtype=np.float64),
                "action": np.arange(14, dtype=np.float64) + 100,
                "pose": _VALID_DUAL_ARM_POSE.astype(np.float64),
                "images": [np.zeros((4, 4, 3), dtype=np.uint8)] * 3,
            }

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    adapter = test_adapter_mod.TestRobotAdapter()
    if enabled_arms is not None:
        adapter.configure(enabled_arms=enabled_arms)

    obs = adapter.observe()

    assert obs is not None
    np.testing.assert_array_equal(obs[KEY_POSE], expected_pose)
    assert adapter.pose_dim == expected_pose.size
    assert KEY_POSE in adapter.capabilities.observation_keys


def test_dual_alicia_adapter_shares_piper_cartesian_capabilities(monkeypatch):
    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            return {
                "qpos": np.zeros(14),
                "action": np.zeros(14),
                "pose": _VALID_DUAL_ARM_POSE.astype(np.float64),
                "images": [np.zeros((4, 4, 3), dtype=np.uint8)] * 3,
            }

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    adapter = get_adapter(make_discovered(name="Dual Alicia Piper", type="dual_alicia_piper"))

    caps = adapter.capabilities
    assert caps.action_spaces == ["joint", "joint_delta", "pose", "pose_delta", "gripper"]
    assert caps.action_dims == {"joint": 12, "joint_delta": 12, "pose": 12, "pose_delta": 12, "gripper": 2}
    assert KEY_POSE in caps.observation_keys
    assert adapter.pose_dim == 12
    assert KEY_POSE in adapter.observe()


def test_capabilities_dict_and_supports():
    adapter = get_adapter(make_discovered())
    caps = adapter.capabilities
    assert caps.capabilities[AdapterCapability.CAPTURE] is True
    assert caps.capabilities[AdapterCapability.EXECUTE] is True
    assert caps.supports(AdapterCapability.CAPTURE) is True
    assert caps.supports(AdapterCapability.EXECUTE) is True
    # 未声明的能力 → False（supports 缺省为 False）
    assert RobotCapabilities(capabilities={}).supports(AdapterCapability.CAPTURE) is False


def test_capabilities_preserves_legacy_positional_field_order():
    """新增能力字段不得改变既有位置参数的绑定顺序。"""
    capabilities = {AdapterCapability.EXECUTE: True}
    caps = RobotCapabilities("robot", "1.0", 14, ["joint"], 12, [KEY_QPOS], capabilities)

    assert caps.robot_model_id == "robot"
    assert caps.robot_model_version == "1.0"
    assert caps.action_dim == 14
    assert caps.action_spaces == ["joint"]
    assert caps.pose_dim == 12
    assert caps.observation_keys == [KEY_QPOS]
    assert caps.capabilities is capabilities
    assert caps.action_dims == {}
    assert caps.pose_frame == "unknown"


def test_fallback_when_no_discovered():
    """无 discover（进程内测试）→ 回退类级常量身份 / 能力。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    assert adapter.name == "test_robot"
    assert adapter.capabilities.robot_model_id == "test-robot"
    assert adapter.capabilities.robot_model_version == "0.0.0"
    assert adapter.action_dim == 14
    assert adapter.images == ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    assert adapter.sdk_url == "http://127.0.0.1:8090"


def test_robot_adapters_lists_entry_points():
    names = {t for t, _, _ in robot_adapters()}
    assert names >= {"test_robot", "dual_piper", "dual_alicia_piper", "single_piper"}


def test_single_piper_adapter_matches_robot_contract():
    adapter = SinglePiperAdapter()

    assert adapter.ARM_NAMES == ("right",)
    assert adapter.enabled_arms == ["right"]
    assert adapter.action_dim == 7
    assert adapter.capabilities.action_spaces == ["joint", "joint_delta", "pose", "pose_delta", "gripper"]
    assert adapter.capabilities.pose_dim == 6
    assert adapter.capabilities.pose_frame == "flange"
    assert adapter.images == ["cam_head", "cam_right_wrist"]
    assert {"joint+gripper", "joint_delta+gripper", "pose+gripper", "pose_delta+gripper"} <= set(
        adapter.action_layouts()
    )


def test_get_single_piper_adapter_from_entry_point():
    adapter = get_adapter(make_discovered(name="Single Piper", type="single_piper"))

    assert isinstance(adapter, SinglePiperAdapter)
    assert adapter.name == "Single Piper"


def test_get_adapter_with_required_capability():
    # TestRobotAdapter 同时支持采集 + 执行 → 两个能力都能通过校验
    cap = get_adapter(make_discovered(), required_capability=AdapterCapability.CAPTURE)
    assert isinstance(cap, RobotAdapter)
    exc = get_adapter(make_discovered(), required_capability=AdapterCapability.EXECUTE)
    assert isinstance(exc, RobotAdapter)


def test_robot_adapters_filters_by_capability():
    expected = {"test_robot", "dual_piper", "dual_alicia_piper", "single_piper"}
    assert expected <= {t for t, _, _ in robot_adapters(AdapterCapability.CAPTURE)}
    assert expected <= {t for t, _, _ in robot_adapters(AdapterCapability.EXECUTE)}
    assert expected <= {t for t, _, _ in robot_adapters(AdapterCapability.STREAMING)}


# ---- execute（校验维度再发送）------------------------------------------------


class _FakeHttp:
    """adapter 的 HTTP 客户端桩：记录 post 调用（不真实发送），统一返回 ``status_code``。"""

    def __init__(self, status_code=200):
        self.posts = []
        self.status_code = status_code  # 409 = SDK 拒绝（遥操作中推理让位）

    def post(self, url, json=None):
        self.posts.append((url, json))

        def raise_for_status():
            if self.status_code is not None and self.status_code >= 400:
                raise RuntimeError(f"HTTP {self.status_code}")

        return SimpleNamespace(status_code=self.status_code, raise_for_status=raise_for_status)


def _exec_adapter():
    """构造已注入 fake HTTP 客户端的 TestRobotAdapter（execute 转发用）。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    adapter._http = _FakeHttp()
    return adapter


def test_execute_validates_dimension_before_sending():
    """execute：维度不符 → 抛 ValueError（不发送 HTTP）。"""
    adapter = _exec_adapter()
    with pytest.raises(ValueError, match=r"execute joint\+gripper action dim"):
        adapter.execute([0.0] * 5)  # 5 != 缺省 joint+gripper 布局 14
    assert adapter._http.posts == []  # 未发送


def test_execute_sends_after_dimension_check():
    """execute：维度正确 → 本地记录 + HTTP 转发（action 为 float64 list）。"""
    adapter = _exec_adapter()
    qpos = [0.0] * adapter.action_dim
    adapter.execute(qpos)
    assert adapter.executed == [qpos]  # 本地记录（供测试断言）
    assert len(adapter._http.posts) == 1
    url, body = adapter._http.posts[0]
    assert url == PATH_EXECUTE
    assert body == {
        FIELD_ACTION: qpos,
        FIELD_LAYOUT: "joint+gripper",
        FIELD_ARMS: ["left", "right"],
    }


def test_reset_and_execute_raise_when_sdk_rejects():
    adapter = _exec_adapter()
    adapter._http = _FakeHttp(status_code=500)

    with pytest.raises(RuntimeError, match="HTTP 500"):
        adapter.reset()
    with pytest.raises(RuntimeError, match="HTTP 500"):
        adapter.execute([0.0] * adapter.action_dim)

    assert adapter.executed == []  # 失败请求不能记录成已执行动作
    assert [path for path, _ in adapter._http.posts] == [PATH_RESET, PATH_EXECUTE]


# ---- teleop（遥操作 / 人工接管）----------------------------------------------


def test_set_teleop_forwards_to_sdk():
    """set_teleop：本地记录 + HTTP 转发 SDK /v1/teleop（enabled 为 bool，mode 仅在开启时透传）。"""
    adapter = _exec_adapter()
    adapter.set_teleop(True)
    assert adapter.teleop_enabled is True  # 本地回显
    assert adapter.teleop_mode is None  # 未指定模式 → 不发 mode 字段（进程侧缺省 absolute）
    assert len(adapter._http.posts) == 1
    url, body = adapter._http.posts[0]
    assert url == PATH_TELEOP
    assert body == {FIELD_TELEOP_ENABLED: True}

    adapter.set_teleop(True, "delta")  # 人工接管（增量）
    assert adapter.teleop_mode == "delta"
    assert adapter._http.posts[-1] == (PATH_TELEOP, {FIELD_TELEOP_ENABLED: True, FIELD_TELEOP_MODE: "delta"})

    adapter.set_teleop(True, "absolute", follow_space="pose", follow_axes=["x", "yaw"])
    assert adapter.teleop_follow_space == "pose"
    assert adapter.teleop_follow_axes == ["x", "yaw"]
    assert adapter._http.posts[-1] == (
        PATH_TELEOP,
        {
            FIELD_TELEOP_ENABLED: True,
            FIELD_TELEOP_MODE: "absolute",
            FIELD_TELEOP_FOLLOW_SPACE: "pose",
            FIELD_TELEOP_FOLLOW_AXES: ["x", "yaw"],
        },
    )

    adapter.set_teleop(False)
    assert adapter.teleop_enabled is False
    assert adapter.teleop_mode is None  # 关闭后不留模式
    assert adapter.teleop_follow_space is None
    assert adapter.teleop_follow_axes is None
    assert adapter._http.posts[-1] == (PATH_TELEOP, {FIELD_TELEOP_ENABLED: False})


def test_set_teleop_does_not_change_local_state_when_sdk_rejects():
    """SDK 未接受切换时，Edge 本地镜像不得先行翻转。"""
    adapter = _exec_adapter()
    adapter._http = _FakeHttp(status_code=500)

    with pytest.raises(RuntimeError, match="HTTP 500"):
        adapter.set_teleop(True, "delta")

    assert adapter.teleop_enabled is False
    assert adapter.teleop_mode is None


def test_health_reconciles_teleop_state_reported_by_sdk():
    """SDK 重启后 health 为权威源，可纠正 Edge 残留的 teleop=True 镜像。"""

    class _HealthHttp:
        @staticmethod
        def get(url):
            assert url == PATH_HEALTH
            return SimpleNamespace(
                status_code=200,
                json=lambda: {
                    FIELD_OK: True,
                    FIELD_DETAIL: "",
                    FIELD_TELEOP_ENABLED: False,
                    FIELD_TELEOP_MODE: None,
                    FIELD_STREAMS: {"enabled": True, "camera_errors": {"head": "disconnected"}},
                },
            )

    adapter = test_adapter_mod.TestRobotAdapter()
    adapter.teleop_enabled = True
    adapter.teleop_mode = "delta"
    adapter._http = _HealthHttp()

    health = adapter.health()
    assert health.ok is True
    assert health.streams == {"enabled": True, "camera_errors": {"head": "disconnected"}}
    assert adapter.teleop_enabled is False
    assert adapter.teleop_mode is None


def test_health_keeps_teleop_mirror_for_legacy_sdk_response():
    """旧 SDK health 不带遥操字段时保持本地镜像，不把缺失误解为 False。"""

    class _LegacyHealthHttp:
        @staticmethod
        def get(url):
            assert url == PATH_HEALTH
            return SimpleNamespace(status_code=200, json=lambda: {FIELD_OK: True, FIELD_DETAIL: ""})

    adapter = test_adapter_mod.TestRobotAdapter()
    adapter.teleop_enabled = True
    adapter.teleop_mode = "delta"
    adapter._http = _LegacyHealthHttp()

    assert adapter.health().ok is True
    assert adapter.teleop_enabled is True
    assert adapter.teleop_mode == "delta"


@pytest.mark.parametrize("streams", [None, [], "invalid"])
def test_health_normalizes_missing_or_invalid_streams(streams):
    """旧 SDK 缺失 streams 或异常类型不得泄漏到公开 HealthStatus。"""

    class _HealthHttp:
        @staticmethod
        def get(url):
            assert url == PATH_HEALTH
            payload = {FIELD_OK: True, FIELD_DETAIL: ""}
            if streams is not None:
                payload[FIELD_STREAMS] = streams
            return SimpleNamespace(status_code=200, json=lambda: payload)

    adapter = test_adapter_mod.TestRobotAdapter()
    adapter._http = _HealthHttp()

    assert adapter.health().streams == {}


# ---- rollout（推理闭环：遥操作中 SDK 拒绝）------------------------------------


def test_rollout_returns_true_on_accepted():
    """rollout：SDK 接受（200）→ True（本拍已下发）。"""
    adapter = _exec_adapter()
    assert adapter.rollout([0.0] * adapter.action_dim) is True
    assert adapter.rollout_calls == 1
    assert adapter.rollout_refused_calls == 0


def test_rollout_returns_false_when_sdk_refuses_teleop():
    """rollout：SDK 返回 409（遥操作 / 人工接管中）→ False，计数与日志限流位翻转。"""
    adapter = _exec_adapter()
    adapter._http = _FakeHttp(status_code=409)  # SDK 拒绝（遥操作中推理让位）
    assert adapter.rollout([0.0] * adapter.action_dim) is False
    assert adapter.rollout([0.0] * adapter.action_dim) is False
    assert adapter.rollout_calls == 2
    assert adapter.rollout_refused_calls == 2
    assert adapter._rollout_refused_logged is True  # 日志只在进入拒绝时记一条

    adapter._http = _FakeHttp(status_code=None)  # 遥操作结束：恢复下发
    assert adapter.rollout([0.0] * adapter.action_dim) is True
    assert adapter._rollout_refused_logged is False


def test_rollout_raises_for_unexpected_http_error():
    """409 以外的失败表示动作未下发，不能返回 True。"""
    adapter = _exec_adapter()
    adapter._http = _FakeHttp(status_code=500)

    with pytest.raises(RuntimeError, match="HTTP 500"):
        adapter.rollout([0.0] * adapter.action_dim)


# ---- layout="joint+gripper"（按臂子集：关节 + 夹爪一次写入所选臂）------------------


def test_rollout_layout_forwards_selected_arms_and_gripper():
    """layout="joint+gripper" + arms：一次提交所选臂的「6 关节 + 1 夹爪」，走 /v1/rollout（带 arms）。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])
    action = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]

    assert adapter.rollout(action, layout="joint+gripper", arms=["right"]) is True
    assert adapter.rollout_calls == 1
    assert adapter._http.posts == [
        (PATH_ROLLOUT, {FIELD_ACTION: action, FIELD_LAYOUT: "joint+gripper", FIELD_ARMS: ["right"]})
    ]


def test_rollout_layout_rejects_wrong_dimension_before_sending():
    """layout="joint+gripper" + arms：维度 / 有限性不符 → 精确 ValueError（**不发送** HTTP）。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])

    with pytest.raises(ValueError, match="action dim"):
        adapter.rollout([0.0] * 6, layout="joint+gripper", arms=["right"])  # 单臂 = 6 关节 + 1 夹爪 = 7
    with pytest.raises(ValueError, match="non-finite"):
        adapter.rollout([0.0] * 6 + [float("nan")], layout="joint+gripper", arms=["right"])
    assert adapter._http.posts == []  # 一次都没发


def test_rollout_layout_rejects_nested_action_vector():
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])
    with pytest.raises(ValueError, match="flat 1-D"):
        adapter._expand_layout([[0.0] * 7], "rollout", layout="joint+gripper", arms=["right"])


def test_expand_layout_reports_non_finite_values_for_every_scope_branch():
    adapter = test_adapter_mod.TestRobotAdapter()
    adapter.configure(enabled_arms=["right"])

    with pytest.raises(ValueError, match="rollout joint action contains non-finite values"):
        adapter._expand_layout([0.0] * 5 + [float("nan")], "rollout", layout="joint", arms=["right"])
    with pytest.raises(ValueError, match="rollout joint action contains non-finite values"):
        adapter._expand_layout([0.0] * 5 + [float("inf")], "rollout", layout="joint")

    no_arm_adapter = FakeRobotAdapter()
    with pytest.raises(ValueError, match="execute joint action contains non-finite values"):
        no_arm_adapter._expand_layout([0.0] * 11 + [float("nan")], "execute", layout="joint")


def test_rollout_layout_rejects_explicitly_selected_disabled_arm():
    """显式 arms 不能绕过 capability 裁剪控制已禁用的物理臂。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])

    with pytest.raises(ValueError, match="disabled"):
        adapter.rollout([0.0] * 7, layout="joint+gripper", arms=["left"])
    assert adapter._http.posts == []


def test_rollout_layout_returns_false_when_sdk_refuses_teleop():
    """layout + arms 的 rollout：SDK 409（遥操作中）→ False（同一套让位语义 / 计数 / 限流标志）。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])
    adapter._http = _FakeHttp(status_code=409)

    assert adapter.rollout([0.0] * 7, layout="joint+gripper", arms=["right"]) is False
    assert adapter.rollout_calls == 1
    assert adapter.rollout_refused_calls == 1
    assert adapter._rollout_refused_logged is True


# ---- capture episode（采集回合控制）------------------------------------------


def test_start_end_cancel_capture_forwards_to_sdk():
    """采集生命周期完整转发到 SDK。"""
    adapter = _exec_adapter()
    adapter.start_capture()
    adapter.end_capture()
    adapter.cancel_capture()
    assert [p[0] for p in adapter._http.posts] == [PATH_CAPTURE_START, PATH_CAPTURE_END, PATH_CAPTURE_CANCEL]


def test_base_capture_cancel_fails_when_adapter_does_not_implement_it():
    with pytest.raises(NotImplementedError, match="capture cancel is not implemented"):
        RobotAdapter.cancel_capture(SimpleNamespace())


def test_capture_commands_raise_when_sdk_rejects():
    adapter = _exec_adapter()
    adapter._http = _FakeHttp(status_code=500)

    for call in (
        adapter.start_capture,
        adapter.end_capture,
        adapter.cancel_capture,
        lambda: adapter.sync_capture_meta({"task_name": "test"}),
    ):
        with pytest.raises(RuntimeError, match="HTTP 500"):
            call()

    assert [path for path, _ in adapter._http.posts] == [
        PATH_CAPTURE_START,
        PATH_CAPTURE_END,
        PATH_CAPTURE_CANCEL,
        PATH_CAPTURE_SYNC,
    ]


# ---------------------------------------------------------------------------
# configure（RobotAdapter 基类能力）：启用臂 / 相机（home 由类常量 HOME 按空间定义）—— 通用、无实机
# ---------------------------------------------------------------------------


def test_configure_default_enables_all_arms():
    """缺省（不配置）：启用全部臂，action_dims = {joint:12, gripper:2}，动作直发。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    assert adapter.enabled_arms == ["left", "right"]
    assert adapter.action_dim == 14
    assert adapter.action_dims == {"joint": 12, "gripper": 2}
    assert adapter.capabilities.action_dim == 14


def test_configure_right_arm_changes_dim_and_expands():
    """只启用右臂：关节维度 6；execute 6 维动作展开回 12 维，左臂 home 填充。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])
    assert adapter.enabled_arms == ["right"]
    assert adapter.action_dim == 7
    assert adapter.action_dims == {"joint": 6, "gripper": 1}
    assert adapter.capabilities.action_dim == 7

    adapter.execute(np.arange(6, dtype=np.float64), layout="joint")
    expected = [0.0] * 6 + list(np.arange(6, dtype=np.float64))  # 左臂 home（0），右臂动作
    assert adapter.executed == [expected]
    assert adapter._http.posts == [
        (PATH_EXECUTE, {FIELD_ACTION: expected, FIELD_LAYOUT: "joint", FIELD_ARMS: ["left", "right"]})
    ]
    # 维度校验：6 维之外拒绝（不发送）
    with pytest.raises(ValueError, match="execute joint action dim"):
        adapter.execute([0.0] * 12, layout="joint")
    assert len(adapter._http.posts) == 1


def test_configure_right_arm_expands_default_combined_layout_with_segment_homes():
    """缺省 joint+gripper 布局按段回填未启用臂的 home，不打乱每臂块内段序。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])
    action = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]

    adapter.execute(action)

    expected = [0.0] * 6 + [1.0] + action
    assert adapter.executed == [expected]
    assert adapter._http.posts == [
        (PATH_EXECUTE, {FIELD_ACTION: expected, FIELD_LAYOUT: "joint+gripper", FIELD_ARMS: ["left", "right"]})
    ]


def test_configure_left_arm_expands_with_home():
    """只启用左臂：动作放 [0:6]，右臂用类常量 HOME['joint'] 填充。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["left"])
    adapter.execute(np.ones(6), layout="joint")
    # TestRobotAdapter 缺省 HOME["joint"] = 全 0
    assert adapter.executed == [[1.0] * 6 + [0.0] * 6]


def test_configure_both_arms_keeps_full_dim_passthrough():
    """全臂启用：动作直发（home 不影响全启用）。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["left", "right"])
    assert adapter.action_dim == 14
    adapter.execute(np.arange(12, dtype=np.float64), layout="joint")
    assert adapter.executed == [list(np.arange(12, dtype=np.float64))]


def test_gripper_space_expands_with_gripper_home():
    """夹爪空间同样按臂裁剪：未启用臂用**同空间** home（张开）填充，不拿关节值充数。"""
    adapter = _exec_adapter()
    adapter.configure(enabled_arms=["right"])
    assert adapter.action_dim_for("gripper") == 1
    adapter.execute(np.array([0.3]), layout="gripper")
    assert adapter.executed == [[1.0, 0.3]]  # 左臂 home = 1（张开），右臂动作


def test_configure_cameras_subset():
    """只启用部分相机：capabilities / observe 只暴露启用相机。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    adapter.configure(enabled_cameras=["cam_head", "cam_right_wrist"])
    assert adapter.images == ["cam_head", "cam_right_wrist"]
    assert adapter.capabilities.image_names == ["cam_head", "cam_right_wrist"]


def test_fake_adapter_matches_configure_and_action_signatures():
    adapter = FakeRobotAdapter()
    adapter.configure(enabled_cameras=["cam_head"])

    assert adapter.images == ["cam_head"]
    assert adapter.capabilities.image_names == ["cam_head"]
    adapter.execute([0.0] * 12, layout="joint", arms=None)
    assert adapter.rollout([0.0] * 12, layout="joint", arms=None) is True


def test_configure_validation_errors_atomic():
    """非法配置（未知臂 / 空臂 / 未知相机）：ValueError 且不改状态。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    with pytest.raises(ValueError, match="unknown arm"):
        adapter.configure(enabled_arms=["both"])
    with pytest.raises(ValueError, match="empty"):
        adapter.configure(enabled_arms=[])
    with pytest.raises(ValueError, match="unknown camera"):
        adapter.configure(enabled_cameras=["cam_nope"])
    # 状态未被污染：仍为缺省双臂
    assert adapter.action_dim == 14
    assert adapter.enabled_arms == ["left", "right"]


def test_legacy_adapter_dimension_declaration_has_migration_error():
    """旧 int 声明应给出可操作的迁移错误，而不是泄漏 ``dict.get`` 异常。"""

    class LegacyAdapter(test_adapter_mod.TestRobotAdapter):
        ACTION_DIM_PER_ARM = 7

    with pytest.raises(TypeError, match=r"migrate legacy .*HOME_QPOS.*DEFAULT_LAYOUT.*joint\+gripper"):
        LegacyAdapter()


def test_action_declarations_accept_action_space_enum_keys():
    """维度与 HOME 都允许公开的 str 枚举键；HOME 再归一化为协议字符串。"""

    class EnumDeclarationsAdapter(test_adapter_mod.TestRobotAdapter):
        ACTION_DIM_PER_ARM = {
            ActionSpace.JOINT: 6,
            ActionSpace.GRIPPER: 1,
        }
        HOME = {
            ActionSpace.JOINT: [0.0] * 12,
            ActionSpace.GRIPPER: [1.0] * 2,
        }

    adapter = EnumDeclarationsAdapter()

    assert adapter.action_dims == {"joint": 12, "gripper": 2}
    assert adapter.action_dim == 14
    assert set(adapter._home) == {"joint", "gripper"}
    np.testing.assert_array_equal(adapter._home["joint"], np.zeros(12))
    np.testing.assert_array_equal(adapter._home["gripper"], np.ones(2))


def test_configure_preserves_physical_arm_order():
    """enabled_arms 顺序无关：归一化为物理顺序（left → right）。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    adapter.configure(enabled_arms=["right", "left"])
    assert adapter.enabled_arms == ["left", "right"]
    assert adapter.action_dim == 14


def test_arm_names_preserve_declared_case_across_config_and_dispatch():
    """臂名以 adapter 广播值为权威：配置与下发只 trim，不擅自 lower。"""

    class MixedCaseAdapter(test_adapter_mod.TestRobotAdapter):
        ARM_NAMES = ("Left", "Right")
        DEFAULT_ENABLED_ARMS = ARM_NAMES

    adapter = MixedCaseAdapter()
    adapter.configure(enabled_arms=[" Right "])
    values, arms = adapter._expand_layout([0.0] * 7, "rollout", layout="joint+gripper", arms=[" Right "])

    assert adapter.enabled_arms == ["Right"]
    assert arms == ["Right"]
    assert values.shape == (7,)
    with pytest.raises(ValueError, match="nonempty unique subset"):
        adapter._expand_layout([0.0] * 7, "rollout", layout="joint+gripper", arms=["right"])


def test_select_arm_segments_picks_enabled_arm_dims():
    """基类 _select_arm_segments：按启用臂物理顺序挑选 / 拼接等长分段（三空间共用）。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    qpos = np.arange(12, dtype=np.float32)
    assert np.array_equal(adapter._select_arm_segments(qpos, 6), qpos)  # 全臂 → 原样
    adapter.configure(enabled_arms=["right"])
    assert np.array_equal(adapter._select_arm_segments(qpos, 6), qpos[6:12])
    adapter.configure(enabled_arms=["left"])
    assert np.array_equal(adapter._select_arm_segments(qpos, 6), qpos[0:6])


def test_expand_layout_uses_home_for_disabled_arm():
    """基类 ``_expand_layout``：未启用臂用类常量 HOME[段] 填充（同段 HOME）。"""
    adapter = test_adapter_mod.TestRobotAdapter()
    adapter.configure(enabled_arms=["right"])
    full, arms = adapter._expand_layout(np.ones(6), "rollout", layout="joint")
    # TestRobotAdapter 缺省 HOME["joint"] = 全 0；缺省作用域 = 运行时启用的臂 → 展开回全臂
    assert arms == ["left", "right"]
    assert np.array_equal(full, np.array([0.0] * 6 + [1.0] * 6))


def test_adapter_advertises_every_accepted_segment_order():
    adapter = test_adapter_mod.TestRobotAdapter()

    layouts = adapter.action_layouts()
    assert layouts["joint+gripper"] == (("joint", 6), ("gripper", 1))
    assert layouts["gripper+joint"] == (("gripper", 1), ("joint", 6))
    assert adapter.parse_layout("gripper+joint") == layouts["gripper+joint"]


def test_empty_layout_is_rejected_instead_of_falling_back_to_default():
    """显式空字符串是无效 wire 值；只有省略 layout（None）才能使用兼容缺省布局。"""
    adapter = test_adapter_mod.TestRobotAdapter()

    with pytest.raises(ValueError, match="invalid layout"):
        adapter.parse_layout("")
    with pytest.raises(ValueError, match="invalid layout"):
        adapter.parse_layout("   ")


@pytest.mark.parametrize(
    ("layout", "reason"),
    [("joint+joint", "duplicate segment"), ("joint+pose", "at most one value segment")],
)
def test_layout_rejects_duplicate_and_multiple_value_segments(layout, reason):
    adapter = DualPiperAdapter()

    with pytest.raises(ValueError, match=reason):
        adapter.parse_layout(layout)


def test_fake_robot_reports_default_layout_dimension():
    """兼容字段 action_dim 必须对应缺省 joint+gripper，而不是单独 joint 段。"""
    adapter = FakeRobotAdapter()

    assert adapter.DEFAULT_LAYOUT == "joint+gripper"
    assert adapter.HAS_POSE_TARGET is True
    assert adapter.capabilities.action_dim == 14
    assert adapter.capabilities.pose_dim == 12
    assert KEY_POSE_TARGET in adapter.capabilities.observation_keys


def test_fake_robot_capture_status_exposes_configurable_recorder_diagnostics():
    adapter = FakeRobotAdapter()
    adapter.capture_recording = {"phase": "recording", "dropped": {"image:head": 1}}

    status = adapter.capture_status()

    assert status.recording == {"phase": "recording", "dropped": {"image:head": 1}}


@pytest.mark.parametrize("recording", [None, [], "invalid", 1])
def test_http_capture_status_normalizes_missing_or_invalid_recording(recording):
    class _CaptureStatusHttp:
        @staticmethod
        def get(url):
            assert url == PATH_CAPTURE_STATUS
            body = {
                FIELD_RUNNING: True,
                FIELD_META: {"operator": "tester"},
                FIELD_DATA_DIR: "/data/captures",
                FIELD_HEAD_SKIP: {"skipped": 3},
            }
            if recording is not None:
                body[FIELD_RECORDING] = recording
            return SimpleNamespace(status_code=200, json=lambda: body, raise_for_status=lambda: None)

    adapter = test_adapter_mod.TestRobotAdapter()
    adapter._http = _CaptureStatusHttp()

    status = adapter.capture_status()

    assert status is not None
    assert status.running is True
    assert status.meta == {"operator": "tester"}
    assert status.data_dir == "/data/captures"
    assert status.head_skip == {"skipped": 3}
    assert status.recording == {}


# ---- node：_probe_adapter 应用运行时 adapter 配置（命令 / 前端设置，非 edge.yml）----


def test_node_probe_applies_adapter_config(monkeypatch):
    from motrix_edge.node import EdgeNode

    inner = test_adapter_mod.TestRobotAdapter(name="Test Robot")

    def fake_discover(host, port, required_capability=None):
        return inner

    monkeypatch.setattr("motrix_edge.adapter.discover_adapter", fake_discover)
    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    # 运行时配置（adapter config set / 前端 POST /v1/adapters/config），不读 edge.yml
    assert node.apply_adapter_config({"enabled_arms": ["right"]})
    node._last_probe = 0.0
    node._probe_adapter()
    assert node.adapter is inner  # 复用同一进程 / 同一 adapter，不新建
    assert inner.action_dim == 7
    assert inner.enabled_arms == ["right"]


def test_node_probe_invalid_config_does_not_bind(monkeypatch):
    from motrix_edge.node import EdgeNode

    inner = test_adapter_mod.TestRobotAdapter(name="Test Robot")

    def fake_discover(host, port, required_capability=None):
        return inner

    monkeypatch.setattr("motrix_edge.adapter.discover_adapter", fake_discover)
    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    # 防御：绕过入口（apply_adapter_config 已静态校验）直接写坏内存态 → discover 绑定时
    # configure 校验失败 → 不绑定
    node.adapter_config = {"enabled_arms": ["both"]}
    node._last_probe = 0.0
    node._probe_adapter()
    assert node.adapter is None  # 配置非法：不绑定，等待重试
    # 身份与实例同生命周期：不留陈旧机型（否则 adapter_ref 会报出已释放的 adapter）
    assert node.adapter_ref == {"name": None, "type": None}


def test_node_rejects_invalid_config_before_binding():
    """未绑定 adapter 时也按**类常量**静态校验：非法配置停在 set 时刻，不进状态。"""
    from motrix_edge.node import EdgeNode

    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    assert node.adapter is None
    assert not node.apply_adapter_config({"enabled_arms": ["both"]})  # 未知臂
    assert not node.apply_adapter_config({"enabled_cameras": ["cam_nope"]})  # 未知相机
    assert node.adapter_config == {}  # 非法配置不更新状态
    assert node.apply_adapter_config({"enabled_arms": ["right"]})  # 合法 → 通过
    assert node.adapter_config == {"enabled_arms": ["right"]}


def test_adapter_config_command_query_and_set():
    """adapter config / adapter config set <json>：查询与设置运行时 adapter 配置。"""
    from motrix_edge.command import build_command_registry
    from motrix_edge.node import EdgeNode

    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    registry = build_command_registry()

    # 查询（初始为空）
    replies = []
    cmd = registry.parse_argv(["adapter", "config"])
    cmd.reply_to = replies.append
    node._dispatch(cmd)
    assert replies[0].status == "ok"
    assert replies[0].data == {}
    assert node.adapter_config == {}

    # 设置（无 adapter 绑定：仅存状态）
    replies2 = []
    cmd2 = registry.parse_argv(["adapter", "config", "set", '{"enabled_arms": ["right"]}'])
    cmd2.reply_to = replies2.append
    node._dispatch(cmd2)
    assert replies2[0].status == "ok"
    assert replies2[0].data["enabled_arms"] == ["right"]
    assert node.adapter_config["enabled_arms"] == ["right"]

    # 非法 JSON → rejected（400）
    replies3 = []
    cmd3 = registry.parse_argv(["adapter", "config", "set", "not-json"])
    cmd3.reply_to = replies3.append
    node._dispatch(cmd3)
    assert replies3[0].status == "rejected"
    assert replies3[0].code == ErrorCode.INVALID_ARGUMENT
    # 状态未被污染
    assert node.adapter_config["enabled_arms"] == ["right"]


def test_adapter_config_current_reports_effective():
    """adapter config current：返回当前绑定 adapter 实际生效能力。"""
    from motrix_edge.command import build_command_registry
    from motrix_edge.node import EdgeNode

    inner = test_adapter_mod.TestRobotAdapter(name="Test Robot")
    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    node.adapter = inner
    node.adapter_name = "Test Robot"
    node.adapter_type = "test_robot"
    inner.configure(enabled_arms=["right"], enabled_cameras=["cam_head"])

    registry = build_command_registry()
    replies = []
    cmd = registry.parse_argv(["adapter", "config", "current"])
    cmd.reply_to = replies.append
    node._dispatch(cmd)

    assert replies[0].status == "ok"
    data = replies[0].data
    assert data["adapter"] == {"name": "Test Robot", "type": "test_robot"}
    # 能力启用字典（configure 应用后）：只启用 right 臂 + cam_head 相机
    assert data["enabled"]["arms"].get("right") is True
    assert data["enabled"]["arms"].get("left") is False
    assert data["enabled"]["cameras"].get("cam_head") is True
    assert data["action_dim"] == 7
    assert data["action_dims"] == {"joint": 6, "gripper": 1}
    assert data["pose_frame"] == "fk"
    assert "endpoints" not in data
    assert data["home"] == {"joint": [0.0] * 12, "gripper": [1.0] * 2}  # 类常量 HOME（全臂）


def test_adapter_config_current_without_adapter_is_rejected():
    """adapter config current：未绑定 adapter → rejected（无机型信息，不猜默认）。"""
    from motrix_edge.command import build_command_registry
    from motrix_edge.node import EdgeNode

    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    registry = build_command_registry()
    replies = []
    cmd = registry.parse_argv(["adapter", "config", "current"])
    cmd.reply_to = replies.append
    node._dispatch(cmd)
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.CONFLICT
    assert "not bound" in replies[0].error


# ---- resolve_discover_target（探测目标的唯一推导点）--------------------------------


def test_resolve_discover_target_defaults_and_overrides():
    """缺省 / 空值回落 ``DEFAULT_DISCOVER_*``；配置值生效（含字符串端口）。"""
    assert resolve_discover_target(None) == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)
    assert resolve_discover_target({}) == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)
    assert resolve_discover_target({"adapter": {}}) == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)
    assert resolve_discover_target({"adapter": ""}) == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)  # 空段同 null
    assert resolve_discover_target({"adapter": {"host": "", "port": ""}}) == (
        DEFAULT_DISCOVER_HOST,
        DEFAULT_DISCOVER_PORT,
    )
    assert resolve_discover_target({"adapter": {"host": "10.0.0.5", "port": "9000"}}) == ("10.0.0.5", 9000)
    assert resolve_discover_target({"adapter": {"port": 65535}}) == (DEFAULT_DISCOVER_HOST, 65535)  # 上界合法


def test_resolve_discover_target_rejects_port_zero():
    """``port: 0`` 不是「内核分配」：这是 HTTP 客户端的目标端口，0 只会连 TCP 0。"""
    with pytest.raises(ValueError, match=r"1\.\.65535"):
        resolve_discover_target({"adapter": {"port": 0}})


@pytest.mark.parametrize("bad_port", ["abc", "8090.9", 8090.9, True, 0, -1, 70000])
def test_resolve_discover_target_rejects_invalid_port(bad_port):
    """浮点 / 布尔 / 越界 / 非数字都不静默截断：``ValueError`` 且消息点名配置键（启动期干净退出）。

    回归：``int(raw_port)`` 会把 ``8090.9`` 截成 ``8090``、把 ``True`` 当 ``1``，让错误配置悄悄
    指向另一个探测目标。
    """
    with pytest.raises(ValueError, match="adapter.port"):
        resolve_discover_target({"adapter": {"port": bad_port}})


# ---- resolve_discover_host（端口非法时回退只丢端口，host 单点推导）----------------


def test_resolve_discover_host_defaults_and_overrides():
    """``adapter.host`` 缺省 / 空串回落常量；配置值原样返回（与端口校验解耦）。"""
    assert resolve_discover_host(None) == DEFAULT_DISCOVER_HOST
    assert resolve_discover_host({"adapter": {"host": ""}}) == DEFAULT_DISCOVER_HOST
    assert resolve_discover_host({"adapter": {"host": "10.0.0.5", "port": "abc"}}) == "10.0.0.5"


def test_discover_adapter_brackets_ipv6_host(monkeypatch):
    """IPv6 host → 实际请求的 base_url 也必须是 ``http://[::1]:port``（与概览展示同一推导点）。"""
    seen = {}
    _patch_discover_client(monkeypatch, payload={"status": "accepted", "robot": _ROBOT_DICT}, seen=seen)

    discover_adapter(host="::1", port=8090)

    assert seen["base_url"] == "http://[::1]:8090"


@pytest.mark.parametrize("bad_host", [0, False, 8080])
def test_resolve_discover_host_rejects_non_string_host(bad_host):
    """``adapter.host: 0 / false`` 不是「未配置」：抛错，不静默探测 127.0.0.1。"""
    with pytest.raises(ValueError, match=r"adapter\.host"):
        resolve_discover_host({"adapter": {"host": bad_host}})


@pytest.mark.parametrize("bad_section", [False, 0, []])
def test_resolve_discover_target_rejects_non_mapping_adapter_section(bad_section):
    with pytest.raises(ValueError, match="adapter 必须是映射"):
        resolve_discover_target({"adapter": bad_section})


def test_resolve_discover_target_rejects_non_mapping_config():
    """配置根部不是映射（编程错误 / 传错参数）→ ``ValueError``，而不是 AttributeError traceback。"""
    with pytest.raises(ValueError, match="config 必须是映射"):
        resolve_discover_target(["not", "a", "dict"])
