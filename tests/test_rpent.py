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

"""server/rpent —— RPent 兼容 RPC 面（``POST /call``）：信封 / numpy 编解码 / ``env.*`` 转发。

设计见 wiki/design/motrix_edge_rpent_bridge.md。测试不依赖硬件与网络：fake adapter 记录
``rollout`` 调用，观测帧直接构造（含真实 JPEG 编解码，覆盖颜色通道回归）。
"""

import threading

import cv2
import httpx
import numpy as np
import pytest
from fastapi.testclient import TestClient

from motrix_edge.adapter.base import (
    CAMERA_PREFIX,
    KEY_ACTION,
    KEY_JOINT_TARGET,
    KEY_POSE,
    KEY_POSE_TARGET,
    KEY_QPOS,
    ActionSpace,
    HealthStatus,
    RobotAdapter,
    RobotCapabilities,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.frame import FrameManager
from motrix_edge.geometry import IDENTITY, EgoAxes, FrameSet
from motrix_edge.lease import BEIJING_TZ, Lease, LeaseManager, LeaseState
from motrix_edge.node import NodeState
from motrix_edge.server import create_app
from motrix_edge.server.depth import DepthError
from motrix_edge.server.rpent import (
    LAYOUT_RPENT_DUAL_FRANKA,
    RpentError,
    RpentService,
    from_wire,
    matrix_to_quat,
    matrix_to_rot6d,
    matrix_to_rpy,
    resolve_layout,
    rot6d_to_matrix,
    rpent_gripper_to_edge,
    rpy_to_matrix,
    to_wire,
)

BASE_CFG = {
    "identity": {"edge_id": "edge-test-001", "edge_name": "edge-test", "edge_version": "0.1.0"},
    "adapter": {"host": "127.0.0.1", "port": 8090},
    "server": {"host": "0.0.0.0", "port": 8000, "rpent": {"step_hz": 1000}},
}


# ---------------------------------------------------------------------------
# 假件：adapter（记录 rollout）/ node / 观测缓存 / 命令服务
# ---------------------------------------------------------------------------


class FakeAdapter(RobotAdapter):
    """双 6 维臂 + 每臂 1 夹爪（四个动作空间）+ 观测；记录 rollout 调用。

    RPent 眼里的「每臂 7 维 = 值（joint / pose 各 6）+ 夹爪」：**joint 状态向量本身就是这个
    布局**（状态向量 = 每臂「值 + 夹爪」，见 ``make_obs``）；**pose 键是每臂 6 维、不含夹爪**，
    夹爪槽由桥接层从状态向量补上。故本假件按**真实契约**声明：值维度按空间给
    （``ACTION_DIM_PER_ARM``），夹爪另占一个动作空间。

    ``pose_target`` = 机器人自己持有的**目标位姿**（每臂 6 维，与 ``observations/pose`` 同一布局）：
    收到 ``pose_delta`` 时叠加在它上面（模拟真机器人——基准是目标不是实测），并通过
    ``observation_frame()`` 随观测发布。
    """

    ADAPTER_TYPE = "test_robot"
    ACTION_DIM_PER_ARM = {
        ActionSpace.JOINT.value: 6,
        ActionSpace.JOINT_DELTA.value: 6,
        ActionSpace.POSE.value: 6,
        ActionSpace.POSE_DELTA.value: 6,
        ActionSpace.GRIPPER.value: 1,
    }
    HOME = {ActionSpace.JOINT.value: [0.0] * 12, ActionSpace.GRIPPER.value: [1.0] * 2}
    POSE_FRAME = "fk"  # 位姿坐标系（仿 test robot：由同一拍 qpos 派生）
    ACTION_SPACES = (
        ActionSpace.JOINT,
        ActionSpace.JOINT_DELTA,
        ActionSpace.POSE,
        ActionSpace.POSE_DELTA,
        ActionSpace.GRIPPER,
    )
    ARM_NAMES = ("left", "right")
    IMAGES = {"cam_head": (640, 480)}

    def __init__(self, *, pose: bool = True, track: bool = False, track_step: float = 0.05):
        if not pose:  # 机器人不提供位姿：不声明位姿空间（观测里也没有 observations/pose）
            self.ACTION_DIM_PER_ARM = {
                key: value
                for key, value in self.ACTION_DIM_PER_ARM.items()
                if key not in (ActionSpace.POSE.value, ActionSpace.POSE_DELTA.value)
            }
            self.ACTION_SPACES = (ActionSpace.JOINT, ActionSpace.GRIPPER)
            self.pose_target = None
        else:
            # 目标位姿与实测位姿**同一布局**（每臂 6 维 xyz+rpy 的扁平向量，见 observations/pose）
            self.pose_target = np.asarray(default_pose(), dtype=np.float32).copy()
        super().__init__(name="Test Robot")
        self.images = ["cam_head"]
        # 统一坐标系外参（与 ``HttpShmAdapter.frame_set`` 同一契约：是**方法**，不是属性——
        # 旧假件写成属性，于是 ``getattr(adapter, "frame_set")`` 拿不到 FrameSet 的 bug 藏住了）。
        # 测试里用 ``_frame_set`` 注入；未标定 → ``None``。
        self._frame_set: FrameSet | None = None
        # TCP 偏移（法兰系，米，逐臂）：镜像 adapter 的 ``tcp_offset_by_arm()``；空 = 非 TCP 位姿系
        self.tcp_offsets: dict[str, np.ndarray] = {}
        self.rollout_calls: list[tuple[np.ndarray, str]] = []
        self.group_calls: list[list[dict]] = []
        self.reset_calls = 0
        self.refuse = False
        # 机器人状态（观测帧从它渲染）：实测关节 / 实测位姿 / 夹爪 + 目标位姿
        self.qpos = default_qpos()
        self.pose = default_pose()
        self.gripper = default_gripper()
        # ``track=True``：每出一帧实测位姿朝目标挪一步（模拟限速跟踪，能判到位）；
        # 缺省不动 = 走不到位（用于超时 / 停滞用例）
        self.track = track
        self.track_step = float(track_step)
        # ``apply_delta=False``：模拟机器人收到增量但目标没动（命令被丢弃）——用于 not_applied 用例
        self.apply_delta = True
        # ``target_shift``：模拟「同拍有第三方也改了目标」（遥操作接管 / CLI 直控）——用于 base_changed 用例
        self.target_shift: np.ndarray | None = None

    def frame_set(self) -> FrameSet | None:
        """与真实适配器（``HttpShmAdapter``）**同形：方法是方法，不是属性**。

        旧假件把 ``frame_set`` 写成属性，于是 ``getattr(adapter, "frame_set")`` 拿到的是
        ``FrameSet`` 而不是绑定方法——测试全绿，生产里的 ``look_at`` 却炸在
        ``'function' object has no attribute 'world_from_base'``。注入用 ``_frame_set``。
        """
        return self._frame_set

    def observation_frame(self) -> dict:
        """当前机器人状态 → 观测帧（含 ``observations/pose_target``，与实测位姿同一拍）。"""
        if self.track and self.pose_target is not None:
            self._track_target()
        frame = make_obs(qpos=self.qpos, pose=self.pose, gripper=self.gripper)
        # 契约：``action``（目标向量）**常驻**——无指令时回退状态（这里是假机器人，从未收到过指令）
        frame[KEY_ACTION] = rpent_state(self.qpos, self.gripper)
        frame[KEY_JOINT_TARGET] = rpent_state(self.qpos, self.gripper)
        if self.pose_target is not None:
            frame[KEY_POSE_TARGET] = np.asarray(self.pose_target, dtype=np.float32).copy()
        return frame

    def _track_target(self) -> None:
        """限速跟踪：实测位姿每拍朝目标移一步（关节速度限幅的位姿等效）。"""
        current = np.asarray(self.pose, dtype=np.float64).reshape(-1).copy()
        target = np.asarray(self.pose_target, dtype=np.float64).reshape(-1)
        for index in range(len(self.ARM_NAMES)):
            start = index * self.ACTION_DIM_PER_ARM[ActionSpace.POSE.value]
            delta = target[start : start + 6] - current[start : start + 6]
            current[start : start + 6] += np.clip(delta, -self.track_step, self.track_step)
        self.pose = current.astype(np.float32)

    @property
    def capabilities(self) -> RobotCapabilities:
        keys = [KEY_QPOS, KEY_ACTION]
        keys.append(KEY_JOINT_TARGET)
        if self.effective_pose_dim_per_arm() > 0:
            keys.append(KEY_POSE)
            keys.append(KEY_POSE_TARGET)
        return RobotCapabilities(
            action_dim=self.action_dim,
            action_dims=dict(self.action_dims),
            action_spaces=[space.value for space in self.ACTION_SPACES],
            observation_keys=keys,
            capabilities={},
        )

    def observe(self) -> dict | None:
        return None

    def health(self) -> HealthStatus:
        return HealthStatus(ok=True)

    def execute(self, action) -> None:
        pass

    def rollout(self, action, layout=None, arms=None) -> bool:
        """镜像真实现：``layout`` 声明每臂块内的段序列（**一条命令**、逐臂块解析、同一拍落地）。"""
        layout = str(layout or ActionSpace.JOINT.value)
        vector = np.asarray(action, dtype=np.float32).reshape(-1)
        parts = [self.normalize_action_space(part) for part in layout.split("+")]
        expected = sum(self.action_dim_for(space) for space in parts)
        if arms is not None:
            expected = expected // len(self.ARM_NAMES) * len(arms)
        if vector.size != expected:  # 镜像真实现：维度不符 → 拒绝（不静默补齐）
            raise ValueError(f"rollout {layout} action dim {vector.size} != {expected}")
        if parts == [ActionSpace.POSE_DELTA] and not self.refuse and self.apply_delta:
            self._apply_pose_delta(vector)  # 机器人侧行为：增量叠在自己的目标上（不是实测）
        self.rollout_calls.append((vector.copy(), layout))
        # True = 控制线程已应用；False = 遥操作拒拍 / 命令被丢弃（同步运行时不接受即失败）
        return not self.refuse and self.apply_delta

    def rollout_actions(self, actions) -> bool:
        """记录一次原子动作组下发，保留真实 adapter 的校验与拒绝语义。"""
        normalized = self._normalize_action_group(actions, "rollout")
        if self.refuse or not self.apply_delta:
            return False
        self.group_calls.append(normalized)
        layouts = {item["layout"] for item in normalized}
        if len(layouts) == 1:
            layout = next(iter(layouts))
            self.last_arms = [item["executor"].removeprefix("arm/") for item in normalized]
            flat = np.concatenate([np.asarray(item["values"], dtype=np.float32) for item in normalized])
            self.rollout_calls.append((flat, layout))
        if self.pose_target is not None:
            pose_delta = np.zeros(len(self.ARM_NAMES) * 6, dtype=np.float32)
            for item in normalized:
                if item["layout"] == "pose_delta":
                    start = self.ARM_NAMES.index(item["executor"].removeprefix("arm/")) * 6
                    pose_delta[start : start + 6] = item["values"]
            if np.any(pose_delta) and self.apply_delta:
                self._apply_pose_delta(pose_delta)
        return True

    def _apply_pose_delta(self, values: np.ndarray) -> None:
        """增量叠加在**自己的目标位姿**上（每臂 chart 相加；基准是目标，不是实测）。"""
        if self.pose_target is None:
            return
        per_arm = self.ACTION_DIM_PER_ARM[ActionSpace.POSE.value]
        target = np.array(self.pose_target, dtype=np.float32)
        for index in range(len(self.ARM_NAMES)):
            start = index * per_arm
            target[start : start + per_arm] += values[start : start + per_arm]
        if self.target_shift is not None:  # 并发改动：基准已不是我们快照到的那个
            target = target + np.asarray(self.target_shift, dtype=np.float32)
        self.pose_target = target

    def reset(self) -> None:
        """程序复位：真机把目标/反馈拉回 HOME；替身同步改状态，便于判到位。"""
        self.reset_calls += 1
        joint = (
            self.reset_joint
            if getattr(self, "reset_joint", None) is not None
            else self.HOME.get(ActionSpace.JOINT.value)
        )
        if joint is not None:
            self.qpos = np.asarray(joint, dtype=np.float32)
        if (gripper := self.HOME.get(ActionSpace.GRIPPER.value)) is not None:
            self.gripper = np.asarray(gripper, dtype=np.float32)

    def tcp_offset_by_arm(self) -> dict[str, np.ndarray]:
        """TCP 偏移（镜像适配器契约）：本替身默认未开启 ``robot.tcp`` → 空 dict。"""
        return dict(self.tcp_offsets)

    def safe_stop(self) -> None:
        pass


class FakeFrameManager:
    """观测缓存假件：直接给一帧，或**从假机器人状态渲染**（服务只调 ``latest()`` /
    读 ``image_size``）。

    ``obs`` 给定 → 固定帧（帧序列由测试自己排）；给 ``adapter`` → 每拍按适配器当前状态出帧
    （把 ``pose_delta`` 的落点反映到 ``observations/pose_target`` 上，模拟真机器人）。
    """

    image_size = (320, 240)

    def __init__(self, obs: dict | None = None, adapter: "FakeAdapter | None" = None):
        self._obs = dict(obs or {})
        self._adapter = adapter
        self._revision = 1

    def latest(self) -> dict | None:
        if self._adapter is not None:
            return self._adapter.observation_frame()
        return self._obs

    def latest_versioned(self) -> tuple[int, dict | None]:
        return self._revision, self.latest()

    def wait_for_update(self, after_revision: int, timeout: float | None = None) -> tuple[int, dict | None]:
        self._revision = max(self._revision, after_revision) + 1
        return self._revision, self.latest()


class FakeNode:
    def __init__(self, adapter: FakeAdapter, obs: dict | None = None):
        self.adapter = adapter
        adapter.test_node = self
        self.adapter_name = "Test Robot"
        self.adapter_type = "test_robot"
        # 不给 obs → 帧从适配器状态渲染（默认：与 make_obs(default_qpos/pose/gripper) 同值）
        self.frame_manager = FakeFrameManager(obs, adapter if obs is None else None)
        self.state = NodeState.READY
        self.session = None
        self.adapter_health = type("Health", (), {"control_hz": 1000.0})()


class StubCommands:
    """命令服务假件：记录转发的 capability / 租约，回执可配（含 rejected）。"""

    def __init__(self, *, status: str = "ok", error: str | None = None):
        self.status = status
        self.error = error
        self.calls: list[dict] = []

    def execute(self, command_id, lease_id=None, capability=None, params=None, source=None):
        self.calls.append(
            {
                "command_id": command_id,
                "lease_id": lease_id,
                "capability": capability,
                "params": params,
                "source": source,
            }
        )
        return {"status": self.status, "executed": capability, "error": self.error, "data": {"state": "ready"}}


# ---------------------------------------------------------------------------
# 夹具 / 助手
# ---------------------------------------------------------------------------


def jpeg(rgb: np.ndarray) -> bytes:
    """RGB ndarray → JPEG bytes（与 adapter 出图同路径：RGB → BGR → imencode）。"""
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert ok
    return buf.tobytes()


def make_obs(
    *, qpos=None, pose=None, gripper=None, action=None, joint_target=None, pose_target=None, cameras=("cam_head",)
) -> dict:
    """观测帧（新契约）：``observations/qpos`` = **状态向量**（每臂「值 + 夹爪」）、``action`` 同维同布局。

    ``qpos`` / ``action`` 参数仍收**值段**（关节角 / 关节目标，每臂 6），与本文件其它助手
    （``default_qpos`` / ``rpent_state``）口径一致；这里按每臂交错拼成状态 / 目标向量（夹爪取
    ``gripper``，缺省 ``default_gripper()``）。
    """
    values = default_gripper() if gripper is None else np.asarray(gripper, dtype=np.float32)
    obs: dict = {}
    if qpos is not None:
        obs[KEY_QPOS] = rpent_state(qpos, values)
    if pose is not None:
        obs[KEY_POSE] = np.asarray(pose, dtype=np.float32)
    # ``action`` = **目标向量**（每臂「关节目标 + 夹爪目标」= 底层实际控制量）；不指定就等价于
    # 「没下发过指令」（机器人侧回退状态）
    if action is not None:
        obs[KEY_ACTION] = rpent_state(action, values)
    if joint_target is not None or action is not None:
        obs[KEY_JOINT_TARGET] = rpent_state(action if joint_target is None else joint_target, values)
    # ``pose_target`` = **目标位姿**（每臂 ``xyz + rpy`` 6 维，**不含夹爪**——与 ``observations/pose``
    # 同一布局）；不指定则视为「机器人不发布该键」
    if pose_target is not None:
        obs[KEY_POSE_TARGET] = np.asarray(pose_target, dtype=np.float32)
    for index, name in enumerate(cameras):
        rgb = np.zeros((4, 5, 3), dtype=np.uint8)
        rgb[..., 0] = 200 + index  # 红：彩色通道若被反转，断言会失败
        obs[f"{CAMERA_PREFIX}{name}"] = jpeg(rgb)
    return obs


def default_qpos() -> np.ndarray:
    """观测里的关节角（joint 空间：每臂 6 × 2 臂 = 12）。"""
    return np.arange(12, dtype=np.float32)


def joints_of(action) -> np.ndarray:
    """从「每臂 关节 6 + 夹爪 1」的下发动作里取出关节段（两臂 → 去掉第 7 / 14 位）。"""
    return np.delete(np.asarray(action, dtype=np.float32), [6, 13])


def grippers_of(action) -> np.ndarray:
    """从「每臂 关节 6 + 夹爪 1」的下发动作里取出夹爪段（每臂块末位）。"""
    return np.asarray(action, dtype=np.float32)[6::7]


def default_gripper() -> np.ndarray:
    """观测里的夹爪（每臂 1，归一化 [0, 1]）——状态向量每臂块的末位（与值段同一条向量）。"""
    return np.asarray([0.25, 0.75], dtype=np.float32)


def rpent_state(joints=None, gripper=None) -> np.ndarray:
    """关节角 + 夹爪 → RPent 布局（每臂「值 6 + 夹爪 1」= 14）——观测 / 目标的期望值。"""
    joints = default_qpos() if joints is None else np.asarray(joints, dtype=np.float32).reshape(-1)
    values = default_gripper() if gripper is None else np.asarray(gripper, dtype=np.float32).reshape(-1)
    return np.concatenate([joints[:6], values[:1], joints[6:12], values[1:2]]).astype(np.float32)


def rpent_pose_target(pose) -> np.ndarray:
    """扁平位姿（每臂 ``xyz + rpy``）→ RPent 布局的位姿目标（每臂 ``位姿 6 + 夹爪 1``）。"""
    flat = np.asarray(pose, dtype=np.float32).reshape(-1)
    values = default_gripper()
    return np.concatenate([flat[:6], values[:1], flat[6:12], values[1:2]]).astype(np.float32)


def default_pose() -> np.ndarray:
    return np.asarray([0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0], dtype=np.float32)


def install_lease(leases: LeaseManager, lease_id: str = "ls_rpent_1") -> str:
    """直接安装租约镜像（等价 Console 签发下发；绕开 HTTP 租约路由）。"""
    from datetime import datetime, timedelta

    leases.install(
        Lease(
            lease_id=lease_id,
            edge_id="edge-test-001",
            holder_subject_id="operator-1",
            purpose="rollout",
            state=LeaseState.ACTIVE,
            expires_at=datetime.now(BEIJING_TZ) + timedelta(seconds=60),
            lease_version=1,
            ttl=60,
        )
    )
    return lease_id


@pytest.fixture(autouse=True)
def motion_test_source(monkeypatch):
    original = RpentService.__init__
    from motrix_edge.server.rpent.service import _motion_receipt

    token = _motion_receipt.set(None)

    def init(service, node, *args, **kwargs):
        original(service, node, *args, **kwargs)
        if isinstance(node.adapter, FakeAdapter):
            node.adapter.motion_frame = lambda: service._view.frame()

    monkeypatch.setattr(RpentService, "__init__", init)
    yield
    _motion_receipt.reset(token)


@pytest.fixture
def env():
    """(service, node, adapter, leases, commands)：**已签发租约**，可直接调写方法。"""
    adapter = FakeAdapter()
    node = FakeNode(adapter)  # 观测帧从假机器人状态渲染（含 observations/pose_target）
    leases = LeaseManager()
    install_lease(leases)
    commands = StubCommands()
    service = RpentService(node, commands, leases=leases, base_cfg=BASE_CFG)
    return service, node, adapter, leases, commands


@pytest.fixture
def client(env):
    """``POST /call`` 的 HTTP 客户端（与原生面共用 app；租约已安装）。"""
    service, _node, _adapter, leases, commands = env
    return TestClient(create_app(BASE_CFG, commands=commands, lease_manager=leases, rpent=service))


# ---------------------------------------------------------------------------
# 线上编解码
# ---------------------------------------------------------------------------


def test_to_wire_tags_ndarray_and_scalar():
    """ndarray / NumPy 标量打 RPent 约定的 tag（形状 / dtype / 值可还原）。"""
    array = np.arange(6, dtype=np.float32).reshape(2, 3)
    tagged = to_wire(array)
    assert tagged["dtype"] == "float32" and tagged["shape"] == [2, 3]
    assert isinstance(tagged["__ndarray__"], str)  # base64 文本（JSON 可序列化）

    scalar = to_wire(np.float32(1.5))
    assert scalar == {"__npscalar__": 1.5, "dtype": "float32"}
    assert to_wire({"a": [np.uint8(3)], "b": "x"}) == {"a": [{"__npscalar__": 3, "dtype": "uint8"}], "b": "x"}


def test_from_wire_restores_ndarray_and_scalar():
    """解析 args：tag → ndarray（可写副本）/ NumPy 标量（保留 dtype）；未打 tag 的 dict 递归。"""
    array = np.arange(4, dtype=np.uint8)
    restored = from_wire(to_wire(array))
    assert isinstance(restored, np.ndarray) and restored.dtype == np.uint8 and np.array_equal(restored, array)
    restored[0] = 9  # 必须可写（frombuffer 的只读视图需拷贝）

    assert isinstance(from_wire(to_wire(np.int32(7))), np.int32)
    assert from_wire({"delta_xyz": to_wire(np.asarray([0.1, 0.0, 0.0], dtype=np.float32))})["delta_xyz"].shape == (3,)


def test_from_wire_rejects_malformed_tagged_payload():
    """带 tag 但缺 ``dtype`` / ``shape`` → ``kind="argument"``（不静默猜 dtype / 降级成普通 dict）。"""
    with pytest.raises(RpentError) as excinfo:
        from_wire({"__ndarray__": "AAAA", "shape": [1]})
    assert excinfo.value.kind == "argument" and "dtype" in str(excinfo.value)

    with pytest.raises(RpentError) as excinfo:
        from_wire({"__npscalar__": 1.5})
    assert excinfo.value.kind == "argument"


# ---------------------------------------------------------------------------
# 租约规则 / 自描述
# ---------------------------------------------------------------------------


def test_healthz_and_self_description_are_lease_free():
    """握手与能力协商免租约（RPent 连接前会先轮询 healthz + get_env_meta）。"""
    adapter = FakeAdapter()
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    service = RpentService(node, StubCommands(), leases=LeaseManager(), base_cfg=BASE_CFG)

    assert service.call("healthz") == {"status": "ok"}
    assert "env.move_to" in service.methods
    assert "env.offset_joints" in service.methods
    assert "env.set_joint_positions" in service.methods
    meta = service.call("env.get_env_meta")
    assert meta["explicit_reset_only"] is True  # RPent dual_franka client 的硬要求
    assert meta["protocol"] == {"name": "motrix-edge-rpent", "major": 1, "minor": 0}
    assert set(meta["capabilities"]) == {
        "command.idempotency",
        "command.reconciliation",
        "control.lease",
        "motion.arrival_receipt",
        "observation.atomic",
        "reset.explicit",
    }
    assert meta["action_dim"] == 14 and meta["arms"] == ["left", "right"]
    assert meta["agent_observation"]["inline_cameras"] == ["cam_head"]  # 进模型上下文的相机
    assert meta["pose_convention"] == "xyz_rpy" and meta["gripper_range"] == [0.0, 1.0]
    assert meta["capture_episode"] == {
        "session_managed_by_caller": True,
        "start_required_meta": ["operator", "task_name", "runtime_context"],
    }
    cameras = service.call("env.get_camera_meta")
    assert cameras["cameras"] == {"cam_head": [640, 480]} and cameras["encoding"] == "uint8 HWC (RGB)"


def test_observation_and_writes_require_lease():
    """观测与写方法须持有活跃租约（与 /v1/preview、/v1/commands 同规则）。"""
    adapter = FakeAdapter()
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    service = RpentService(node, StubCommands(), leases=LeaseManager(), base_cfg=BASE_CFG)

    for method, kwargs in [
        ("env.get_observation", {}),
        ("env.reset_home", {}),
        ("env.set_gripper", {"open": True}),
        ("env.move_to", {"target": [0.2, 0, 0.3]}),
        ("env.offset_joints", {"delta_joint": [0] * 6}),
        ("env.set_joint_positions", {"target_joint": [0] * 6}),
    ]:
        with pytest.raises(RpentError) as excinfo:
            service.call(method, kwargs=kwargs)
        assert excinfo.value.kind == "lease" and "lease" in str(excinfo.value)


def test_unknown_method_is_rejected():
    service = RpentService(FakeNode(FakeAdapter(), {}), None, leases=LeaseManager(), base_cfg=BASE_CFG)
    with pytest.raises(RpentError) as excinfo:
        service.call("env.nonexistent")
    assert excinfo.value.kind == "unknown_method" and "unknown RPC method" in str(excinfo.value)


# ---------------------------------------------------------------------------
# 观测（含图像）
# ---------------------------------------------------------------------------


def test_observation_returns_states_and_ndarray_frames(env):
    """观测：``states`` = 同帧 qpos；相机帧解码为 uint8 HWC **RGB** ndarray（非 JPEG bytes）。"""
    service, _node, _adapter, _leases, _commands = env
    obs = service.call("env.get_observation")

    assert np.allclose(obs["states"], rpent_state())  # RPent 的 wrapped_state_vector（每臂 7）
    # ``qpos`` = 状态向量（每臂「关节 6 + 夹爪 1」）——与 RPent 布局同构
    assert np.allclose(obs["qpos"], rpent_state()) and obs["arms"] == ["left", "right"]
    assert isinstance(obs["observation_id"], str) and obs["observation_id"]
    assert isinstance(obs["captured_at_s"], float)
    assert isinstance(obs["robot_state"], dict) and np.allclose(
        obs["robot_state"]["wrapped_state_vector"], rpent_state()
    )
    assert isinstance(obs["camera_meta"], dict) and obs["camera_meta"]["cameras"] == {"cam_head": [640, 480]}
    frames = obs["raw_camera_frames"]
    assert obs["images"] == ["cam_head"] and set(frames) == {"cam_head"}
    frame = frames["cam_head"]
    assert isinstance(frame, np.ndarray) and frame.dtype == np.uint8 and frame.shape == (4, 5, 3)
    assert frame[..., 0].mean() > 150 and frame[..., 2].mean() < 60  # RGB 未被 BGR 反转


def test_robot_state_reports_grippers_and_pose(env):
    service, _node, _adapter, _leases, _commands = env
    state = service.call("env.get_robot_state")
    assert np.allclose(state["wrapped_state_vector"], rpent_state())
    assert np.allclose(state["pose"], default_pose())
    assert state["gripper"] == {"left": 0.25, "right": 0.75}  # 独立夹爪键（每臂 1 维）


def test_task_language_reads_infer_session_prompt(env):
    service, node, _adapter, _leases, _commands = env
    assert service.call("env.get_task_language") is None
    node.session = type("Session", (), {"prompt": "把零件放好"})()
    assert service.call("env.get_task_language") == "把零件放好"


# ---------------------------------------------------------------------------
# 控制：转发到既有路径
# ---------------------------------------------------------------------------


def test_reset_uses_robot_execution_receipt(env):
    service, _, adapter, _, commands = env
    result = service.call("env.reset_home")
    assert result["execution_status"] == "applied" and result["command_id"]
    assert result["reached"] is True and adapter.reset_calls == 1
    assert commands.calls == []


def test_reset_error_reports_unconfirmed_receipt(env, monkeypatch):
    service, _, adapter, *_ = env

    def reset():
        raise RuntimeError("robot busy")

    monkeypatch.setattr(adapter, "reset", reset)
    result = service.call("env.reset_home")
    assert result["reached"] is None and result["execution_status"] == "unconfirmed"
    assert "robot busy" in result["reason"]


def test_reset_settles_to_robot_reported_target_not_edge_home(env):
    """机器人 ``init_joint`` 与 Edge ``HOME`` 常量不同：复位按机器人回报的目标判到位。"""
    service, _, adapter, *_ = env
    adapter.reset_joint = np.full(12, 0.3, dtype=np.float32)
    result = service.call("env.reset_home")
    # 若实现拿 Edge HOME（全 0）当目标，机器人停在 0.3 会被误判未到位
    assert result["reached"] is True and result["final_err"] == 0


def test_capture_episode_start_syncs_meta_before_start_and_end_only_closes_episode(env):
    """RPent 只控制 episode；session 由调用方管理，且 start 快照前元信息必须已经同步。"""
    service, _node, _adapter, _leases, commands = env

    started = service.call(
        "env.capture_episode_start",
        kwargs={
            "operator": " 张三 ",
            "task_name": " 双臂整理 ",
            "runtime_context": {
                "log_path": "/rpent/runs/42/run log.txt",
                "model": "rpent-agent-v1",
                "session_id": "run-42",
            },
            "meta": {
                "description": "smoke",
                "operator": "不得覆盖显式参数",
                "task_name": "不得覆盖显式参数",
                "runtime_context": {"不得": "覆盖显式参数"},
            },
        },
    )

    expected_meta = {
        "description": "smoke",
        "operator": "张三",
        "task_name": "双臂整理",
        "runtime_context": {
            "log_path": "/rpent/runs/42/run log.txt",
            "model": "rpent-agent-v1",
            "session_id": "run-42",
        },
    }
    assert started["ok"] is True and started["recording"] is True
    assert started["meta"] == expected_meta
    assert [call["capability"] for call in commands.calls] == ["capture/sync", "capture/episode/start"]
    assert commands.calls[0]["params"] == {"meta": expected_meta}
    assert commands.calls[1]["params"] == {}

    ended = service.call("env.capture_episode_end")
    assert ended["ok"] is True and ended["recording"] is False
    assert commands.calls[-1]["capability"] == "capture/episode/end"
    assert commands.calls[-1]["params"] == {}


@pytest.mark.parametrize(
    ("kwargs", "field"),
    [
        ({"operator": "", "task_name": "task", "runtime_context": {"log_path": "/tmp/run.log"}}, "operator"),
        ({"operator": "Alice", "task_name": "  ", "runtime_context": {"log_path": "/tmp/run.log"}}, "task_name"),
        ({"operator": "Alice", "task_name": "task", "runtime_context": None}, "runtime_context"),
        ({"operator": "Alice", "task_name": "task", "runtime_context": {}}, "runtime_context"),
    ],
)
def test_capture_episode_start_requires_non_empty_metadata(env, kwargs, field):
    service, _node, _adapter, _leases, commands = env
    with pytest.raises(RpentError) as excinfo:
        service.call("env.capture_episode_start", kwargs=kwargs)
    assert excinfo.value.kind == "argument" and field in str(excinfo.value)
    assert commands.calls == []


def test_capture_episode_start_rejects_non_object_extra_meta(env):
    service, _node, _adapter, _leases, commands = env
    with pytest.raises(RpentError) as excinfo:
        service.call(
            "env.capture_episode_start",
            kwargs={
                "operator": "Alice",
                "task_name": "task",
                "runtime_context": {"log_path": "/tmp/run.log"},
                "meta": [],
            },
        )
    assert excinfo.value.kind == "argument" and "meta" in str(excinfo.value)
    assert commands.calls == []


def test_capture_episode_start_requires_json_serializable_runtime_context(env):
    service, _node, _adapter, _leases, commands = env
    with pytest.raises(RpentError) as excinfo:
        service.call(
            "env.capture_episode_start",
            kwargs={"operator": "Alice", "task_name": "task", "runtime_context": {"labels": {"not-json"}}},
        )
    assert excinfo.value.kind == "argument" and "JSON-serializable" in str(excinfo.value)
    assert commands.calls == []


def test_translate_tool_sends_delta_and_reports_robot_target(env):
    """``env.translate_tool``：只下发**增量**（``pose_delta``），目标由机器人在自己的目标上叠加。

    旧实现把「当前**观测**位姿 + 增量」算成绝对目标下发：底层 MIT 有稳态误差，实测恒落后目标，
    于是每一条增量都把当前误差写进新目标（逐条累积）。现在基准只存在于机器人侧（同一拍读 / 叠 /
    解），回执里的 ``target`` 是**机器人解算出来的**目标位姿（取自 ``observations/pose_target``）。
    """
    service, _node, adapter, _leases, _commands = env
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.01, 0.0, 0.0]})

    # 下发：一条 ``pose_delta``（每臂 6 维增量），**不碰夹爪**（旧实现会顺手把实测夹爪当绝对目标重发）
    # 分量语义 = x 前 / y 左 / z 上：夹具姿态 rpy=0（= 法兰系与基座系重合）时“前进”就是法兰 +z。
    assert len(adapter.rollout_calls) == 1
    values, layout = adapter.rollout_calls[-1]
    assert layout == "pose_delta" and values.shape == (12,)
    assert values == pytest.approx([0.0, 0.0, 0.01, 0.0, 0.0, 0.0] * 2)

    # 回执：机器人侧的目标位姿（RPent 布局：每臂「位姿 6 + 夹爪 1」）
    target = np.asarray(result["target"])
    assert target.shape == (14,)
    assert result["action_space"] == "pose_delta" and result["target_source"] == "pose_target"
    assert target[:3] == pytest.approx([0.1, 0.2, 0.31])  # 左臂：前进 1 cm = 基座 +z（夹具 rpy=0）
    assert target[7:10] == pytest.approx([0.4, 0.5, 0.61])  # 未指定 arm → 两臂同加
    assert target[6] == pytest.approx(0.25) and target[13] == pytest.approx(0.75)  # 夹爪保持


def test_translate_tool_single_arm_keeps_the_other(env):
    """指定 ``arm`` → 只改该臂，另一臂增量恒为 0（``rotate_tool`` 同形）。"""
    service, _node, adapter, _leases, _commands = env
    result = service.call("env.rotate_tool", kwargs={"arm": "right", "delta_rpy": [0.0, 0.1, 0.0], "settle": False})

    values, layout = adapter.rollout_calls[-1]
    assert layout == "pose_delta"
    assert values[:6] == pytest.approx([0.0] * 6)  # 左臂增量全 0
    assert values[6:12] == pytest.approx([0.0, 0.0, 0.0, 0.0, 0.1, 0.0])  # 右臂只加 ry
    target = np.asarray(result["target"])
    assert target[:6] == pytest.approx(list(default_pose()[:6]))  # 左臂目标不变
    assert target[11] == pytest.approx(0.1)  # 右臂段第 5 位 = ry（原为 0.0）+ 0.1


def test_translate_tool_without_pose_is_rejected():
    """机器人不提供位姿（不声明 ``pose`` / ``pose_delta`` 空间）→ 拒绝：不猜语义下发。"""
    adapter = FakeAdapter(pose=False)
    node = FakeNode(adapter)
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, StubCommands(), leases=leases, base_cfg=BASE_CFG)
    with pytest.raises(RpentError) as excinfo:
        service.call("env.translate_tool", kwargs={"delta_xyz": [0.01, 0.0, 0.0]})
    assert excinfo.value.kind == "unsupported" and "does not support pose_delta actions" in str(excinfo.value)
    assert adapter.rollout_calls == []


def test_translate_tool_never_falls_back_to_observed_pose_base():
    """机器人只声明 ``pose``（旧版，未声明 ``pose_delta``）→ **拒绝**，不静默回退旧基准。

    旧基准（实测位姿 + 增量）在 MIT 下会累积误差；与其潦草兼容，不如响亮报错让人升级机器人进程。
    """
    adapter = FakeAdapter()
    adapter.ACTION_DIM_PER_ARM = {
        key: value for key, value in adapter.ACTION_DIM_PER_ARM.items() if key != ActionSpace.POSE_DELTA.value
    }
    adapter.ACTION_SPACES = (ActionSpace.JOINT, ActionSpace.POSE, ActionSpace.GRIPPER)
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(FakeNode(adapter), StubCommands(), leases=leases, base_cfg=BASE_CFG)

    with pytest.raises(RpentError) as excinfo:
        service.call("env.translate_tool", kwargs={"delta_xyz": [0.01, 0.0, 0.0]})

    assert excinfo.value.kind == "unsupported"
    assert adapter.rollout_calls == []  # 没有下发任何动作


def test_set_gripper_only_changes_gripper(env, monkeypatch):
    service, _, adapter, *_ = env
    calls = []
    original = adapter.rollout_actions

    def rollout(actions):
        calls.append([item["executor"].removeprefix("arm/") for item in actions])
        return original(actions)

    monkeypatch.setattr(adapter, "rollout_actions", rollout)
    result = service.call("env.set_gripper", kwargs={"arm": "right", "open": False, "settle": False})
    action, layout = adapter.rollout_calls[-1]
    assert layout == "gripper" and list(action) == [0.0] and calls[-1] == ["right"]
    assert result["grasp_status"] == "unknown"
    service.call("env.set_gripper", kwargs={"open": True, "settle": False})
    action, layout = adapter.rollout_calls[-1]
    assert layout == "gripper" and list(action) == [1.0, 1.0] and calls[-1] == ["left", "right"]


def test_command_id_receipt_is_idempotent_and_reconcilable(env):
    """RPent 写命令的 command_id：回执必须带回终态；同 id 重放不重复下发。"""
    service, _node, adapter, *_ = env
    kwargs = {"arm": "right", "open": False, "settle": False, "command_id": "cmd-1"}
    result = service.call("env.set_gripper", kwargs=kwargs)
    assert result["command_id"] == "cmd-1" and result["command_status"] == "completed"
    calls = len(adapter.rollout_calls)

    replay = service.call("env.set_gripper", kwargs=kwargs)
    assert replay == result and len(adapter.rollout_calls) == calls

    reconciled = service.call("env.get_command_result", kwargs={"command_id": "cmd-1"})
    assert reconciled["command_id"] == "cmd-1" and reconciled["command_status"] == "completed"
    unknown = service.call("env.get_command_result", kwargs={"command_id": "cmd-missing"})
    assert unknown["command_status"] == "unknown"


def test_command_result_marks_unknown_when_dispatch_outcome_is_unclear(env, monkeypatch):
    """下发抛错时不能伪装成成功：对账回 ``unknown``，让 RPent 停止并人工确认。"""
    service, _node, adapter, *_ = env

    def boom(*_args, **_kwargs):
        raise RuntimeError("robot transport failed")

    monkeypatch.setattr(adapter, "rollout_actions", boom)
    with pytest.raises(RpentError):
        service.call(
            "env.set_gripper",
            kwargs={"arm": "right", "open": False, "settle": False, "command_id": "cmd-unknown"},
        )
    result = service.call("env.get_command_result", kwargs={"command_id": "cmd-unknown"})
    assert result["command_status"] == "unknown"


def test_reset_timeout_remains_unknown_for_reconciliation(env, monkeypatch):
    service, _node, adapter, *_ = env

    def timeout():
        raise TimeoutError("response lost after reset")

    monkeypatch.setattr(adapter, "reset", timeout)
    with pytest.raises(RpentError):
        service.call("env.reset_home", kwargs={"command_id": "reset-timeout"})
    result = service.call("env.get_command_result", kwargs={"command_id": "reset-timeout"})
    assert result["command_status"] == "unknown"
    assert result["execution_status"] == "unconfirmed"


def test_robot_422_is_a_definite_rejection(env, monkeypatch):
    service, _node, adapter, *_ = env

    def reject(_actions):
        request = httpx.Request("POST", "http://robot/v1/rollout")
        response = httpx.Response(422, request=request)
        raise httpx.HTTPStatusError("IK rejected", request=request, response=response)

    monkeypatch.setattr(adapter, "rollout_actions", reject)
    with pytest.raises(RpentError):
        service.call("env.set_gripper", kwargs={"open": False, "settle": False, "command_id": "robot-reject"})
    result = service.call("env.get_command_result", kwargs={"command_id": "robot-reject"})
    assert result["command_status"] == "rejected"
    assert result["execution_status"] == "rejected"


def test_retry_during_in_flight_command_does_not_dispatch_twice(env, monkeypatch):
    service, _node, adapter, *_ = env
    entered = threading.Event()
    release = threading.Event()
    original = adapter.rollout_actions

    def slow_send(actions):
        entered.set()
        assert release.wait(2)
        return original(actions)

    monkeypatch.setattr(adapter, "rollout_actions", slow_send)
    kwargs = {"open": False, "settle": False, "command_id": "retry-while-running"}
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(service.call("env.set_gripper", kwargs=kwargs)))
    worker.start()
    try:
        assert entered.wait(2)
        with pytest.raises(RpentError) as exc:
            service.call("env.set_gripper", kwargs=kwargs)
        assert exc.value.kind == "in_progress"
        assert (
            service.call("env.get_command_result", kwargs={"command_id": kwargs["command_id"]})["command_status"]
            == "unknown"
        )
    finally:
        release.set()
        worker.join(2)
    assert len(outcome) == 1
    assert len(adapter.rollout_calls) == 1


def test_set_gripper_accepts_openness_in_unit_range(env):
    service, _, adapter, *_ = env
    result = service.call("env.set_gripper", kwargs={"arm": "right", "open": 0.3, "settle": False})
    action, layout = adapter.rollout_calls[-1]
    assert layout == "gripper" and list(action) == pytest.approx([0.3])
    assert result["open"] == pytest.approx(0.3)


def test_set_gripper_rejects_openness_outside_unit_range(env):
    """开合度越界 / 非数值 → ``kind=argument`` 且**不下发任何动作**（不静默限幅成 0 / 1）。"""
    service, _node, adapter, _leases, _commands = env
    for value in (1.5, -0.1, "half", None, float("nan")):
        with pytest.raises(RpentError) as excinfo:
            service.call("env.set_gripper", kwargs={"open": value})
        assert excinfo.value.kind == "argument" and "open" in str(excinfo.value)
    assert adapter.rollout_calls == []  # 一次都没动机器人


def test_set_gripper_never_rewrites_moving_joint_target():
    frame = make_obs(qpos=default_qpos(), action=default_qpos() + 0.2, pose=default_pose())
    before = frame[KEY_ACTION].copy()
    service, adapter = settle_service(frames=[frame])
    service.call("env.set_gripper", kwargs={"arm": "right", "open": False})
    action, layout = adapter.rollout_calls[-1]
    assert layout == "gripper" and list(action) == [0.0]
    np.testing.assert_array_equal(frame[KEY_ACTION], before)


def test_set_gripper_does_not_require_joint_feedback():
    service, adapter = settle_service(frames=[{}])
    result = service.call("env.set_gripper", kwargs={"open": True, "settle": False})
    action, layout = adapter.rollout_calls[-1]
    assert layout == "gripper" and list(action) == [1.0, 1.0]
    assert result["execution_status"] == "applied" and result["grasp_status"] == "unknown"


def test_set_gripper_unknown_arm_is_rejected(env):
    service, _node, adapter, _leases, _commands = env
    with pytest.raises(RpentError) as excinfo:
        service.call("env.set_gripper", kwargs={"arm": "middle", "open": True})
    assert excinfo.value.kind == "argument" and adapter.rollout_calls == []


def test_bad_arguments_are_typed_as_argument(env):
    """非数值入参 / 退化 rot6d → ``kind="argument"``（不能落成 HTTP 兜底的 ``internal`` + traceback）。"""
    service, _node, _adapter, _leases, _commands = env
    with pytest.raises(RpentError) as excinfo:
        service.call("env.translate_tool", kwargs={"delta_xyz": "abc"})
    assert excinfo.value.kind == "argument" and "delta_xyz" in str(excinfo.value)

    with pytest.raises(RpentError) as excinfo:
        service.call("env.step", args=(["a", "b", "c"],))
    assert excinfo.value.kind == "argument"

    with pytest.raises(RpentError) as excinfo:
        rot6d_to_matrix([0.0] * 6)  # 退化：首列为零向量
    assert excinfo.value.kind == "argument"


def test_undeclared_space_yields_no_gripper_values():
    """空间未声明（如机器人只报 pose）→ 回调返回空，而不是把值段第 0 维当夹爪槽读出来。

    旧实现里 ``_qpos_stride`` 会回 ``0 + 1 = 1`` → 夹爪槽取到 ``qpos[0] / qpos[1]``（垃圾但看似合法）。
    """
    adapter = FakeAdapter()
    adapter.ACTION_DIM_PER_ARM = {ActionSpace.POSE.value: 12, ActionSpace.GRIPPER.value: 2}
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, StubCommands(), leases=leases, base_cfg=BASE_CFG)

    assert service._qpos_stride(ActionSpace.JOINT) == 0
    assert service.call("env.get_robot_state")["gripper"] == {}


def test_step_returns_gym_tuple_and_rejects_refusal(env):
    service, _node, adapter, _leases, _commands = env
    action = rpent_state()  # RPent 布局：每臂「关节 6 + 夹爪 1」
    result = service.call("env.step", args=(action.tolist(),))
    assert isinstance(result, list) and len(result) == 5
    assert result[1:] == [0.0, False, False, {"action_space": "joint"}]
    assert np.allclose(result[0]["states"], action)

    adapter.refuse = True  # 遥操作（人工接管）中：机器人拒拍
    with pytest.raises(RpentError) as excinfo:
        service.call("env.step", args=(action.tolist(),))
    assert excinfo.value.kind == "state" and "refused" in str(excinfo.value)


def test_step_rejects_wrong_action_dim(env):
    """维度不符 → 拒绝（不静默补齐；校验归 adapter）。"""
    service, _node, _adapter, _leases, _commands = env
    with pytest.raises(RpentError) as excinfo:
        service.call("env.step", args=([0.1, 0.2],))
    assert excinfo.value.kind == "argument"


def test_chunk_step_counts_frames_and_reports_refusals(env):
    service, _node, adapter, _leases, _commands = env
    actions = np.tile(rpent_state(), (3, 1))
    result = service.call("env.chunk_step", args=(actions,), kwargs={"return_all_frames": True})
    assert result["sent"] == 3 and result["requested"] == 3 and result["refused"] == 0
    assert isinstance(result["observation"], list) and len(result["observation"]) == 3
    assert result["terminated"] is False and result["truncated"] is False
    assert np.allclose(result["states"], rpent_state())

    adapter.refuse = True
    with pytest.raises(RpentError) as excinfo:
        service.call("env.chunk_step", args=(actions[:2],))
    assert excinfo.value.kind == "state" and "'refused every action'" not in str(excinfo.value)


# ---------------------------------------------------------------------------
# HTTP 信封（POST /call）
# ---------------------------------------------------------------------------


def test_http_healthz_and_unknown_method_envelope(client):
    """``POST /call`` **始终 200**：失败在 body 里用 ``ok=false`` 表达（RPent 只读 body）。"""
    ok = client.post("/call", json={"method": "healthz", "args": [], "kwargs": {}, "session_id": None})
    assert ok.status_code == 200 and ok.json() == {"ok": True, "result": {"status": "ok"}}

    bad = client.post("/call", json={"method": "env.nope", "args": [], "kwargs": {}})
    assert bad.status_code == 200
    assert bad.json()["ok"] is False and bad.json()["kind"] == "unknown_method"


def test_http_envelope_decodes_tagged_args_and_encodes_numpy_result(client):
    """入参 ``__ndarray__`` 还原（RPent 发动作块）+ 出参 ndarray 打 tag（否则 JSON 会炸）。"""
    body = {
        "method": "env.step",
        "args": [to_wire(rpent_state())],
        "kwargs": {},
        "session_id": None,
    }
    r = client.post("/call", json=body)
    assert r.status_code == 200
    payload = r.json()
    assert payload["ok"] is True
    states = payload["result"][0]["states"]
    assert states["dtype"] == "float32" and states["shape"] == [14]
    assert np.allclose(from_wire(states), rpent_state())


def test_http_observation_serializes_images_as_base64_tag(client):
    """相机帧经 HTTP 传输：``__ndarray__`` base64（RPent 侧解码后写 PNG）。"""
    payload = client.post("/call", json={"method": "env.get_observation", "args": [], "kwargs": {}}).json()
    assert payload["ok"] is True
    frame = from_wire(payload["result"]["raw_camera_frames"]["cam_head"])
    assert isinstance(frame, np.ndarray) and frame.shape == (4, 5, 3) and frame.dtype == np.uint8


def test_http_lease_failure_is_envelope_not_4xx(env):
    """未签发租约：仍 200，body ``ok=false`` + ``kind=lease``（agent 能读到原因）。"""
    _service, node, _adapter, _leases, commands = env
    bare = RpentService(node, commands, leases=LeaseManager(), base_cfg=BASE_CFG)
    client = TestClient(create_app(BASE_CFG, commands=commands, lease_manager=LeaseManager(), rpent=bare))
    r = client.post("/call", json={"method": "env.get_observation", "args": [], "kwargs": {}})
    assert r.status_code == 200 and r.json()["kind"] == "lease"


def test_http_call_without_service_returns_envelope():
    """未注入 RpentService：回 ``ok=false``（不是 501——RPent 只读 body 的 error）。"""
    client = TestClient(create_app(BASE_CFG))
    r = client.post("/call", json={"method": "healthz"})
    assert r.status_code == 200 and r.json() == {
        "ok": False,
        "error": "rpent service not enabled",
        "kind": "unavailable",
    }


def test_rpent_introspection_endpoint(client, env):
    """``GET /v1/rpent``：方法清单 + 租约解析状态（免租约）。"""
    info = client.get("/v1/rpent").json()
    assert info["enabled"] is True and info["endpoint"] == "/call"
    assert "env.get_env_meta" in info["methods"] and "env.chunk_step" in info["methods"]
    lease = info["lease"]
    assert lease["lease_id"] == "ls_rpent_1" and lease["source"] == "active" and lease["satisfied"] is True
    # 启动自检字段：RPent 连上就 env.reset_home，必须能提前看到租约还能撑多久
    assert lease["required"] is True and lease["expires_at"] is not None and lease["expires_in_s"] > 0

    assert TestClient(create_app(BASE_CFG)).get("/v1/rpent").status_code == 501


# ---------------------------------------------------------------------------
# 外部动作块布局（rpent/dual_franka → edge 笛卡尔目标）
# ---------------------------------------------------------------------------


def rpent_block(xyz, rpy, grip: float) -> np.ndarray:
    """一个 RPent 每臂块：``xyz(3) + rot6d(6) + 夹爪(±1)``。"""
    return np.asarray(
        [*np.asarray(xyz, dtype=np.float32), *matrix_to_rot6d(rpy_to_matrix(rpy)), grip], dtype=np.float32
    )


def delta_service(*, track: bool = False, track_step: float = 0.05, settle: dict | None = None):
    """位姿增量原语的 service（帧从**有状态**假机器人渲染：``pose_delta`` 真的改它的目标）。

    ``track=True`` → 实测位姿每拍朝目标挪一步（能判到位）；缺省不动（超时 / 停滞用例）。
    返回 ``(service, adapter)``；容差配置与 ``settle_service`` 同一套（快节奏）。
    """
    adapter = FakeAdapter(track=track, track_step=track_step)
    node = FakeNode(adapter)
    leases = LeaseManager()
    install_lease(leases)
    cfg = {
        "settle": {
            "enabled": True,
            "pos_tol": 0.005,
            "rot_tol": 0.05,
            "timeout_s": 0.05,
            "stall_s": 0.02,
            "poll_s": 0.001,
            "dwell_s": 0,
            **(settle or {}),
        }
    }
    return RpentService(node, StubCommands(), leases=leases, base_cfg={**BASE_CFG, "server": {"rpent": cfg}}), adapter


def layout_service(*, dry_run: bool = True, pose_dim: int = 6, enabled_arms=None, qpos=None, pose=None):
    """配了 ``action_layout`` 的 service（已签发租约）；返回 (service, adapter)。

    ``pose_dim``：机器人是否提供位姿（0 = 不提供 → 假件不声明 ``pose`` 空间）。
    """
    adapter = FakeAdapter(pose=bool(pose_dim))
    if enabled_arms is not None:
        adapter.configure(enabled_arms=list(enabled_arms))
    node = FakeNode(
        adapter,
        make_obs(
            qpos=default_qpos() if qpos is None else qpos,
            action=default_qpos() if qpos is None else qpos,  # 目标向量常驻（无指令时回退状态）
            pose=pose,
            pose_target=pose,  # 与 observations/pose 同一布局（每臂 6 维扁平）
        ),
    )
    leases = LeaseManager()
    install_lease(leases)
    base_cfg = {
        **BASE_CFG,
        "server": {**BASE_CFG["server"], "rpent": {"action_layout": LAYOUT_RPENT_DUAL_FRANKA, "dry_run": dry_run}},
    }
    return RpentService(node, StubCommands(), leases=leases, base_cfg=base_cfg), adapter


def test_rot6d_and_rpy_are_mutually_inverse():
    """rot6d ↔ rpy：随机姿态往返一致；带噪 rot6d 也能正交化成合法旋转。"""
    for rpy in ([0.0, 0.0, 0.0], [0.3, -0.7, 1.2], [-1.0, 0.4, -2.5]):
        matrix = rpy_to_matrix(rpy)
        recovered = rot6d_to_matrix(matrix_to_rot6d(matrix))
        assert np.allclose(recovered, matrix, atol=1e-9)
        assert np.allclose(rpy_to_matrix(matrix_to_rpy(matrix)), matrix, atol=1e-9)

    noisy = matrix_to_rot6d(rpy_to_matrix([0.2, 0.5, -0.3])) + 1e-3
    matrix = rot6d_to_matrix(noisy)
    assert np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-9)  # 正交化后仍是合法旋转
    assert np.isclose(np.linalg.det(matrix), 1.0)


def test_gripper_domain_mapping_is_clamped():
    """对方 ``+1 = 张开 / -1 = 闭合`` → edge ``[0, 1]``；超界先限幅。"""
    assert rpent_gripper_to_edge(1.0) == 1.0
    assert rpent_gripper_to_edge(-1.0) == 0.0
    assert rpent_gripper_to_edge(0.0) == 0.5
    assert rpent_gripper_to_edge(5.0) == 1.0 and rpent_gripper_to_edge(-5.0) == 0.0


def test_layout_step_converts_absolute_pose_and_gripper():
    """布局转换：20 维块 → 每臂 ``[xyz, rpy, gripper]`` 绝对目标（**不下发**，dry_run）。"""
    service, adapter = layout_service()
    block = np.concatenate(
        [rpent_block([0.1, 0.2, 0.3], [0.0, 0.0, 0.5], 1.0), rpent_block([0.4, 0.5, 0.6], [0.1, 0.0, 0.0], -1.0)]
    )
    result = service.call("env.step", args=(block,))
    info = result[4]
    assert info["dry_run"] is True and info["action_space"] == "pose"
    assert info["action_layout"] == LAYOUT_RPENT_DUAL_FRANKA
    assert adapter.rollout_calls == []  # dry_run：不动机器人
    target = info["converted"]
    assert target.shape == (14,)
    assert target[:3] == pytest.approx([0.1, 0.2, 0.3])
    assert target[3:6] == pytest.approx([0.0, 0.0, 0.5])  # rpy 由 rot6d 还原
    assert target[6] == pytest.approx(1.0)  # +1 → 张开
    assert target[7:10] == pytest.approx([0.4, 0.5, 0.6])
    assert target[10:13] == pytest.approx([0.1, 0.0, 0.0])
    assert target[13] == pytest.approx(0.0)  # -1 → 闭合


def test_layout_chunk_step_dry_run_reports_without_sending():
    """``dry_run`` 的 chunk：回转换结果 + 零下发（真机联调先对数值）。"""
    service, adapter = layout_service(dry_run=True)
    chunk = np.tile(np.concatenate([rpent_block([0.11, 0.0, 0.0], [0.0, 0.0, 0.0], 0.0)] * 2), (2, 1))
    result = service.call("env.chunk_step", args=(chunk,))
    assert result["dry_run"] is True and result["sent"] == 0 and result["requested"] == 2
    assert result["converted"].shape == (2, 14)
    assert adapter.rollout_calls == []


def test_layout_chunk_step_sends_converted_pose_targets():
    """非 dry_run：逐帧按位姿目标下发，action_space 由布局决定（忽略调用方传的 joint）。"""
    service, adapter = layout_service(dry_run=False)  # 绝对目标 → 不需位姿观测
    chunk = np.stack(
        [
            np.concatenate(
                [
                    rpent_block([0.12, 0.0, 0.0], [0.0, 0.0, 0.0], 1.0),
                    rpent_block([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], -1.0),
                ]
            ),
            np.concatenate(
                [
                    rpent_block([0.13, 0.0, 0.0], [0.0, 0.0, 0.0], 1.0),
                    rpent_block([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], -1.0),
                ]
            ),
        ]
    )
    result = service.call("env.chunk_step", args=(chunk,), kwargs={"action_space": "joint"})
    assert result["sent"] == 2 and result["action_space"] == "pose"
    # 逐帧**一条**下发：位姿值 + 夹爪同一拍（``pose+gripper``）
    assert [layout for _target, layout in adapter.rollout_calls] == ["pose+gripper"] * 2
    poses = [target for target, layout in adapter.rollout_calls if layout.startswith("pose")]
    assert poses[0][0] == pytest.approx(0.12)
    assert poses[1][0] == pytest.approx(0.13)


def test_layout_ignores_arms_not_enabled_on_edge():
    """布局里有而 edge 未启用的臂 → 忽略该臂块（单臂配置也能吃双 20 维块）。"""
    service, adapter = layout_service(dry_run=True, enabled_arms=["right"])
    block = np.concatenate(
        [rpent_block([9.9, 9.9, 9.9], [0.0, 0.0, 0.0], 1.0), rpent_block([0.4, 0.5, 0.6], [0.0, 0.0, 0.0], -1.0)]
    )
    target = service.call("env.step", args=(block,))[4]["converted"]
    assert target.shape == (7,)
    assert target[:3] == pytest.approx([0.4, 0.5, 0.6])  # 只有 right 块被采纳
    assert target[6] == pytest.approx(0.0)


def test_layout_backfills_uncovered_arm_from_current_pose(monkeypatch):
    """edge 启用但布局未覆盖的臂 → 用当前观测位姿回填（保持不动的臂）。"""
    from motrix_edge.server.rpent import layout as rpent_layout

    monkeypatch.setitem(rpent_layout._RPENT_LAYOUTS, "rpent/left_only", ("left",))  # 单臂布局
    adapter = FakeAdapter()
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(
        node,
        StubCommands(),
        leases=leases,
        base_cfg={**BASE_CFG, "server": {"rpent": {"action_layout": "rpent/left_only", "dry_run": True}}},
    )
    target = service.call("env.step", args=(rpent_block([0.2, 0.0, 0.0], [0.0, 0.0, 0.0], 1.0),))[4]["converted"]
    assert target.shape == (14,)
    assert target[:3] == pytest.approx([0.2, 0.0, 0.0])  # left：来自块
    assert target[7:10] == pytest.approx(list(default_pose()[6:9]))  # right：当前位姿回填
    assert target[13] == pytest.approx(0.75)  # right 夹爪 = 当前值（原样保持）


def test_layout_backfills_uncovered_arm_from_target_gripper(monkeypatch):
    """未覆盖臂回填的**夹爪槽**也取目标（``action``），与位姿目标同源（不混实测）。

    位姿目标取 ``pose_target``（= ``action`` 关节段的位姿投影）、夹爪槽取 ``action`` 每臂末位
    ——同一条目标向量的两种投影；若夹爪槽取实测 qpos，会把刚下发、尚未走完的夹爪目标抹回实测。
    """
    from motrix_edge.server.rpent import layout as rpent_layout

    monkeypatch.setitem(rpent_layout._RPENT_LAYOUTS, "rpent/left_only", ("left",))  # 单臂布局
    measured = np.asarray([0.0, 1.0], dtype=np.float32)  # 实测夹爪
    commanded = np.asarray([1.0, 0.0], dtype=np.float32)  # 目标夹爪（右闭合中）
    target_pose = default_pose() + 1.0  # 目标位姿与实测位姿刻意不同（证明取的是 pose_target）
    frame = make_obs(qpos=default_qpos(), pose=default_pose(), pose_target=target_pose)
    frame[KEY_QPOS] = rpent_state(default_qpos(), measured)
    frame[KEY_ACTION] = rpent_state(default_qpos(), commanded)
    frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
    adapter = FakeAdapter()
    node = FakeNode(adapter, frame)
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(
        node,
        StubCommands(),
        leases=leases,
        base_cfg={**BASE_CFG, "server": {"rpent": {"action_layout": "rpent/left_only", "dry_run": True}}},
    )
    target = service.call("env.step", args=(rpent_block([0.2, 0.0, 0.0], [0.0, 0.0, 0.0], 1.0),))[4]["converted"]
    assert target[:3] == pytest.approx([0.2, 0.0, 0.0])  # left：来自块
    assert target[7:10] == pytest.approx(list(target_pose[6:9]))  # right：目标位姿回填
    assert target[13] == pytest.approx(0.0)  # right 夹爪 = 目标（实测是 1.0）


def test_layout_wrong_dim_is_rejected():
    """块维度与布局不符 → 拒绝（不静默补齐）。"""
    service, adapter = layout_service()
    with pytest.raises(RpentError) as excinfo:
        service.call("env.step", args=(np.zeros(7, dtype=np.float32),))
    assert excinfo.value.kind == "argument" and adapter.rollout_calls == []


def test_layout_unknown_name_is_rejected():
    """未知布局名（配置笔误）→ 拒绝且给出可用取值。"""
    with pytest.raises(RpentError) as excinfo:
        resolve_layout("rpent/nope")
    assert excinfo.value.kind == "unsupported" and LAYOUT_RPENT_DUAL_FRANKA in str(excinfo.value)


def test_layout_without_matching_arm_names_is_rejected():
    """布局臂名与 adapter 臂名不相交 → 拒绝（不静默下发）。"""
    adapter = FakeAdapter()
    adapter.enabled_arms = ["arm1"]
    adapter.action_dim = 7
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(
        node,
        StubCommands(),
        leases=leases,
        base_cfg={**BASE_CFG, "server": {"rpent": {"action_layout": LAYOUT_RPENT_DUAL_FRANKA}}},
    )
    with pytest.raises(RpentError) as excinfo:
        service.call("env.step", args=(np.zeros(20, dtype=np.float32),))
    assert excinfo.value.kind == "unsupported" and adapter.rollout_calls == []


# ---------------------------------------------------------------------------
# RPent 侧 review 的四条（P0-1 / P0-2 / P1-3 / P1-4）
# ---------------------------------------------------------------------------


class SteppingFrameManager:
    """每次 ``latest()`` 前进一步（模拟机器人逐拍靠近目标）；帧用完就停在最后一帧。"""

    image_size = (320, 240)

    def __init__(self, frames: list[dict]):
        self._frames = list(frames) or [{}]
        self._index = 0

    def latest(self) -> dict:
        frame = self._frames[min(self._index, len(self._frames) - 1)]
        self._index += 1
        return frame


class StalledFrameManager:
    """版本停在原地（观测线程冻结 / 机器人不再发布新帧）——新鲜采样拿不到新帧。"""

    image_size = (320, 240)

    def __init__(self, obs: dict):
        self._obs = obs

    def latest(self) -> dict:
        return self._obs

    def latest_versioned(self) -> tuple[int, dict]:
        return 1, self._obs

    def wait_for_update(self, after_revision: int, timeout: float | None = None) -> tuple[int, dict]:
        return 1, self._obs


def settle_service(*, frames, pose_dim: int = 6, settle: dict | None = None, commands=None):
    """配了 ``settle``（快节奏）的 service；观测帧序列由 ``frames`` 控制。"""
    adapter = FakeAdapter(pose=bool(pose_dim))
    node = FakeNode(adapter, {})
    node.frame_manager = SteppingFrameManager(frames)
    leases = LeaseManager()
    install_lease(leases)
    cfg = {
        "settle": {
            "enabled": True,
            "pos_tol": 0.005,
            "rot_tol": 0.05,
            "timeout_s": 0.05,
            "stall_s": 0.02,
            "poll_s": 0.001,
            "dwell_s": 0,
            **(settle or {}),
        }
    }
    return RpentService(
        node, commands or StubCommands(), leases=leases, base_cfg={**BASE_CFG, "server": {"rpent": cfg}}
    ), adapter


def test_camera_meta_includes_agent_observation():
    """P0-1 回归：RPent 的 ``dump_state`` 只读 ``get_camera_meta`` 决定内联哪几路图 ——
    缺 ``agent_observation`` 会回落到 ``["d455"]``，而我们的相机叫 cam_head… → 模型盲跑。"""
    adapter = FakeAdapter()
    service = RpentService(FakeNode(adapter, {}), None, leases=LeaseManager(), base_cfg=BASE_CFG)
    cameras = service.call("env.get_camera_meta")

    assert cameras["enabled_cameras"] == ["cam_head"]
    assert cameras["agent_observation"] == {"inline_cameras": ["cam_head"], "auxiliary_cameras": []}
    # 与 env_meta 的相机段逐字段一致（同一 helper 派生，防两处漂移）
    meta = service.call("env.get_env_meta")
    for key in ("cameras", "enabled_cameras", "image_size", "agent_observation", "observation_camera_map"):
        assert cameras[key] == meta[key]


def test_env_meta_exposes_lease_and_settle_contract():
    """P1-3：启动阶段就能知道“写操作会不会被拒”“原语会不会阻塞到到位”。"""
    adapter = FakeAdapter()
    node = FakeNode(adapter, {})
    leases = LeaseManager()
    service = RpentService(node, StubCommands(), leases=leases, base_cfg=BASE_CFG)
    meta = service.call("env.get_env_meta")
    assert meta["lease"] == {
        "lease_id": None,
        "source": None,
        "satisfied": False,
        "required": True,
        "state": None,
        "expires_at": None,
        "expires_in_s": None,
        "reason": "no Edge lease installed (no active lease)",
    }
    assert meta["settle"] == {
        "enabled": True,
        "pos_tol_m": 0.01,  # 兜底值（配置未给 server.rpent.settle 时生效；部署值见 edge.yml）
        "rot_tol_rad": 0.05,
        "joint_tol_rad": 0.05,
        "gripper_tol": 0.05,
        "max_sample_age_s": 0.5,
        "timeout_s": 5.0,
        "max_timeout_s": 90.0,  # 逐次覆盖的上限（客户端 HTTP 超时 120s）
        "target_wait_s": 1.0,  # 增量下发后等「命令落地」的上限（pose_target 跃迁）
        "dwell_s": 0.5,  # 判到位后再多等一小段才回执（回读可能领先物理）
        "gripper_dwell_s": 0.0,  # 夹爪目标零阶保持、到达即静止：不等 dwell
        "grasp_gap": 0.02,  # 停在它以上的开合度缺口 = 夹住 / 受阻
        "gripper_blocked_s": 0.1,  # 被挡住的夹爪停这么久就收尾，不空转到 stall_s
        "image_source": "native",
        "dry_run": False,  # 启动自检：dry-run 的节点会回 sent: false / reached: null
        "action_layout": None,
    }
    assert meta["cartesian_dim_per_arm"] == 7
    assert meta["pose_frame"] == "fk"  # 读（位姿观测）与写（笛卡尔动作）必须同系
    assert meta["tcp_offset"] is None  # 非 TCP 位姿系：不给偏移（帧名与数值同源）

    install_lease(leases, "ls_meta")
    assert service.call("env.get_env_meta")["lease"]["satisfied"] is True


def test_lease_satisfied_means_usable_not_merely_resolved():
    """``satisfied`` = 现在调写方法能过，不只是“解析出了 id”。

    pinned ``lease_id`` 但租约未安装时：旧语义会给 ``satisfied: true``（但调用时照样 ``kind=lease``）
    ——这个洞会被 RPent 的启动自检当成“可以跑”，故改成反映“可用”并给 ``reason``。
    """
    adapter = FakeAdapter()
    leases = LeaseManager()
    cfg = {**BASE_CFG, "server": {**BASE_CFG["server"], "rpent": {"lease_id": "ls_pinned"}}}
    service = RpentService(FakeNode(adapter, {}), None, leases=leases, base_cfg=cfg)

    lease = service.call("env.get_env_meta")["lease"]
    assert lease["lease_id"] == "ls_pinned" and lease["source"] == "pinned"
    assert lease["satisfied"] is False and "not installed" in lease["reason"]
    with pytest.raises(RpentError) as excinfo:  # 自检与实际行为一致
        service.call("env.get_robot_state")
    assert excinfo.value.kind == "lease"

    install_lease(leases, "ls_pinned")
    lease = service.call("env.get_env_meta")["lease"]
    assert lease["satisfied"] is True and lease["state"] == "active" and lease["reason"] is None


def test_dry_run_never_sends_write_primitives_or_reset():
    """安全回归：``dry_run`` 下控制、复位和数采命令都**不下发**（真机与 collector 不动）。

    旧实现：写原语直接下发、``env.reset_home`` 照样打命令通道，而回执又声称 ``reason: dry_run``
    ——“以为不会动但会动”。
    """
    service, adapter = layout_service(dry_run=True, pose_dim=6, pose=default_pose())
    commands = service._commands

    move = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    move_abs = service.call("env.translate_world", kwargs={"arm": "left", "delta_xyz": [0.02, 0.0, 0.0]})
    absolute_pose = service.call("env.move_to", kwargs={"arm": "left", "target": [0.2, 0, 0.3], "rpy": [0, 0, 0]})
    rotate = service.call("env.rotate_tool", kwargs={"delta_rpy": [0.0, 0.0, 0.1]})
    gripper = service.call("env.set_gripper", kwargs={"open": False})
    recover = service.call("env.recover_joint_posture", kwargs={"reason": "slip"})
    reset = service.call("env.reset_home")
    capture_start = service.call(
        "env.capture_episode_start",
        kwargs={
            "operator": "Alice",
            "task_name": "task",
            "runtime_context": {"log_path": "/rpent/run.log"},
        },
    )
    capture_end = service.call("env.capture_episode_end")

    for receipt in (move, move_abs, absolute_pose, rotate, gripper, recover, reset, capture_start, capture_end):
        assert receipt["dry_run"] is True and receipt["sent"] is False
        assert receipt["reached"] is None and receipt["reason"] == "dry_run"
    assert capture_start["recording"] is False
    assert move["target"].shape == (14,) and gripper["target"].shape == (2,)  # 数值仍可核对
    assert adapter.rollout_calls == [] and adapter.reset_calls == 0  # 一帧都没下发
    assert commands.calls == []  # env.reset_home 也没打命令通道


def test_dry_run_guard_blocks_any_missed_push():
    """兜底：若将来有路径绕过早返回，``_push_qpos`` 响亮报错而不是默默把机器人动了。"""
    service, adapter = layout_service(dry_run=True)
    with pytest.raises(RpentError) as excinfo:
        service._push_qpos(np.zeros(14, dtype=np.float32), ActionSpace.JOINT)
    assert excinfo.value.kind == "state" and "dry_run" in str(excinfo.value)
    assert adapter.rollout_calls == []


def test_rollout_actions_submits_two_arms_as_one_atomic_group(env):
    service, _node, adapter, _leases, _commands = env
    assert service.call("env.get_env_meta")["action_group"]["supported"] is True
    assert service.call("env.get_env_meta")["action_group"]["waits_for_arrival"] is True
    actions = [
        {"executor": "arm/left", "layout": "joint", "values": [0.1] * 6},
        {"executor": "arm/right", "layout": "pose_delta", "values": [0.01, 0, 0, 0, 0, 0]},
    ]
    result = service.call(
        "env.rollout_actions", kwargs={"actions": actions, "command_id": "both-arms", "settle": False}
    )
    assert result["sent"] is True and result["execution_status"] == "applied"
    assert result["reached"] is None and result["reason"] == "settle disabled"
    assert result["command_status"] == "completed"
    assert adapter.group_calls == [actions] and adapter.rollout_calls == []
    assert (
        service.call("env.rollout_actions", kwargs={"actions": actions, "command_id": "both-arms", "settle": False})
        == result
    )
    assert len(adapter.group_calls) == 1


def test_rollout_actions_rejects_invalid_group_before_dispatch(env):
    service, _node, adapter, _leases, _commands = env
    actions = [
        {"executor": "arm/left", "layout": "joint", "values": [0] * 6},
        {"executor": "arm/left", "layout": "gripper", "values": [1]},
    ]
    with pytest.raises(RpentError) as excinfo:
        service.call("env.rollout_actions", kwargs={"actions": actions})
    assert excinfo.value.kind == "argument" and adapter.group_calls == []


def test_rollout_actions_dry_run_and_teleop_refusal(env):
    service, _node, adapter, _leases, _commands = env
    actions = [{"executor": "arm/right", "layout": "gripper", "values": [0]}]
    service._dry_run = True
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["dry_run"] is True and result["sent"] is False and adapter.group_calls == []
    service._dry_run = False
    adapter.refuse = True
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["ok"] is False and result["execution_status"] == "rejected"
    assert adapter.group_calls == []


def test_rollout_actions_rpc_envelope_for_dual_arm(client, env):
    _service, _node, adapter, _leases, _commands = env
    response = client.post(
        "/call",
        json={
            "method": "env.rollout_actions",
            "args": [],
            "kwargs": {
                "command_id": "group-over-rpc",
                "settle": False,
                "actions": [
                    {"executor": "arm/left", "layout": "gripper", "values": [0]},
                    {"executor": "arm/right", "layout": "joint", "values": [0.1] * 6},
                ],
            },
        },
    )
    assert response.status_code == 200
    result = response.json()
    assert result["ok"] is True and result["result"]["execution_status"] == "applied"
    assert len(adapter.group_calls) == 1 and adapter.rollout_calls == []


def test_rollout_actions_settles_mixed_arms_only_after_both_reach():
    joint_target = default_qpos().copy()
    joint_target[:6] = 0.1
    pose_target = default_pose().copy()
    pose_target[6] += 0.1

    def frame(left, right):
        joints = default_qpos().copy()
        joints[:6] = left
        pose = default_pose().copy()
        pose[6] = right
        return make_obs(
            qpos=joints,
            action=np.zeros(12),
            joint_target=joint_target,
            pose=pose,
            pose_target=pose_target,
        )

    service, adapter = settle_service(
        frames=[frame(0, 0.4), frame(0.1, 0.4), frame(0.1, 0.5)],
        settle={"dwell_s": 0, "timeout_s": 0.2, "stall_s": 0.1},
    )
    actions = [
        {"executor": "arm/left", "layout": "joint", "values": [0.1] * 6},
        {"executor": "arm/right", "layout": "pose_delta", "values": [0.1, 0, 0, 0, 0, 0]},
    ]
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["sent"] is True and result["reached"] is True
    assert result["executors"]["arm/left"]["within_tolerance"] is True
    assert result["executors"]["arm/right"]["within_tolerance"] is True
    assert result["executors"]["arm/right"]["space"] == "pose"
    assert adapter.group_calls == [actions]


def test_rollout_actions_waits_for_its_joint_target_before_settling():
    """An Edge frame published after the ACK can still carry the previous robot target."""
    target = np.array([-1.562, 0.866, -0.759, 0, 0.72, 0, 1.564, 0.866, -1.0609, 0, 0.85, 1.553343])
    old = np.zeros(12)
    service, adapter = settle_service(
        frames=[
            make_obs(qpos=old, action=old),
            make_obs(qpos=np.full(12, 0.2), action=target),
            make_obs(qpos=target, action=target),
        ],
        settle={"dwell_s": 0, "timeout_s": 0.1, "stall_s": 0.02, "target_wait_s": 0.05},
    )
    actions = [
        {"executor": "arm/left", "layout": "joint", "values": target[:6].tolist()},
        {"executor": "arm/right", "layout": "joint", "values": target[6:].tolist()},
    ]

    result = service.call("env.rollout_actions", kwargs={"actions": actions})

    assert result["reached"] is True
    assert all(detail["within_tolerance"] for detail in result["executors"].values())
    assert adapter.group_calls == [actions]


def test_rollout_actions_does_not_settle_against_an_old_joint_target():
    old = np.zeros(12)
    target = np.full(12, 0.5)
    service, _adapter = settle_service(
        frames=[make_obs(qpos=old, action=old)],
        settle={"target_wait_s": 0.005, "poll_s": 0.001},
    )
    actions = [{"executor": "arm/left", "layout": "joint", "values": target[:6].tolist()}]

    result = service.call("env.rollout_actions", kwargs={"actions": actions})

    assert result["reached"] is None
    assert result["reason"] == "applied action group targets unavailable"


def test_new_edge_motion_interrupts_previous_group_settle():
    target = default_qpos().copy()
    target[:6] += 0.2
    frame = make_obs(qpos=default_qpos(), action=default_qpos(), joint_target=target)
    service, adapter = settle_service(frames=[frame], settle={"timeout_s": 0.2, "dwell_s": 0.1})
    original_probe = service._group_motion_sample
    submitted = False

    def probe(targets):
        nonlocal submitted
        if not submitted:
            submitted = True
            replacement = [{"executor": "arm/right", "layout": "gripper", "values": [0.4]}]
            newer = service.call("env.rollout_actions", kwargs={"actions": replacement, "settle": False})
            assert newer["sent"] is True
        return original_probe(targets)

    service._group_motion_sample = probe
    first = [{"executor": "arm/left", "layout": "joint", "values": target[:6].tolist()}]
    result = service.call("env.rollout_actions", kwargs={"actions": first})
    assert result["reached"] is False and result["interrupted"] is True
    assert len(adapter.group_calls) == 2


def test_rollout_actions_reports_unreached_arm_and_timeout():
    joint_target = default_qpos().copy()
    joint_target[:6] = 0.1
    frame = make_obs(qpos=default_qpos(), action=joint_target, pose=default_pose(), pose_target=default_pose())
    service, adapter = settle_service(frames=[frame], settle={"dwell_s": 0, "timeout_s": 0.01, "stall_s": 1})
    actions = [
        {"executor": "arm/left", "layout": "joint", "values": [0.1] * 6},
        {"executor": "arm/right", "layout": "pose_delta", "values": [0, 0, 0, 0, 0, 0]},
    ]
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["reached"] is False and result["timeout"] is True
    assert result["executors"]["arm/left"]["within_tolerance"] is False
    assert result["executors"]["arm/right"]["within_tolerance"] is True
    assert len(adapter.group_calls) == 1


def test_rollout_actions_requires_post_commit_target_and_fresh_feedback():
    actions = [{"executor": "arm/left", "layout": "joint", "values": [0.1] * 6}]
    frame = make_obs(qpos=default_qpos(), pose=default_pose(), pose_target=default_pose())
    service, _adapter = settle_service(frames=[frame])
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["reached"] is None and result["reason"] == "applied action group targets unavailable"

    frame[KEY_ACTION] = rpent_state(default_qpos())
    service, _adapter = settle_service(frames=[frame], settle={"max_sample_age_s": 0.01})
    service._view._node.frame_manager = StalledFrameManager(frame)
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["ok"] is False and result["reached"] is None


def test_rollout_actions_gripper_blocked_uses_gripper_tolerance():
    frame = make_obs(qpos=default_qpos(), gripper=[0.25, 0.75], action=default_qpos())
    frame[KEY_ACTION] = rpent_state(default_qpos(), [0.0, 0.75])
    frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
    service, adapter = settle_service(
        frames=[frame],
        settle={"timeout_s": 0.1, "stall_s": 1, "gripper_blocked_s": 0.005, "poll_s": 0.001},
    )
    actions = [{"executor": "arm/left", "layout": "gripper", "values": [0]}]
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["reached"] is False and result["gripper_blocked"] is True
    assert result["executors"]["arm/left"]["final_err_opening"] == pytest.approx(0.25)
    assert len(adapter.group_calls) == 1


def test_rollout_actions_requires_new_feedback_after_target_snapshot():
    frame = make_obs(qpos=default_qpos(), action=default_qpos())

    class OneUpdateFrameManager:
        def __init__(self):
            self.revision = 1

        def latest_versioned(self):
            return self.revision, frame

        def latest(self):
            return frame

        def wait_for_update(self, after_revision, timeout=None):
            if self.revision == 1:
                self.revision = 2
            return self.revision, frame

    service, adapter = settle_service(frames=[frame], settle={"max_sample_age_s": 0.01, "poll_s": 0.001})
    service._view._node.frame_manager = OneUpdateFrameManager()
    actions = [{"executor": "arm/left", "layout": "joint", "values": default_qpos()[:6].tolist()}]
    result = service.call("env.rollout_actions", kwargs={"actions": actions})
    assert result["reached"] is False and result["stale_observation"] is True
    assert len(adapter.group_calls) == 1


def test_settle_status_exposes_dry_run_for_startup_checks():
    """自描述能看出节点处于 dry-run（否则 agent 只会在 ``reached: null`` 里打转）。"""
    service, _adapter = layout_service(dry_run=True)
    assert service.settle_status()["dry_run"] is True
    assert service.settle_status()["action_layout"] == LAYOUT_RPENT_DUAL_FRANKA


def test_settle_override_timeout_is_capped_at_max():
    """逐次覆盖也封顶：超了会把结构化回执变成客户端 HTTP 超时异常。"""
    service, _adapter = settle_service(frames=[make_obs(qpos=default_qpos(), pose=default_pose())])
    assert service._settle_config.with_override({"timeout_s": 500.0}).timeout_s == 90.0
    assert service._settle_config.timeout_s == 0.05  # 部署配置本身不受影响


def test_settle_receipt_carries_effective_tolerances():
    """回执带生效容差：agent 自己区分“还差一点”（final_err 接近 tol）与“受阻”（stalled）。"""
    service, _adapter = delta_service(settle={"stall_s": 0.005, "timeout_s": 5.0})
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["stalled"] is True
    assert result["settle_pos_tol"] == 0.005 and result["settle_rot_tol"] == 0.05
    assert result["final_err"] > result["settle_pos_tol"]  # 模型可据此判“还没到 / 撞住了”


def test_settle_judges_position_and_rotation_separately():
    """位置与姿态**分别**比容差（不把米和弧度混进一个阈值）。

    回归：旧实现拿 ``max(位置, 姿态)`` 去比 ``pos_tol``（米），姿态容差被压成 0.005 rad，
    ``rot_tol`` 形同虚设 → 姿态差 0.03 rad（本应在 0.05 内）也会永远判不到。
    """
    service, _adapter = settle_service(frames=[make_obs(qpos=default_qpos(), pose=default_pose())] * 20)
    target = rpent_pose_target(default_pose())  # 每臂 [xyz(3), rpy(3), 夹爪(1)]
    target[0] += 0.002  # 位置差 2mm ≤ pos_tol 5mm
    target[3] += 0.03  # 姿态差 0.03 rad ≤ rot_tol 0.05

    service._dispatch_motion(np.zeros(2), layout="gripper")
    receipt = service._settle_action(target, [0, 1], ActionSpace.POSE)
    assert receipt["reached"] is True
    assert receipt["final_err_m"] == pytest.approx(0.002, abs=1e-5)
    assert receipt["final_err_rad"] == pytest.approx(0.03, abs=1e-5)
    assert receipt["final_err"] == pytest.approx(0.03, abs=1e-5)  # 主误差 = 两者较大者


def test_settle_receipt_reports_per_unit_errors_for_joint_space():
    """关节空间只回 ``final_err_rad``（``final_err_m`` 为 None）：不拿位置量纲去比关节。"""
    service, _adapter = settle_service(frames=[make_obs(qpos=default_qpos(), pose=default_pose())] * 20)
    service._dispatch_motion(np.zeros(2), layout="gripper")
    receipt = service._settle_action(rpent_state(default_qpos() + 0.001), [0, 1], ActionSpace.JOINT)

    assert receipt["final_err_m"] is None
    assert receipt["final_err_rad"] == pytest.approx(0.001, abs=1e-5)


def test_default_tolerances_absorb_mit_steady_state_error():
    """包内**兜底**容差（位置 1cm / 姿态 0.05rad）能吸收 MIT 的静态误差：0.03 rad 算到位。

    部署值在 ``edge.yml``（当前 4cm / 0.4rad ≈ 23°，按现场 final_err 平台值标定）；本用例没给
    ``server.rpent.settle``，走的就是 ``SettleConfig`` 的兜底值。

    底层只有 P/D，未补偿（无前馈 / 参数未标定）时“设定什么关节就是什么关节”不成立——容差小于
    残余误差时 ``reached`` 永远不成立，每个写原语都会走满 ``stall_s`` / ``timeout_s``（agent 看到「全 stalled」）。
    """
    adapter = FakeAdapter()
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    service = RpentService(node, StubCommands(), leases=LeaseManager(), base_cfg=BASE_CFG)

    service._dispatch_motion(np.zeros(2), layout="gripper")
    receipt = service._settle_action(rpent_state(default_qpos() + 0.03), [0, 1], ActionSpace.JOINT)
    assert receipt["reached"] is True and "stalled" not in receipt
    status = service.settle_status()
    assert status["pos_tol_m"] == 0.01 and status["rot_tol_rad"] == 0.05  # 自描述能看出当前标定值


def test_native_image_source_returns_full_resolution_frames():
    """默认 ``image_source: native``：直读 adapter 原图 + 同一拍状态（RPent 原样落盘并内联）。"""
    adapter = FakeAdapter()
    native = np.zeros((480, 640, 3), dtype=np.uint8)
    native[..., 0] = 7
    adapter.observe = lambda: {
        KEY_QPOS: rpent_state(),
        KEY_POSE: default_pose(),
        f"{CAMERA_PREFIX}cam_head": jpeg(native),
    }
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))  # 缓存是 4x5
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, None, leases=leases, base_cfg=BASE_CFG)

    obs = service.call("env.get_observation")
    assert obs["image_source"] == "native"
    assert obs["raw_camera_frames"]["cam_head"].shape == (480, 640, 3)
    assert obs["states"].shape == (14,)


def test_observation_falls_back_to_preview_when_adapter_has_no_frame():
    """读不到原图（瞬态无帧 / 机器人忙）→ 回落缓存，不把 RPC 搞挂。"""
    adapter = FakeAdapter()  # observe() → None
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, None, leases=leases, base_cfg=BASE_CFG)

    obs = service.call("env.get_observation")
    assert obs["image_source"] == "preview"
    assert obs["raw_camera_frames"]["cam_head"].shape == (4, 5, 3)
    assert obs["states"].shape == (14,)


def test_preview_image_source_skips_native_read():
    """``image_source: preview`` → 不碰 adapter（省带宽 / 省机器人一次 HTTP）。"""
    adapter = FakeAdapter()
    calls = {"observe": 0}

    def _observe():
        calls["observe"] += 1
        return {f"{CAMERA_PREFIX}cam_head": jpeg(np.zeros((480, 640, 3), dtype=np.uint8))}

    adapter.observe = _observe
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    cfg = {"server": {"rpent": {"image_source": "preview"}}}
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, None, leases=leases, base_cfg=cfg)

    obs = service.call("env.get_observation")
    assert obs["image_source"] == "preview" and calls["observe"] == 0
    assert obs["raw_camera_frames"]["cam_head"].shape == (4, 5, 3)


def test_chunk_step_frames_stay_on_preview_cache():
    """动作块逐帧观测面向 VLA（不喂 LLM）→ 走缓存，不逐帧拉原图。"""
    adapter = FakeAdapter()
    calls = {"observe": 0}

    def _observe():
        calls["observe"] += 1
        return {f"{CAMERA_PREFIX}cam_head": jpeg(np.zeros((480, 640, 3), dtype=np.uint8))}

    adapter.observe = _observe
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, None, leases=leases, base_cfg=BASE_CFG)

    result = service.call(
        "env.chunk_step", args=(np.stack([rpent_state(), rpent_state()]),), kwargs={"return_all_frames": True}
    )
    assert len(result["observation"]) == 2
    assert all(frame["image_source"] == "preview" for frame in result["observation"])
    assert calls["observe"] == 0


def test_camera_meta_reports_native_size_and_artifact_safe_names():
    """相机名必须是合法 artifact 基名（无 ``.`` / ``/``），且原生分辨率单独声明。"""
    adapter = FakeAdapter()
    service = RpentService(FakeNode(adapter, {}), None, leases=LeaseManager(), base_cfg=BASE_CFG)
    cameras = service.call("env.get_camera_meta")

    assert cameras["cameras"] == {"cam_head": [640, 480]}
    assert cameras["observation_image_size"] == [640, 480]  # 观测图给原图
    assert cameras["image_size"] == [320, 240]  # WebRTC / 预览缓存仍是降采样
    for name in cameras["agent_observation"]["inline_cameras"]:
        assert "." not in name and "/" not in name


def test_robot_state_has_per_arm_blocks_with_quat_tcp_pose():
    """P1-4：``env.get_robot_state`` 除扁平字段外再给每臂块（RPent 机器人包的期望形态）。"""
    service, _adapter = settle_service(frames=[make_obs(qpos=default_qpos(), pose=default_pose())])
    state = service.call("env.get_robot_state")

    left = state["left_arm"]
    assert np.allclose(left["arm_joint_position"], rpent_state()[:7])  # 每臂「关节 6 + 夹爪」
    assert left["gripper_open"] is False  # 左夹爪 0.25 < 0.5
    assert state["right_arm"]["gripper_open"] is True  # 右夹爪 0.75 ≥ 0.5
    # tcp_pose = [x, y, z, qx, qy, qz, qw]（与 RPent 的 Rotation.from_quat 同约定）
    tcp = left["tcp_pose"]
    assert tcp.shape == (7,) and np.allclose(tcp[:3], default_pose()[:3])
    assert np.isclose(np.linalg.norm(tcp[3:]), 1.0)
    assert np.allclose(tcp[3:], matrix_to_quat(rpy_to_matrix(default_pose()[3:6])), atol=1e-9)


def test_robot_state_omits_tcp_pose_without_pose_observation():
    """没有位姿观测时不给假的 ``tcp_pose``（宁可缺字段，不给错数据）。"""
    service, _adapter = settle_service(frames=[make_obs(qpos=default_qpos())], pose_dim=0)
    state = service.call("env.get_robot_state")
    assert "tcp_pose" not in state["left_arm"] and state["left_arm"]["gripper_open"] is False


def test_translate_tool_blocks_until_reached():
    """P0-2：下发后阻塞到到位（RPent 紧接着 dump_state，不能读到未动的那一帧）。

    帧从**有状态**假机器人渲染：``pose_delta`` 真的改它的目标，实测位姿按限速跟踪——所以这里同时
    验证了「下发 → 目标落地 → 等到位」全链路（含 ``observations/pose_target`` 当参考）。
    """
    service, adapter = delta_service(track=True, track_step=0.005)

    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})

    assert adapter.rollout_calls  # 确实下发了
    assert result["reached"] is True
    assert result["final_err"] <= 0.005  # 位置容差
    assert 0.0 <= result["elapsed_s"] < 1.0
    assert "stalled" not in result and "timeout" not in result


def test_translate_tool_reports_not_applied_when_target_never_moves():
    """机器人目标位姿一直不动（命令没落地 / 目标区不可用）→ ``reached: null`` + ``not_applied``。

    绝不能用「下发前拿到的旧目标」当参考——那会把「实测本就在旧目标附近」误判成到位。
    """
    adapter = FakeAdapter()
    adapter.apply_delta = False  # 机器人收到增量但目标没动（命令被丢弃 / 进程忙）
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(
        FakeNode(adapter),
        StubCommands(),
        leases=leases,
        base_cfg={**BASE_CFG, "server": {"rpent": {"settle": {"target_wait_s": 0.01}}}},
    )

    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})

    assert result["reached"] is None and result["execution_status"] == "rejected"
    assert result["command_id"] and result["ok"] is False


def test_translate_tool_flags_base_changed_when_target_moves_elsewhere():
    """目标位姿被第三方改动（遥操作接管 / CLI 直控）→ 回执标 ``base_changed``，不当成自己的增量结果。"""
    adapter = FakeAdapter()
    # 并发改动：本层下发的增量落到目标上时，目标已另外被推了 +5cm（y 方向，远超容差）
    adapter.target_shift = np.array([0.0, 0.05, 0.0, 0.0, 0.0, 0.0] * 2)
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(FakeNode(adapter), StubCommands(), leases=leases, base_cfg=BASE_CFG)

    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.01, 0.0, 0.0], "settle": False})

    assert result["base_changed"] is True
    # 回执里的目标仍是**机器人实际的目标**（第三方改动后的），不是我们预测的那个
    target = np.asarray(result["target"])
    assert target[1] == pytest.approx(0.25)  # 左臂 y：0.2 + 第三方 0.05
    assert target[8] == pytest.approx(0.55)  # 右臂 y：0.5 + 第三方 0.05
    assert target[9] == pytest.approx(0.61)  # 右臂 z：0.6 + 自己的 1 cm（前进 = 基座 +z）


def test_translate_tool_reports_timeout_when_never_reached():
    """目标已落地但机械臂一直不动 → 超时回 ``reached: false`` + ``timeout``（不谎报到位）。"""
    service, _adapter = delta_service(settle={"stall_s": 10.0})  # 不触发停滞，先撞超时
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is False and result["timeout"] is True
    assert result["final_err"] > 0.005 and result["settle_timeout_s"] == 0.05


def test_translate_tool_reports_stall_early():
    """误差在 ``stall_s`` 内没改善 → 提前回 ``stalled``（撞到东西 / 力不足）。"""
    service, _adapter = delta_service(settle={"stall_s": 0.005, "timeout_s": 5.0})
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is False and result["stalled"] is True
    assert result["elapsed_s"] < 1.0  # 不是等满 timeout


def test_settle_reports_null_when_robot_has_no_pose():
    """机器人不提供位姿（``pose_dim = 0``）→ ``reached: null`` + 原因（不谎报）。"""
    service, _adapter = settle_service(
        frames=[make_obs(qpos=default_qpos())] * 20, pose_dim=0, settle={"enabled": True}
    )
    target = np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    service._dispatch_motion(np.zeros(2), layout="gripper")
    receipt = service._settle_action(target, [0, 1], ActionSpace.POSE)
    assert receipt["reached"] is None and "observations/pose" in receipt["reason"]


def test_settle_disabled_reports_null():
    """``settle.enabled: false`` → 不阻塞，``reached: null``（调用方自己轮询）。"""
    service, _adapter = delta_service(settle={"enabled": False})
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is None and result["reason"] == "settle disabled"
    assert result["target_source"] == "pose_target"  # 不等到位也照样回机器人侧的目标


def test_settle_per_call_override_can_disable_waiting():
    """逐次 ``settle=False`` → 不阻塞、``reached: null``（长程脚本想自己轮询时用）。"""
    service, _adapter = delta_service()
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0], "settle": False})
    assert result["reached"] is None and result["reason"] == "settle disabled"


def test_settle_per_call_override_shortens_timeout_and_tolerance():
    """逐次覆盖单项：``timeout_s`` 更短先撞超时；``pos_tol`` 更宽则立刻算到位。"""
    service, _adapter = delta_service(settle={"stall_s": 10.0, "timeout_s": 5.0})
    hard = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0], "settle": {"timeout_s": 0.001}})
    assert hard["reached"] is False and hard["timeout"] is True
    assert hard["settle_timeout_s"] == pytest.approx(0.001) and hard["elapsed_s"] < 1.0

    service, _adapter = delta_service()
    loose = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0], "settle": {"pos_tol": 1.0}})
    assert loose["reached"] is True and loose["settle_timeout_s"] == 0.05  # 未覆盖的仍取部署配置


def test_settle_per_call_override_rejects_bad_type():
    """``settle`` 传非法类型 → ``kind=invalid_params``（不静默当默认值）。"""
    service, _adapter = delta_service()
    with pytest.raises(RpentError) as excinfo:
        service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0], "settle": "fast"})
    assert excinfo.value.kind == "invalid_params" and "settle" in str(excinfo.value)


def test_settle_dwells_after_reaching():
    """判到位后再**多等一小段**（``dwell_s``）才回执：回读领先物理时「命令生效」≠「动作完成」。"""
    service, _adapter = delta_service(track=True, track_step=0.005, settle={"dwell_s": 0.2, "timeout_s": 1})
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is True
    assert result["settle_dwell_s"] == pytest.approx(0.2)
    assert result["elapsed_s"] >= 0.2  # 判到位那一刻之后还有 dwell（elapsed 含它）


def test_settle_dwell_defaults_to_deployment_value():
    """``settle`` 没写 ``dwell_s`` → 取 ``SettleConfig`` 兜底（0.5s）：不写配置也有「等一小会」的行为。"""
    from motrix_edge.server.rpent.settle import SettleConfig

    service, _adapter = delta_service(
        track=True, track_step=0.005, settle={"dwell_s": SettleConfig().dwell_s, "timeout_s": 1}
    )
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is True and result["settle_dwell_s"] == pytest.approx(0.5)
    assert result["elapsed_s"] >= 0.5


def test_settle_dwell_can_be_disabled_per_call():
    """逐次 ``settle={"dwell_s": 0}`` 关掉额外等待（流式 / 自己轮询观测的场景）。"""
    service, _adapter = delta_service(track=True, track_step=0.005, settle={"dwell_s": 0.0})
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is True and result["settle_dwell_s"] == 0.0
    assert result["elapsed_s"] < 0.3


def test_settle_dwell_applies_only_when_reached():
    """只有「判到位」才 dwell：超时 / 停滞不额外等（失败已经花了时间，白等只会让 agent 更慢看到失败）。"""
    service, _adapter = delta_service(settle={"dwell_s": 1.0, "stall_s": 10.0, "timeout_s": 0.05})
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0.02, 0.0, 0.0]})
    assert result["reached"] is False and result["timeout"] is True
    assert result["settle_dwell_s"] == pytest.approx(1.0)  # 生效值照回（agent 能看出配置）
    assert result["elapsed_s"] < 1.0  # 但没真花这 1s


def test_set_gripper_waits_for_gripper_to_close():
    """``set_gripper`` 也等到位：状态向量（``observations/qpos``）的夹爪槽走到目标值。

    开合度也一样等（不是只对 ``open`` / ``close`` 两个端点生效）。
    """
    open_frames = [make_obs(qpos=default_qpos(), gripper=[1.0, 1.0], pose=default_pose())]
    closed_frames = [make_obs(qpos=default_qpos(), gripper=[0.0, 0.0], pose=default_pose()) for _ in range(20)]

    service, _adapter = settle_service(frames=open_frames + closed_frames)
    result = service.call("env.set_gripper", kwargs={"open": False})
    assert result["reached"] is True and result["final_err"] <= 0.05
    assert result["target"][0] == pytest.approx(0.0) and result["target"][1] == pytest.approx(0.0)

    half_frames = [make_obs(qpos=default_qpos(), gripper=[1.0, 1.0], pose=default_pose())]
    half_frames += [make_obs(qpos=default_qpos(), gripper=[0.4, 0.4], pose=default_pose()) for _ in range(20)]
    service, _adapter = settle_service(frames=half_frames)
    result = service.call("env.set_gripper", kwargs={"open": 0.4})
    assert result["reached"] is True and result["final_err"] <= 0.05
    assert result["target"][0] == pytest.approx(0.4) and result["target"][1] == pytest.approx(0.4)


def test_recover_joint_posture_keeps_grippers():
    """P1-4：``recover_joint_posture`` = 关节回 home + **保持各夹爪当前开合**（不再整体回 home）。"""
    held = np.array([0.0, 1.0], dtype=np.float32)  # 左夹爪夹住、右夹爪张开
    frames = [make_obs(qpos=default_qpos(), gripper=held, pose=default_pose())]
    frames += [make_obs(qpos=np.zeros(12), gripper=held, pose=default_pose()) for _ in range(20)]

    service, adapter = settle_service(frames=frames)
    result = service.call("env.recover_joint_posture", kwargs={"reason": "slip"})

    target = np.asarray(result["target"])  # RPent 布局：每臂「关节 6 + 夹爪 1」
    assert adapter.reset_calls == 0  # 不再调 adapter.reset()
    assert np.allclose(target[:6], 0.0) and np.allclose(target[7:13], 0.0)  # 关节回 home
    assert target[6] == pytest.approx(0.0) and target[13] == pytest.approx(1.0)  # 夹爪保持
    joints, joint_layout = adapter.rollout_calls[-1]
    assert joint_layout == "joint+gripper" and np.allclose(joints_of(joints), 0.0)
    assert list(grippers_of(joints)) == pytest.approx([0.0, 1.0])
    assert result["gripper_preserved"] is True and result["reached"] is True
    assert result["source"] == "measured"  # 该帧没发布 action → 退实测，回执如实标注来源


def test_recover_joint_posture_does_not_wait_for_a_blocked_gripper():
    """夹着物体回 home：夹爪开合度匹配不上命令值，但夹爪本来就不由这次原语改 → 不参与到位判定。

    回归：把「夹爪没到命令值」当成「关节没回 home」，会让每次夹取后的归位都白等一个停滞窗口。
    """
    held = np.array([0.35, 1.0], dtype=np.float32)  # 左夹爪夹住物体（实测 0.35，目标 0）
    frames = [make_obs(qpos=default_qpos(), gripper=held, action=np.zeros(12), pose=default_pose())]
    frames += [make_obs(qpos=np.zeros(12), gripper=held, action=np.zeros(12), pose=default_pose()) for _ in range(20)]

    service, _adapter = settle_service(
        frames=frames, settle={"timeout_s": 1.0, "stall_s": 0.05, "dwell_s": 0, "joint_tol": 0.6}
    )
    result = service.call("env.recover_joint_posture", kwargs={"reason": "slip"})

    assert result["reached"] is True
    assert not result.get("gripper_blocked")


def test_reset_reports_blocked_gripper_when_reset_changes_its_target():
    """复位确实要改夹爪目标（夹住物体打不开）时，如实回 ``gripper_blocked``，不干等超时。"""
    held = np.array([0.35, 0.35], dtype=np.float32)
    open_gripper = np.array([1.0, 1.0], dtype=np.float32)  # 复位要打的 init_gripper
    before = make_obs(qpos=default_qpos(), gripper=held, action=np.zeros(12), pose=default_pose())
    frames = [before]
    # 复位后：关节已到 home、**目标夹爪 = 张开**，但实测仍卡在 0.35（被物体挡住打不开）
    for _ in range(20):
        frame = make_obs(qpos=np.zeros(12), gripper=held, pose=default_pose())
        frame[KEY_ACTION] = rpent_state(np.zeros(12), open_gripper)
        frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
        frames.append(frame)

    service, _adapter = settle_service(
        frames=frames,
        settle={"timeout_s": 5.0, "stall_s": 5.0, "dwell_s": 0, "gripper_blocked_s": 0.02},
    )
    result = service.call("env.reset_home")

    assert result["reached"] is False and result["gripper_blocked"] is True


def test_recover_joint_posture_keeps_target_gripper_not_measured():
    """``recover_joint_posture`` 的夹爪基座取目标（``action``），与 ``set_gripper`` 同源。

    拿实测当基座会把「上一条夹爪目标还没走完」的运动拽回实测值（MIT 下实测恒落后目标一个稳态
    误差）——“保持已夹持物”就保不住了；回执用 ``source`` 标注实际来源。
    """
    measured = np.asarray([0.25, 0.75], dtype=np.float32)  # 实测：左 0.25 / 右 0.75
    commanded = np.asarray([0.0, 1.0], dtype=np.float32)  # 目标：左闭合中 / 右张开
    frame = make_obs(qpos=default_qpos(), pose=default_pose())
    frame[KEY_QPOS] = rpent_state(default_qpos(), measured)
    frame[KEY_ACTION] = rpent_state(default_qpos(), commanded)
    frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()

    service, adapter = settle_service(frames=[frame])
    result = service.call("env.recover_joint_posture", kwargs={"reason": "slip", "settle": False})

    target = np.asarray(result["target"])  # RPent 布局：每臂「关节 6 + 夹爪 1」
    assert target[6] == pytest.approx(0.0) and target[13] == pytest.approx(1.0)  # 目标夹爪，非实测
    grippers, gripper_layout = adapter.rollout_calls[-1]
    assert gripper_layout == "joint+gripper" and list(grippers_of(grippers)) == pytest.approx(list(commanded))
    assert result["source"] == "target"


def test_recover_falls_back_to_adapter_reset_without_home():
    """adapter 没有 ``HOME['joint']`` 声明 → 退回 ``adapter.reset()`` 并在回执里标注（不静默换语义）。"""
    adapter = FakeAdapter()
    adapter.HOME = {}
    node = FakeNode(adapter, make_obs(qpos=default_qpos(), pose=default_pose()))
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, StubCommands(), leases=leases, base_cfg=BASE_CFG)
    result = service.call("env.recover_joint_posture")
    assert adapter.reset_calls == 1 and result["fallback"] == "adapter.reset()"
    assert result["gripper_preserved"] is False


# ---------------------------------------------------------------------------
# 感知与末端系动作（Phase D：get_object_position / look_at / space="ego"）
# ---------------------------------------------------------------------------


class StubDepth:
    """深度服务假件：直接回一条 ``/v1/depth`` 形状的回执（记录调用参数）。"""

    def __init__(self, body: dict | list[dict] | None = None):
        values = body if isinstance(body, list) else [body or {}]
        self.bodies = [dict(value) for value in values]
        self.calls: list[tuple] = []

    def depth(self, camera, u=0.5, v=0.5, lease_id=None):
        self.calls.append((camera, u, v))
        index = min(len(self.calls) - 1, len(self.bodies) - 1)
        return dict(self.bodies[index])


def depth_body(**overrides) -> dict:
    """一条「有坐标」的深度回执（按需覆盖成各失败路径）。"""
    body = {
        "camera": "cam_head",
        "u": 0.5,
        "v": 0.5,
        "u_px": 320,
        "v_px": 240,
        "depth_m": 0.75,
        "valid": True,
        "xyz_camera": [0.01, 0.02, 0.75],
        "xyz_world": [0.11, 0.32, 0.05],
        "frame": "world",
        "world": "left_base",
    }
    body.update(overrides)
    return body


def service_with_depth(depth, *, cfg: dict | None = None):
    """装一个带深度服务的 RPent 服务（租约已签发）→ ``(service, adapter)``。"""
    adapter = FakeAdapter()
    node = FakeNode(adapter)
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(node, StubCommands(), leases=leases, depth=depth, base_cfg=cfg or BASE_CFG)
    return service, adapter


def test_get_object_position_returns_world_coordinates() -> None:
    """归一化像素 → ``world`` 坐标：与 ``/v1/depth`` 同一份实现，帧名 / 别名一起给。"""
    depth = StubDepth(depth_body())
    service, _adapter = service_with_depth(depth)
    reply = service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.4})
    assert reply["ok"] is True and reply["available"] is True
    assert reply["xyz_world"] == [0.11, 0.32, 0.05]
    assert reply["xyz_camera"] == [0.01, 0.02, 0.75]
    assert (reply["frame"], reply["world"]) == ("world", "left_base")
    assert reply["kind"] is None and reply["reason"] is None
    assert depth.calls == [("cam_head", 0.5, 0.4)] * 5  # 五个不同缓存版本，坐标原样透传
    assert reply["sampling"]["accepted"] == 5


def test_get_object_position_averages_inliers_and_drops_invalid_and_outlier() -> None:
    """无深度帧不进候选，偏离主体 3D 簇过远的点被剔除，其余坐标与深度求均值。"""
    samples = [
        depth_body(xyz_world=[0.10, 0.20, 0.30], xyz_camera=[0.00, 0.00, 0.70], depth_m=0.70),
        depth_body(valid=False, depth_m=None, xyz_camera=None, xyz_world=None),
        depth_body(xyz_world=[0.11, 0.20, 0.30], xyz_camera=[0.01, 0.00, 0.71], depth_m=0.71),
        depth_body(xyz_world=[2.00, 2.00, 2.00], xyz_camera=[1.90, 1.80, 2.40], depth_m=2.40),
        depth_body(xyz_world=[0.09, 0.20, 0.30], xyz_camera=[-0.01, 0.00, 0.69], depth_m=0.69),
        depth_body(xyz_world=[0.10, 0.21, 0.30], xyz_camera=[0.00, 0.01, 0.70], depth_m=0.70),
    ]
    service, _adapter = service_with_depth(StubDepth(samples))

    reply = service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.5})

    assert reply["available"] is True
    assert np.allclose(reply["xyz_world"], [0.10, 0.2025, 0.30])
    assert np.allclose(reply["xyz_camera"], [0.00, 0.0025, 0.70])
    assert reply["depth_m"] == pytest.approx(0.70)
    assert reply["sampling"]["frames_observed"] == 6
    assert reply["sampling"]["candidates"] == 5
    assert reply["sampling"]["accepted"] == 4
    assert reply["sampling"]["rejected_invalid"] == 1
    assert reply["sampling"]["rejected_outlier"] == 1


def test_get_object_position_requires_enough_valid_samples() -> None:
    """观察窗口内有坐标但不足三份时不把单帧偶然值伪装成稳定结果。"""
    samples = [
        depth_body(xyz_world=[0.10, 0.20, 0.30]),
        depth_body(xyz_world=[0.11, 0.20, 0.30]),
        *[depth_body(valid=False, depth_m=None, xyz_camera=None, xyz_world=None) for _ in range(8)],
    ]
    service, _adapter = service_with_depth(StubDepth(samples))

    reply = service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.5})

    assert reply["available"] is False and reply["kind"] == "insufficient_samples"
    assert reply["xyz_world"] is None
    assert reply["sampling"]["frames_observed"] == 10
    assert reply["sampling"]["candidates"] == 2


def test_get_object_position_does_not_count_one_cached_frame_repeatedly() -> None:
    """深度源停更时等到短超时并返回样本不足，不能把同一缓存帧复制成五个候选。"""
    adapter = FakeAdapter()
    node = FakeNode(adapter)
    node.frame_manager = FrameManager()
    node.frame_manager.update({"frame": 1})
    leases = LeaseManager()
    install_lease(leases)
    depth = StubDepth(depth_body())
    cfg = {
        **BASE_CFG,
        "server": {"rpent": {"object_position": {"samples": 5, "min_samples": 3, "max_frames": 10, "timeout_s": 0.01}}},
    }
    service = RpentService(node, StubCommands(), leases=leases, depth=depth, base_cfg=cfg)

    reply = service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.5})

    assert reply["available"] is False and reply["kind"] == "insufficient_samples"
    assert reply["sampling"]["frames_observed"] == 1
    assert len(depth.calls) == 1


@pytest.mark.parametrize(
    "overrides,kind",
    [
        ({"valid": False, "depth_m": None, "xyz_camera": None, "xyz_world": None}, "no_depth"),
        ({"xyz_camera": None, "xyz_world": None}, "uncalibrated"),
        ({"xyz_world": None}, "no_pose"),
    ],
)
def test_get_object_position_separates_failure_kinds(overrides: dict, kind: str) -> None:
    """三种「没答案」必须分得开：没有深度 / 未标定 / 腕相机缺同拍位姿（agent 处置方式不同）。"""
    service, _adapter = service_with_depth(StubDepth(depth_body(**overrides)))
    reply = service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.5})
    assert reply["ok"] is True  # 调用本身成功，只是这个点没答案（不逼 agent 走重试分支）
    assert reply["available"] is False and reply["kind"] == kind and reply["reason"]


def test_get_object_position_maps_depth_failures_to_rpent_kinds() -> None:
    """深度服务报「无深度」→ ``kind=not_found``，不被包成 internal。"""

    class FailingDepth:
        def depth(self, camera, u=0.5, v=0.5, lease_id=None):
            raise DepthError("no depth for camera 'cam_head'", code=ErrorCode.NOT_FOUND)

    service, _adapter = service_with_depth(FailingDepth())
    with pytest.raises(RpentError) as excinfo:
        service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.5})
    assert excinfo.value.kind == "not_found"


def test_get_object_position_rejects_pixel_coordinates() -> None:
    """只收归一化坐标：给了像素值（>1）要明确报错，不能当成归一化截断。"""
    service, _adapter = service_with_depth(StubDepth(depth_body()))
    with pytest.raises(RpentError) as excinfo:
        service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 320, "y": 240})
    assert excinfo.value.kind == "argument"


def test_get_object_position_without_depth_service() -> None:
    """没注入深度服务 → ``unavailable``（而不是 500）。"""
    adapter = FakeAdapter()
    leases = LeaseManager()
    install_lease(leases)
    service = RpentService(FakeNode(adapter), StubCommands(), leases=leases, base_cfg=BASE_CFG)
    with pytest.raises(RpentError) as excinfo:
        service.call("env.get_object_position", kwargs={"camera": "cam_head", "x": 0.5, "y": 0.5})
    assert excinfo.value.kind == "unavailable"


def test_look_at_points_tool_axis_without_roll(env) -> None:
    """``look_at``：位置不动、工具轴（``+z``）指向目标、``roll ≡ 0``。"""
    service, _node, adapter, *_ = env
    pose = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0]
    adapter.pose_target = rpent_pose_target(pose)
    adapter.pose = np.asarray(pose, dtype=np.float32)
    reply = service.call("env.look_at", kwargs={"arm": "left", "target": [0.1, 1.2, 0.3], "settle": False})
    rpy = np.asarray(reply["target"], dtype=np.float64).reshape(-1)[3:6]
    assert rpy[0] == 0.0, "look_at 必须是无 roll 的规范解"
    assert np.allclose(rpy_to_matrix(rpy) @ np.array([0.0, 0.0, 1.0]), [0.0, 1.0, 0.0], atol=1e-6)
    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose", "look_at 下发的是**绝对** pose 目标"
    assert np.allclose(pushed[0:3], [0.1, 0.2, 0.3]), "位置不能被 look_at 改动"
    assert reply["turned_deg"][0] > 60.0 and reply["large_rotation"] is True
    assert reply["base_source"] == "pose_target" and reply["pointing_axis"] == "+z"


def test_look_at_uses_measured_pose_when_asked(env) -> None:
    """``keep="measured"``：姿态绕**实测**所在的位置转（回执如实标注 ``base_source``）。"""
    service, _node, adapter, *_ = env
    adapter.pose_target = rpent_pose_target([0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0])
    adapter.pose = np.asarray([0.1, 0.2, 0.35, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0], dtype=np.float32)
    adapter.track = False  # 冻结实测位姿（否则假件每拍朝目标挪一步，断言会漂）
    reply = service.call(
        "env.look_at", kwargs={"arm": "left", "target": [0.1, 1.2, 0.35], "keep": "measured", "settle": False}
    )
    assert reply["base_source"] == "pose"
    pushed, _space = adapter.rollout_calls[-1]
    assert pushed[2] == pytest.approx(0.35)  # 位置取实测（0.35 而不是目标的 0.30）


def test_look_at_rejects_bad_target_and_keep(env) -> None:
    service, *_ = env
    with pytest.raises(RpentError) as excinfo:
        service.call("env.look_at", kwargs={"target": [0.1, 0.2], "settle": False})
    assert excinfo.value.kind == "argument"
    with pytest.raises(RpentError) as excinfo:
        service.call("env.look_at", kwargs={"target": [0.1, 0.2, 0.3], "keep": "target_pose", "settle": False})
    assert excinfo.value.kind == "argument"


def test_look_at_reports_unsupported_when_pointing_axis_cannot_be_roll_free() -> None:
    """把指向轴配成 ``y``：``roll = 0`` 时它恒水平 → 报 ``unsupported``，不悄悄给歪头解。"""
    cfg = {"server": {"rpent": {"ego_axes": {"forward": "+y", "left": "+x", "up": "+z"}}}}
    service, adapter = service_with_depth(StubDepth(depth_body()), cfg=cfg)
    adapter.pose_target = rpent_pose_target([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0])
    with pytest.raises(RpentError) as excinfo:
        service.call("env.look_at", kwargs={"arm": "left", "target": [0.0, 0.0, 1.0], "settle": False})
    assert excinfo.value.kind == "unsupported"


def anchored_frames(offset=(0.0, -0.6416, 0.0)) -> FrameSet:
    """产物形状的帧集合：左臂恒等、右臂锚在 ``offset``（这台实机约 642 mm）。"""
    right = np.eye(4)
    right[:3, 3] = np.asarray(offset, dtype=np.float64)
    return FrameSet(arms={"left": IDENTITY, "right": right}, cameras={})


def unit(vector) -> np.ndarray:
    values = np.asarray(vector, dtype=np.float64)
    return values / np.linalg.norm(values)


def test_look_at_converts_world_point_into_the_arm_own_base(env) -> None:
    """右臂：``target`` 是 ``world`` 点，而末端 xyz 在**右臂基座系** → 必须先换算再算方向。

    不换算就会差一个基座间距（这台 642 mm），指向偏十几到几十度——本用例同时守住「偏了要看得见」。
    """
    service, _node, adapter, *_ = env
    offset = (-0.0005, -0.6416, 0.0)
    adapter._frame_set = anchored_frames(offset)
    pose = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0]
    # 契约：``pose_target`` 与 ``observations/pose`` 同一布局（每臂 6 维、**不含夹爪**）——
    # 若用 ``rpent_pose_target``（每臂 7 维含夹爪）会把右臂段整体错位一格，本用例就白测了。
    adapter.pose_target = np.asarray(pose, dtype=np.float32)
    adapter.pose = np.asarray(pose, dtype=np.float32)  # 冻结实测（右臂段 = 同一值）
    target_world = np.array([0.2, 1.0, 0.35])

    reply = service.call("env.look_at", kwargs={"arm": "right", "target": target_world.tolist(), "settle": False})

    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose"
    axis = rpy_to_matrix(np.asarray(pushed[9:12], dtype=np.float64)) @ np.array([0.0, 0.0, 1.0])
    expected = unit(target_world - np.asarray(offset) - np.asarray(pose[6:9]))  # 换算到右基座系后减末端
    assert np.allclose(axis, expected, atol=1e-5), "工具轴应指向「换算到右臂基座系」后的目标"
    naive = unit(target_world - np.asarray(pose[6:9]))
    off = np.degrees(np.arccos(np.clip(axis @ naive, -1.0, 1.0)))
    assert off > 10.0, "这一个用例就是防「不换算也自圆其说」：两者必须真的差得多"
    assert np.allclose(pushed[6:9], pose[6:9]), "位置不能被 look_at 改动"
    assert reply["input_frame"] == "world"
    assert np.allclose(reply["target_base"][0], target_world - np.asarray(offset))


def test_look_at_needs_extrinsics_for_non_world_arm(env) -> None:
    """未标定：左臂照旧（``world`` 的定义就是它的基座），其余臂报 ``uncalibrated``，不猜。"""
    service, _node, adapter, *_ = env
    adapter._frame_set = None
    pose = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0]
    adapter.pose_target = np.asarray(pose, dtype=np.float32)
    adapter.pose = np.asarray(pose, dtype=np.float32)
    left = service.call("env.look_at", kwargs={"arm": "left", "target": [0.1, 1.2, 0.3], "settle": False})
    assert left["ok"] is True and np.allclose(left["target_base"][0], [0.1, 1.2, 0.3])  # 恒等：原样
    with pytest.raises(RpentError) as excinfo:
        service.call("env.look_at", kwargs={"arm": "right", "target": [0.1, 1.2, 0.3], "settle": False})
    assert excinfo.value.kind == "uncalibrated"
    assert len(adapter.rollout_calls) == 1, "报错的那次不下发任何指令（只有左臂那次成功下发）"


def test_translate_tool_uses_semantic_axes(env) -> None:
    """``translate_tool`` 的分量语义：**x = 前 / y = 左 / z = 上**（0 位时与基座系一致）。

    姿态取 ``rpy = (0, 90°, 0)``（竖臂的 0 位，真机实测 85°，这里取到 90° 便于读）：此时
    ``x = 前`` 应变成基座 ``+x``、``z = 上`` 应变成基座 ``+z``、``y = 左`` = 基座 ``+y``。
    旧行为（直接拿**法兰** xyz）在同一个姿态下 ``x`` 是往**下**走的——本用例就是钉这件事。
    """
    service, _node, adapter, *_ = env
    pose = [0.1, 0.2, 0.3, 0.0, np.pi / 2, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0]
    adapter.pose_target = np.asarray(pose, dtype=np.float32)

    forward = service.call("env.translate_tool", kwargs={"arm": "left", "delta_xyz": [0.05, 0.0, 0.0], "settle": False})
    assert forward["delta_frame"] == "tool" and forward["delta_axes"] == ["forward", "left", "up"]
    assert np.allclose(forward["converted_delta_base"][0], [0.05, 0.0, 0.0], atol=1e-6), "x = 前"
    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose_delta", "语义增量最终仍走 pose_delta（基准归机器人侧）"
    assert np.allclose(pushed[0:3], [0.05, 0.0, 0.0], atol=1e-6)
    assert np.allclose(pushed[3:6], [0.0, 0.0, 0.0])  # 平移不碰姿态

    up = service.call("env.translate_tool", kwargs={"arm": "left", "delta_xyz": [0.0, 0.0, 0.05], "settle": False})
    assert np.allclose(up["converted_delta_base"][0], [0.0, 0.0, 0.05], atol=1e-6), "z = 上"

    left = service.call("env.translate_tool", kwargs={"arm": "left", "delta_xyz": [0.0, 0.05, 0.0], "settle": False})
    assert np.allclose(left["converted_delta_base"][0], [0.0, 0.05, 0.0], atol=1e-6), "y = 左"


def test_translate_world_uses_world_axes_independent_of_tool_pose(env) -> None:
    """``translate_world`` 的 xyz 固定在 ``world``，不随末端姿态旋转。"""
    service, _node, adapter, *_ = env
    pose = [0.1, 0.2, 0.3, 0.4, -0.6, 1.2, 0.4, 0.5, 0.6, -0.3, 0.7, -1.0]
    adapter.pose_target = np.asarray(pose, dtype=np.float32)

    reply = service.call(
        "env.translate_world",
        kwargs={"arm": "left", "delta_xyz": [0.02, -0.01, 0.03], "settle": False},
    )

    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose_delta"
    assert np.allclose(pushed[:3], [0.02, -0.01, 0.03], atol=1e-6)
    assert np.allclose(pushed[3:6], [0.0, 0.0, 0.0])
    assert np.allclose(pushed[6:12], [0.0] * 6), "未指定的右臂不动"
    assert reply["delta_frame"] == "world" and reply["delta_axes"] == ["x", "y", "z"]
    assert np.allclose(reply["converted_delta_base"][0], [0.02, -0.01, 0.03], atol=1e-6)


def test_translate_world_rotates_world_vector_into_arm_base(env) -> None:
    """非 world 臂只按 ``T_world_base`` 的旋转换算向量，平移外参不参与。"""
    service, _node, adapter, *_ = env
    frames = anchored_frames((0.4, -0.6, 0.2))
    frames.arms["right"][:3, :3] = rpy_to_matrix([0.0, 0.0, np.pi / 2])
    adapter._frame_set = frames

    reply = service.call(
        "env.translate_world",
        kwargs={"arm": "right", "delta_xyz": [0.02, 0.0, 0.0], "settle": False},
    )

    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose_delta"
    assert np.allclose(pushed[6:9], [0.0, -0.02, 0.0], atol=1e-6)
    assert np.allclose(reply["converted_delta_base"][0], [0.0, -0.02, 0.0], atol=1e-6)


def test_translate_world_needs_extrinsics_for_non_world_arm(env) -> None:
    """非 world 臂缺外参时拒绝，不把 world 向量误当该臂基座向量。"""
    service, _node, adapter, *_ = env
    adapter._frame_set = None

    left = service.call(
        "env.translate_world",
        kwargs={"arm": "left", "delta_xyz": [0.01, 0.0, 0.0], "settle": False},
    )
    assert np.allclose(left["converted_delta_base"][0], [0.01, 0.0, 0.0], atol=1e-6)
    with pytest.raises(RpentError) as excinfo:
        service.call(
            "env.translate_world",
            kwargs={"arm": "right", "delta_xyz": [0.01, 0.0, 0.0], "settle": False},
        )
    assert excinfo.value.kind == "uncalibrated"


@pytest.mark.parametrize("method", ["env.rotate_tool", "env.rotate_tool"])
def test_rotate_tool_chart_increment_is_exact(env, method) -> None:
    """绕语义轴转：换基后的旋转必须与矩阵复合**精确一致**（不是一阶近似）。

    机器人把 rpy 逐分量相加，而我们算的是矩阵复合——共轭写法（``matrix_to_rpy(R·ΔR·Rᵀ)``）相加后
    在目标 ``pitch`` 不为 0 时会偏（``pitch=45°`` 绕轴转 20° 偏 10.7°），故下发的是
    ``wrap(rpy(R·ΔR) − rpy)`` 这个 chart 差。本用例同时钉住“绕 z = 上 = 绕基座 z 转”。"""
    service, _node, adapter, *_ = env
    rpy = np.array([0.0, np.radians(45.0), 0.0])
    adapter.pose_target = np.asarray([0.1, 0.2, 0.3, *rpy, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0], dtype=np.float32)
    delta_semantic = [0.0, 0.0, np.radians(20.0)]  # 绕“上”转 20°

    reply = service.call(method, kwargs={"arm": "left", "delta_rpy": delta_semantic, "settle": False})
    basis = EgoAxes().basis()  # 语义系 → 法兰系
    exact = rpy_to_matrix(rpy) @ (basis @ rpy_to_matrix(delta_semantic) @ basis.T)
    chart = np.asarray(reply["converted_delta_base"][0], dtype=np.float64)
    applied = rpy_to_matrix((rpy + chart + np.pi) % (2 * np.pi) - np.pi)  # 机器人侧：逐分量相加
    off = np.degrees(np.arccos(np.clip((np.trace(exact.T @ applied) - 1) / 2, -1, 1)))
    assert off < 1e-6, f"chart 增量相加后应与矩阵复合一致，实测偏 {off:.2f}°"
    # 转轴 = 语义“上”轴（在基座系里的方向）
    axis_expected = rpy_to_matrix(rpy) @ (basis @ np.array([0.0, 0.0, 1.0]))
    angle = np.degrees(np.arccos(np.clip((np.trace(exact.T @ rpy_to_matrix(rpy)) - 1) / 2, -1, 1)))
    assert angle == pytest.approx(20.0, abs=1e-4)
    assert np.allclose(axis_expected, rpy_to_matrix(rpy) @ (basis @ np.array([0.0, 0.0, 1.0])), atol=1e-12)
    pushed, _space = adapter.rollout_calls[-1]
    assert np.allclose(pushed[0:3], [0.0, 0.0, 0.0])  # 旋转不碰位置
    assert np.allclose(pushed[3:6], chart, atol=1e-6)


def test_rotate_tool_identity_target_maps_semantic_axes(env) -> None:
    """姿态为 0 时，语义轴直接落到法兰轴（up = 法兰 ``-x``、left = 法兰 ``+y``）。

    所以“绕上转 0.1”= 绕法兰 ``-x`` 转 0.1 → chart 增量 ``(-0.1, 0, 0)``；这也是为什么
    实机 0 位（法兰系 ≈ 基座系转 90°）时“绕上转”在基座系里就是绕 ``z`` 转。
    """
    service, _node, adapter, *_ = env
    adapter.pose_target = rpent_pose_target(default_pose())
    up = service.call("env.rotate_tool", kwargs={"arm": "left", "delta_rpy": [0.0, 0.0, 0.1], "settle": False})
    assert np.allclose(up["converted_delta_base"][0], [-0.1, 0.0, 0.0], atol=1e-6)  # 上 = 法兰 -x
    adapter.pose_target = rpent_pose_target(default_pose())  # 假机器人已把上一条增量叠进目标 → 复位
    left = service.call("env.rotate_tool", kwargs={"arm": "left", "delta_rpy": [0.0, 0.1, 0.0], "settle": False})
    assert np.allclose(left["converted_delta_base"][0], [0.0, 0.1, 0.0], atol=1e-6)  # 左 = 法兰 +y


def test_delta_needs_target_pose_for_conversion(env) -> None:
    """末端系增量必须知道当前姿态：机器人不发布目标位姿 → ``state`` 错，不猜。"""
    service, _node, adapter, *_ = env
    adapter.pose_target = None
    with pytest.raises(RpentError) as excinfo:
        service.call("env.translate_tool", kwargs={"delta_xyz": [0.01, 0.0, 0.0]})
    assert excinfo.value.kind == "state"


@pytest.mark.parametrize("method", ("env.move_to", "env.move_to"))
def test_move_to_sends_absolute_pose_from_world_point(env, method) -> None:
    """``move_to``：`target` 是 ``world`` 点 → 换算到该臂基座系后发**绝对** ``pose``。"""
    service, _node, adapter, *_ = env
    offset = (-0.0005, -0.6416, 0.0)
    adapter._frame_set = anchored_frames(offset)
    pose = [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0.4, 0.5, 0.6, 0.0, 0.0, 0.0]
    adapter.pose_target = np.asarray(pose, dtype=np.float32)
    adapter.pose = np.asarray(pose, dtype=np.float32)  # 冻结实测（否则假件每拍朝目标挪一步）
    target_world = [0.2, 1.0, 0.35]

    reply = service.call(method, kwargs={"arm": "right", "target": target_world, "settle": False})

    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose", "move_to 下发绝对位姿（机器人侧 IK）"
    assert np.allclose(pushed[6:9], np.asarray(target_world) - np.asarray(offset), atol=1e-6)
    assert np.allclose(pushed[9:12], pose[9:12]), "不给 rpy → 保持当前目标姿态"
    assert np.allclose(pushed[0:6], pose[0:6]), "未指定的臂不动"
    assert reply["input_frame"] == "world" and reply["action_space"] == "pose"
    assert np.allclose(reply["target_base"][0], np.asarray(target_world) - np.asarray(offset))


def test_move_to_uses_robot_selected_grasp_pose_when_rpy_is_omitted(env) -> None:
    service, _node, adapter, *_ = env
    adapter._frame_set = anchored_frames((0.0, -0.6416, 0.0))
    calls = []

    def suggest(arm, target):
        calls.append((arm, target))
        return {"pose": [*target, 0.2, -0.3, 0.4], "joint_margin": 0.25, "tilt_deg": 65.0}

    adapter.suggest_grasp_pose = suggest
    reply = service.call("env.move_to", kwargs={"arm": "right", "target": [0.2, 0.1, 0.3], "settle": False})
    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose"
    assert calls == [("right", pytest.approx([0.2, 0.7416, 0.3]))]
    np.testing.assert_allclose(pushed[9:12], [0.2, -0.3, 0.4])
    assert reply["grasp_selections"][0]["joint_margin"] == 0.25


def test_move_to_rejects_invalid_robot_grasp_pose(env) -> None:
    service, _node, adapter, *_ = env
    adapter.suggest_grasp_pose = lambda arm, target: {"pose": [9.0, *target[1:], 0.0, 0.0, 0.0]}
    with pytest.raises(RpentError, match="invalid grasp pose"):
        service.call("env.move_to", kwargs={"arm": "left", "target": [0.2, 0.1, 0.3], "settle": False})
    assert not adapter.rollout_calls


@pytest.mark.parametrize("method", ("env.move_to", "env.move_to"))
def test_move_to_converts_world_rpy_into_the_arm_base(env, method) -> None:
    """给了 ``rpy``（同样是 ``world`` 帧）→ 按 ``R_base = R_base_world · R_world`` 换算。"""
    service, _node, adapter, *_ = env
    adapter._frame_set = anchored_frames((0.0, -0.6416, 0.0))  # 旋转=I → 姿态换算也是恒等
    adapter.pose_target = np.asarray(default_pose(), dtype=np.float32)
    adapter.pose = np.asarray(default_pose(), dtype=np.float32)
    rpy_world = [0.0, 0.0, 0.3]
    service.call(
        method,
        kwargs={"arm": "right", "target": [0.2, 1.0, 0.35], "rpy": rpy_world, "settle": False},
    )
    pushed, _space = adapter.rollout_calls[-1]
    assert np.allclose(pushed[9:12], rpy_world, atol=1e-6)


@pytest.mark.parametrize("method", ("env.move_to", "env.move_to"))
def test_move_to_needs_extrinsics_for_non_world_arm(env, method) -> None:
    """未标定：左臂照旧（``world`` 的定义就是它的基座），其余臂报 ``uncalibrated``。"""
    service, _node, adapter, *_ = env
    adapter._frame_set = None
    adapter.pose_target = np.asarray(default_pose(), dtype=np.float32)
    adapter.pose = np.asarray(default_pose(), dtype=np.float32)
    left = service.call(method, kwargs={"arm": "left", "target": [0.15, 0.25, 0.35], "settle": False})
    assert np.allclose(np.asarray(left["target"])[0:3], [0.15, 0.25, 0.35], atol=1e-6)  # 恒等：原样
    with pytest.raises(RpentError) as excinfo:
        service.call(method, kwargs={"arm": "right", "target": [0.15, 0.25, 0.35]})
    assert excinfo.value.kind == "uncalibrated"


@pytest.mark.parametrize("method", ("env.move_to", "env.move_to"))
def test_move_to_rejects_bad_target(env, method) -> None:
    service, *_ = env
    with pytest.raises(RpentError) as excinfo:
        service.call(method, kwargs={"target": [0.1, 0.2]})
    assert excinfo.value.kind == "argument"
    with pytest.raises(RpentError) as excinfo:
        service.call(method, kwargs={"target": [0.1, 0.2, 0.3], "rpy": [0.0, 0.1]})
    assert excinfo.value.kind == "argument"


def test_env_meta_describes_delta_frame_and_look_at(client) -> None:
    """自描述里带上末端系与 ``look_at`` / ``move_to`` 的约定（RPent 侧不要写死）。"""
    body = client.post("/call", json={"method": "env.get_env_meta", "args": [], "kwargs": {}}).json()
    assert body["ok"] is True
    meta = body["result"]
    assert meta["ego_axes"] == {"forward": "+z", "left": "+y", "up": "-x"}
    assert meta["delta_frame"] == "tool"  # 增量只有一种参考系，没有 space 开关
    assert meta["delta_axes"] == ["forward", "left", "up"]  # delta 分量语义 = x 前 / y 左 / z 上
    assert meta["translate_world"] == {"input_frame": "world", "delta_axes": ["x", "y", "z"], "unit": "m"}
    assert meta["translate_tool"]["input_frame"] == "tool"
    assert meta["move_to"]["input_frame"] == "world"
    assert meta["move_to"]["without_rpy"] == "robot_ik_grasp_pose_or_keep_target"
    assert meta["set_joint_positions"] == {"unit": "rad", "joint_dim_per_arm": 6, "mode": "absolute"}
    assert meta["offset_joints"] == {
        "unit": "rad",
        "joint_dim_per_arm": 6,
        "base": "target",
        "action_space": "joint_delta",
        "supported": True,
    }
    assert meta["look_at"]["roll"] == 0.0 and meta["look_at"]["input_frame"] == "world"
    assert meta["object_position"]["input"] == "normalized u / v"
    assert meta["object_position"]["sampling"] == {
        "samples": 5,
        "min_samples": 3,
        "max_frames": 10,
        "timeout_s": 0.75,
        "outlier_m": 0.03,
        "mad_scale": 3.0,
    }


def test_env_meta_reports_tcp_offset_when_reported(env) -> None:
    """机器人开启 ``robot.tcp`` 时：自描述同时给**帧名与偏移数值**（RPent 不必猜）。

    ``pose_frame`` 与 ``tcp_offset`` 同源上报：帧名说「是哪个系」，偏移说「原点离开法兰多远」，
    两者要么都有要么都没有（见 wiki/design/robot_pipeline_tcp.md）。
    """
    service, _node, adapter, *_ = env
    adapter.POSE_FRAME = "tcp"
    adapter.tcp_offsets = {"left": np.array([0.0, 0.0, 0.1]), "right": np.array([0.0, 0.0, 0.08])}
    meta = service.call("env.get_env_meta")
    assert meta["pose_frame"] == "tcp"
    assert meta["tcp_offset"] == {"left": [0.0, 0.0, 0.1], "right": [0.0, 0.0, 0.08]}


@pytest.fixture
def joint_delta_env(env, monkeypatch):
    """关节增量直接下发 ``joint_delta``（基准 = 机器人当前关节目标）。"""
    service, node, adapter, leases, commands = env
    frame = make_obs(qpos=np.zeros(12), action=np.full(12, 0.2), gripper=[0.8, 0.9], cameras=())
    # 夹爪尚未到位；关节原语不得受夹爪误差影响。
    frame[KEY_QPOS][6] = 0.1
    monkeypatch.setattr(service._view, "frame", lambda: frame)

    def rollout(actions):
        assert all(item["layout"] == "joint_delta" for item in actions)
        values = np.concatenate([np.asarray(item["values"]) for item in actions])
        assert values.shape == (12,)
        adapter.rollout_calls.append((values.copy(), "joint_delta"))
        adapter.last_arms = [item["executor"].removeprefix("arm/") for item in actions]
        if adapter.refuse or not adapter.apply_delta:
            return False
        frame[KEY_JOINT_TARGET].reshape(2, 7)[:, :6] += values.reshape(2, 6)
        frame[KEY_QPOS].reshape(2, 7)[:, :6] = frame[KEY_JOINT_TARGET].reshape(2, 7)[:, :6]
        return True

    monkeypatch.setattr(adapter, "rollout_actions", rollout)
    return service, adapter, frame


@pytest.mark.parametrize("arm", ["left", "right", None])
def test_offset_joints_uses_target_and_preserves_grippers(joint_delta_env, arm):
    service, adapter, frame = joint_delta_env
    before = frame[KEY_JOINT_TARGET].copy()
    reply = service.call(
        "env.offset_joints", kwargs={"arm": arm, "delta_joint": [0, 0, 0, 0, 0, 0.1], "settle": {"dwell_s": 0}}
    )
    delta = np.zeros((2, 6))
    for index in [0, 1] if arm is None else [0 if arm == "left" else 1]:
        delta[index, 5] = 0.1
    np.testing.assert_allclose(adapter.rollout_calls[-1][0], delta.ravel())
    assert adapter.last_arms == ["left", "right"]  # 显式作用域：部分启用臂时不做 HOME 展开
    np.testing.assert_allclose(frame[KEY_JOINT_TARGET].reshape(2, 7)[:, :6], before.reshape(2, 7)[:, :6] + delta)
    np.testing.assert_array_equal(frame[KEY_JOINT_TARGET][[6, 13]], before[[6, 13]])
    assert reply["reached"] is True and reply["target_source"] == "joint_target"


@pytest.mark.parametrize(
    "delta", [None, [0] * 5, [0] * 7, [[0] * 6], [0, 0, 0, 0, 0, float("nan")], [float("inf")] * 6, ["x"] * 6]
)
def test_offset_joints_rejects_bad_input(joint_delta_env, delta):
    service, adapter, _ = joint_delta_env
    with pytest.raises(RpentError) as exc:
        service.call("env.offset_joints", kwargs={"delta_joint": delta})
    assert exc.value.kind == "argument"
    assert adapter.rollout_calls == []


def test_offset_joints_requires_joint_delta_space(joint_delta_env):
    service, adapter, _ = joint_delta_env
    adapter.ACTION_DIM_PER_ARM = {"joint": 6, "pose": 6, "pose_delta": 6, "gripper": 1}
    adapter.ACTION_SPACES = (ActionSpace.JOINT, ActionSpace.POSE, ActionSpace.POSE_DELTA, ActionSpace.GRIPPER)
    with pytest.raises(RpentError) as exc:
        service.call("env.offset_joints", kwargs={"delta_joint": [0] * 6})
    assert exc.value.kind == "unsupported" and adapter.rollout_calls == []


def test_offset_joints_dry_run_and_unknown_arm(joint_delta_env):
    service, adapter, frame = joint_delta_env
    service._dry_run = True
    reply = service.call("env.offset_joints", kwargs={"arm": "left", "delta_joint": [0.1] * 6})
    assert reply["sent"] is False and reply["reached"] is None
    np.testing.assert_allclose(reply["target"][:6], frame[KEY_JOINT_TARGET][:6] + 0.1)
    with pytest.raises(RpentError):
        service.call("env.offset_joints", kwargs={"arm": "unknown", "delta_joint": [0] * 6})
    assert adapter.rollout_calls == []


def test_offset_joints_not_applied_and_zero_delta(joint_delta_env):
    service, adapter, _ = joint_delta_env
    adapter.apply_delta = False
    reply = service.call(
        "env.offset_joints", kwargs={"arm": "left", "delta_joint": [0.1] * 6, "settle": {"target_wait_s": 0}}
    )
    assert reply["execution_status"] == "rejected" and reply["reached"] is None
    adapter.apply_delta = True
    zero = service.call("env.offset_joints", kwargs={"delta_joint": [0] * 6, "settle": False})
    assert zero["target_source"] == "joint_target" and "not_applied" not in zero


def test_offset_joints_missing_target_and_refusal(joint_delta_env):
    service, adapter, frame = joint_delta_env
    adapter.refuse = True
    result = service.call("env.offset_joints", kwargs={"delta_joint": [0.1] * 6})
    assert result["execution_status"] == "rejected" and result["reached"] is None
    adapter.refuse = False
    adapter.apply_delta = True

    def rollout_without_target(*args, **kwargs):
        return True

    adapter.rollout_actions = rollout_without_target
    del frame[KEY_JOINT_TARGET]
    reply = service.call("env.offset_joints", kwargs={"delta_joint": [0.1] * 6})
    assert reply["no_joint_target"] is True and reply["reached"] is None


def test_offset_joints_settle_ignores_other_arm_and_gripper_changes(joint_delta_env, monkeypatch):
    service, adapter, frame = joint_delta_env

    def rollout(actions):
        values = np.asarray([item["values"] for item in actions]).reshape(2, 6).copy()
        frame[KEY_JOINT_TARGET].reshape(2, 7)[:, :6] += values
        frame[KEY_QPOS].reshape(2, 7)[:, :6] = frame[KEY_JOINT_TARGET].reshape(2, 7)[:, :6]
        frame[KEY_JOINT_TARGET][7] += 0.2  # 其他臂目标变化不应冒充本次指令已落地
        frame[KEY_JOINT_TARGET][6] = 0.5
        return True

    monkeypatch.setattr(adapter, "rollout_actions", rollout)
    reply = service.call(
        "env.offset_joints", kwargs={"arm": "left", "delta_joint": [0.1] * 6, "settle": {"dwell_s": 0}}
    )
    assert reply["reached"] is True


def test_offset_joints_reports_changed_target(joint_delta_env, monkeypatch):
    service, adapter, frame = joint_delta_env
    original = adapter.rollout_actions

    def rollout(actions):
        original(actions)
        frame[KEY_JOINT_TARGET][0] += 0.2
        return True

    monkeypatch.setattr(adapter, "rollout_actions", rollout)
    reply = service.call("env.offset_joints", kwargs={"arm": "left", "delta_joint": [0.1] * 6, "settle": False})
    assert reply["base_changed"] is True
    np.testing.assert_array_equal(reply["target"], frame[KEY_JOINT_TARGET])


def test_offset_joints_rejects_invalid_settle_before_send(joint_delta_env):
    service, adapter, _ = joint_delta_env
    with pytest.raises(RpentError):
        service.call("env.offset_joints", kwargs={"delta_joint": [0.1] * 6, "settle": {"typo": 1}})
    assert adapter.rollout_calls == []


@pytest.mark.parametrize("arm", ["left", "right", None])
def test_joint_abs_sets_selected_joints_without_grippers(env, monkeypatch, arm):
    service, _, adapter, *_ = env
    frame = make_obs(qpos=np.zeros(12), action=np.full(12, 0.8), gripper=[0.1, 0.2], cameras=())
    frame[KEY_ACTION][[6, 13]] = [0.9, 0.9]  # 夹爪未到位不应阻塞关节原语
    monkeypatch.setattr(service._view, "frame", lambda: frame)
    selected = ["left", "right"] if arm is None else [arm]
    before = frame[KEY_ACTION].copy()
    calls = []

    def rollout(actions):
        assert [item["executor"] for item in actions] == [f"arm/{name}" for name in selected]
        assert all(item["layout"] == "joint" for item in actions)
        values = np.asarray([item["values"] for item in actions]).reshape(len(selected), 6)
        calls.append(values.copy())
        for row, name in enumerate(selected):
            start = adapter.ARM_NAMES.index(name) * 7
            frame[KEY_ACTION][start : start + 6] = values[row]
            frame[KEY_QPOS][start : start + 6] = values[row]
        return True

    monkeypatch.setattr(adapter, "rollout_actions", rollout)
    target = [0, 0.1, 0.2, 0.3, 0.4, -0.1]
    result = service.call(
        "env.set_joint_positions", kwargs={"arm": arm, "target_joint": target, "settle": {"dwell_s": 0}}
    )
    assert result["reached"] is True and result["arms"] == selected
    assert result["target_source"] == "requested" and len(calls) == 1
    for index, name in enumerate(adapter.ARM_NAMES):
        expected = target if name in selected else before[index * 7 : index * 7 + 6]
        np.testing.assert_allclose(frame[KEY_ACTION][index * 7 : index * 7 + 6], expected)
    np.testing.assert_allclose(frame[KEY_ACTION][[6, 13]], before[[6, 13]])


@pytest.mark.parametrize(
    "target", [None, [0] * 5, [0] * 7, [[0] * 6], [float("nan")] * 6, [float("inf")] * 6, [1e40] * 6, ["bad"] * 6]
)
def test_joint_abs_rejects_bad_target(env, target):
    service, _, adapter, *_ = env
    with pytest.raises(RpentError) as exc:
        service.call("env.set_joint_positions", kwargs={"target_joint": target})
    assert exc.value.kind == "argument" and adapter.rollout_calls == []


def test_joint_abs_dry_run_and_validation_before_send(env):
    service, _, adapter, *_ = env
    service._dry_run = True
    result = service.call("env.set_joint_positions", kwargs={"arm": "right", "target_joint": [0.1] * 6})
    assert result["sent"] is False and result["reached"] is None
    np.testing.assert_allclose(result["target"], [0.1] * 6)
    for kwargs in ({"arm": "unknown"}, {"settle": {"typo": 1}}):
        with pytest.raises(RpentError):
            service.call("env.set_joint_positions", kwargs={"target_joint": [0] * 6, **kwargs})
    assert adapter.rollout_calls == []


def test_joint_abs_refusal_and_unsupported(env, monkeypatch):
    service, _, adapter, *_ = env
    monkeypatch.setattr(adapter, "rollout_actions", lambda *args, **kwargs: False)
    result = service.call("env.set_joint_positions", kwargs={"target_joint": [0] * 6})
    assert result["execution_status"] == "rejected" and result["reached"] is None
    adapter.ACTION_SPACES = (ActionSpace.POSE,)
    with pytest.raises(RpentError) as exc:
        service.call("env.set_joint_positions", kwargs={"target_joint": [0] * 6})
    assert exc.value.kind == "unsupported"


@pytest.mark.parametrize("arm", ["left", "right", None])
@pytest.mark.parametrize("pitch", [0.6, np.radians(89), -0.8])
def test_rotate_world_composes_in_world_and_keeps_position(env, arm, pitch):
    service, _node, adapter, *_ = env
    frames = anchored_frames((0.4, -0.6, 0.2))
    frames.arms["right"][:3, :3] = rpy_to_matrix([0.3, -0.4, 1.1])
    adapter._frame_set = frames
    before = np.array([[0.1, 0.2, 0.3, 0.4, pitch, 3.1], [0.4, 0.5, 0.6, -0.5, pitch, -1.2]], dtype=np.float32)
    adapter.pose_target = before.flatten().copy()
    delta = [0.12, -0.08, 0.2]
    reply = service.call("env.rotate_world", kwargs={"arm": arm, "delta_rpy": delta, "settle": False})
    pushed, layout = adapter.rollout_calls[-1]
    assert layout == "pose_delta"
    assert np.allclose(pushed.reshape(2, 6)[:, :3], 0)
    after = adapter.pose_target.reshape(2, 6)
    assert np.allclose(after[:, :3], before[:, :3])
    for index, name in enumerate(adapter.ARM_NAMES):
        if arm is not None and name != arm:
            assert np.array_equal(after[index], before[index])
            continue
        base = np.eye(3) if name == "left" else frames.arms[name][:3, :3]
        expected_world = rpy_to_matrix(delta) @ base @ rpy_to_matrix(before[index, 3:])
        assert np.allclose(base @ rpy_to_matrix(after[index, 3:]), expected_world, atol=1e-6)
    assert reply["delta_frame"] == "world"
    assert reply["delta_axes"] == ["x", "y", "z"]


@pytest.mark.parametrize(
    "failure,kind", [("pose", "state"), ("frames", "uncalibrated"), ("capability", "unsupported"), ("lease", "lease")]
)
def test_rotate_world_rejects_missing_prerequisites(env, failure, kind):
    service, node, adapter, _leases, commands = env
    adapter._frame_set = anchored_frames((0, 0, 0))
    if failure == "pose":
        adapter.pose_target = None
    elif failure == "frames":
        adapter._frame_set = None
    elif failure == "capability":
        adapter.ACTION_SPACES = (ActionSpace.JOINT,)
    else:
        service = RpentService(node, commands, leases=LeaseManager(), base_cfg=BASE_CFG)
    with pytest.raises(RpentError) as exc:
        service.call("env.rotate_world", kwargs={"arm": "right", "delta_rpy": [0, 0, 0.1]})
    assert exc.value.kind == kind
    assert adapter.rollout_calls == []


@pytest.mark.parametrize("method", ["env.rotate_world", "env.rotate_tool"])
def test_explicit_rotation_dry_run_and_discovery(env, method):
    _service, node, adapter, leases, commands = env
    service = RpentService(node, commands, leases=leases, base_cfg={"server": {"rpent": {"dry_run": True}}})
    assert method in service.methods
    meta = service.call("env.get_env_meta")[method.removeprefix("env.")]
    assert meta["input_frame"] == method.removeprefix("env.rotate_")
    assert meta["unit"] == "rad"
    result = service.call(method, kwargs={"arm": "left", "delta_rpy": [0.1, 0, 0]})
    assert result["dry_run"] and result["sent"] is False and result["reached"] is None
    assert adapter.rollout_calls == []


@pytest.mark.parametrize("delta", [[0, 0], [0, float("nan"), 0], [0, 0, float("inf")]])
def test_rotate_world_rejects_invalid_delta(env, delta):
    service, _node, adapter, *_ = env
    with pytest.raises(RpentError):
        service.call("env.rotate_world", kwargs={"arm": "left", "delta_rpy": delta})
    assert adapter.rollout_calls == []


@pytest.mark.parametrize("method,frame", [("env.translate_tool", "tool"), ("env.translate_world", "world")])
def test_canonical_translation_preserves_delta_contract(env, method, frame):
    service, _node, adapter, *_ = env
    adapter.pose_target = np.array([0.1, 0.2, 0.3, 0.2, -0.4, 0.6, 0.4, 0.5, 0.6, 0, 0, 0], dtype=np.float32)
    before = adapter.pose_target.copy()
    delta = np.array([0.01, -0.02, 0.03])
    reply = service.call(method, kwargs={"arm": "left", "delta_xyz": delta, "settle": False})
    expected = delta if frame == "world" else rpy_to_matrix(before[3:6]) @ EgoAxes().basis() @ delta
    assert reply["delta_frame"] == frame
    assert np.allclose(adapter.pose_target[:3], before[:3] + expected)
    assert np.allclose(adapter.pose_target[3:], before[3:])
    assert service.call("env.get_env_meta")[method.removeprefix("env.")]["unit"] == "m"


@pytest.mark.parametrize(
    "method,kwargs",
    [
        ("env.set_joint_positions", {"target_joint": [0.1] * 6, "arm": "left", "settle": False}),
        ("env.offset_joints", {"delta_joint": [0.0] * 6, "arm": "left", "settle": False}),
        ("env.reset_home", {}),
    ],
)
def test_canonical_joint_and_reset_dispatch(env, method, kwargs):
    service, *_ = env
    service._dry_run = True
    result = service.call(method, kwargs=kwargs)
    assert result["ok"] and result["sent"] is False
    if method == "env.set_joint_positions":
        assert result["arms"] == ["left"]
        assert np.allclose(result["target"], [0.1] * 6)
    if method == "env.offset_joints":
        assert result["action_space"] == "joint_delta"


@pytest.mark.parametrize(
    "method",
    [
        "env.reset",
        "env.move_delta",
        "env.move_delta_abs",
        "env.rotate_delta",
        "env.move_joint_abs",
        "env.move_joint_delta",
        "env.move_abs",
        "session.register",
        "session.close",
    ],
)
def test_removed_compatibility_names_are_unknown(env, method):
    service, *_ = env
    with pytest.raises(RpentError) as exc:
        service.call(method, kwargs={})
    assert exc.value.kind == "unknown_method"


def test_unknown_method_and_refusal_are_distinct(env, monkeypatch):
    service, _, adapter, *_ = env
    with pytest.raises(RpentError) as exc:
        service.call("env.not_a_method")
    assert exc.value.kind == "unknown_method"
    monkeypatch.setattr(adapter, "rollout_actions", lambda *args, **kwargs: False)
    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0, 0, 0]})
    assert result["ok"] is False and result["reached"] is None and result["command_id"]
    assert result["execution_status"] == "rejected"


@pytest.mark.parametrize("mode", ["refused", "error", "stale"])
def test_unconfirmed_motion_reports_ok_false_without_retry(env, monkeypatch, mode):
    service, _, adapter, *_ = env
    calls = {"n": 0}

    if mode == "refused":
        adapter.refuse = True
    elif mode == "error":

        def boom(*args, **kwargs):
            calls["n"] += 1
            raise RuntimeError("robot busy")

        monkeypatch.setattr(adapter, "rollout_actions", boom)
    else:
        # 下发后观测缓存不再前进：不能用同一缓存帧证明新目标
        monkeypatch.setattr(service._view, "wait_for_frame_update", lambda revision, timeout: revision)

    result = service.call("env.translate_tool", kwargs={"delta_xyz": [0, 0, 0], "settle": {"target_wait_s": 0.01}})
    assert result["ok"] is False and result["reached"] is None and result["command_id"]
    if mode == "error":
        assert calls["n"] == 1  # no retry, even for a zero delta


def test_gripper_feedback_ignores_joint_error_and_never_confirms_grasp():
    frame = make_obs(qpos=np.full(12, 2), gripper=[0.0, 0.9], action=np.zeros(12), cameras=())
    service, adapter = settle_service(frames=[frame])
    result = service.call("env.set_gripper", kwargs={"arm": "left", "open": False})
    assert result["reached"] is True and result["grasp_status"] == "unknown"
    assert result["final_err_opening"] == 0 and "final_err_rad" not in result
    assert adapter.rollout_calls[-1][1] == "gripper"


@pytest.mark.parametrize(
    "actual,target,status",
    [
        (0.35, 0.0, "grasped"),
        (0.5, 0.25, "grasped"),
        (0.02, 0.0, "unknown"),
        (0.52, 0.5, "unknown"),
        (0.019, 0.0, "unknown"),
        (0.03, 0.0, "grasped"),
        (0.0, 0.8, "unknown"),
    ],
)
def test_gripper_grasp_uses_strict_signed_action_gap_after_settling(actual, target, status):
    frame = make_obs(qpos=default_qpos(), gripper=[actual, 1.0], cameras=())
    frame[KEY_ACTION] = rpent_state(default_qpos(), [target, 1.0])
    frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
    service, _ = settle_service(frames=[frame])
    result = service.call("env.set_gripper", kwargs={"arm": "left", "open": target})
    assert result.get("stalled") or result["reached"]
    assert result["grasp_gap_threshold"] == 0.02
    assert result["grasp_status"] == status
    assert result["grasp_status_by_arm"] == {"left": status}
    assert result["grasp_opening_gap"][0] == pytest.approx(actual - target)


def test_gripper_grasp_does_not_use_transient_gap_or_unsettled_commands():
    frame = make_obs(qpos=default_qpos(), gripper=[0.5, 1.0], cameras=())
    frame[KEY_ACTION] = rpent_state(default_qpos(), [0.0, 1.0])
    frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
    for settle in (False, {"stall_s": 10, "timeout_s": 0.001}):
        service, _ = settle_service(frames=[frame])
        result = service.call("env.set_gripper", kwargs={"arm": "left", "open": 0, "settle": settle})
        assert result["grasp_status"] == "unknown"


def test_multiarm_grasp_requires_each_selected_gripper_to_qualify():
    frame = make_obs(qpos=default_qpos(), gripper=[0.5, 0.01], cameras=())
    frame[KEY_ACTION] = rpent_state(default_qpos(), [0.0, 0.0])
    frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
    service, _ = settle_service(frames=[frame])
    result = service.call("env.set_gripper", kwargs={"open": 0})
    assert result["grasp_status"] == "unknown"
    assert result["grasp_status_by_arm"] == {"left": "grasped", "right": "unknown"}


def test_gripper_grasp_requires_fresh_finite_feedback(monkeypatch):
    for actual in (float("nan"), 0.5):
        frame = make_obs(qpos=default_qpos(), gripper=[actual, 1.0], cameras=())
        frame[KEY_ACTION] = rpent_state(default_qpos(), [0.0, 1.0])
        frame[KEY_JOINT_TARGET] = frame[KEY_ACTION].copy()
        service, _adapter = settle_service(frames=[frame], settle={"max_sample_age_s": 0.02})
        # 观测线程冻结：版本不前进 → 缓存帧不能冒充新样本
        monkeypatch.setattr(service._view._node, "frame_manager", StalledFrameManager(frame))
        result = service.call("env.set_gripper", kwargs={"arm": "left", "open": 0})
        assert result["grasp_status"] == "unknown" and result["reached"] is False
