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

"""rpent.service —— ``POST /call`` 的服务实现（RPent 的 ``env.*`` 方法转发到 edge 既有路径）。

协议 / 方法映射 / 租约 / dry-run / 布局转换的设计说明见包文档 :mod:`motrix_edge.server.rpent`；
到位等待（settle）参数与回执见 :mod:`~motrix_edge.server.rpent.settle`。
"""

from __future__ import annotations

import json
import threading
import time
import uuid
from collections import OrderedDict
from contextvars import ContextVar
from typing import Any, Callable

import httpx
import numpy as np

from motrix_edge.adapter.base import (
    CAMERA_PREFIX,
    KEY_ACTION,
    KEY_JOINT_TARGET,
    KEY_POSE,
    KEY_POSE_TARGET,
    KEY_QPOS,
    ActionSpace,
    RobotAdapter,
)
from motrix_edge.adapter.http_contract import VALUE_LAYOUT_SEPARATOR
from motrix_edge.command import SOURCE_RPENT, CommandError
from motrix_edge.errors import ErrorCode, ServiceError
from motrix_edge.geometry import (
    IDENTITY,
    ROLL_FREE,
    WORLD_ALIAS,
    WORLD_ARM,
    EgoAxes,
    FrameError,
    base_delta_from_ego,
    chart_increment,
    invert_transform,
    pointing_rpy,
    transform_points,
    turned_deg,
)
from motrix_edge.lease import LeaseError, LeaseManager, LeaseState
from motrix_edge.utils.data_handler import debug_print

from .coerce import (
    as_action_matrix,
    as_float_array,
    decode_jpeg,
    gripper_openness,
    seconds_until,
    space_value,
    split_arm_and_vector,
    wrap_angles,
)
from .errors import RpentError
from .layout import (
    CARTESIAN_QPOS_DIM_PER_ARM,
    layout_block_dim,
    layout_frame_dim,
    matrix_to_quat,
    matrix_to_rpy,
    resolve_layout,
    rot6d_to_matrix,
    rpent_gripper_to_edge,
    rpy_to_matrix,
)
from .node_view import EdgeNodeView
from .settle import GroupMotionSample, MotionSample, SettleConfig, unreached, wait_for_group_reached, wait_for_reached


class _MotionIncomplete(Exception):
    """A dispatched motion cannot be verified; carry its receipt back to the caller."""


_motion_receipt: ContextVar[dict | None] = ContextVar("rpent_motion_receipt", default=None)
_motion_config: ContextVar[SettleConfig | None] = ContextVar("rpent_motion_config", default=None)
#: 本次下发开始时的观测帧版本：只有**之后**发布的帧才能证明本命令的结果（缓存帧不算）。
_frame_baseline: ContextVar[int | None] = ContextVar("rpent_frame_baseline", default=None)
#: 无版本缓存（测试替身 / 旧缓存）时的采样序号，保证每次 ``latest()`` 都被视为新样本。
_sample_seq: ContextVar[int] = ContextVar("rpent_sample_seq", default=0)
_applied_revision: ContextVar[int | None] = ContextVar("rpent_applied_revision", default=None)

#: 观测来源：**基座**取目标（写原语的「发到哪」），**到位判定 / 状态回报**取实测（「到了没」）。
SOURCE_TARGET = "target"
SOURCE_MEASURED = "measured"

#: ``source`` → 该来源下 ``joint`` / ``pose`` **值段**的观测键。
#: qpos / action 本身是每臂「值 + 夹爪」交错；pose 只含位姿。
_VALUE_KEYS: dict[str, tuple[str, str]] = {
    SOURCE_TARGET: (KEY_JOINT_TARGET, KEY_POSE_TARGET),
    SOURCE_MEASURED: (KEY_QPOS, KEY_POSE),
}

#: 增量工具的参考系：**末端（工具）系**——``env.translate_tool`` / ``env.rotate_tool`` 的
#: ``delta_xyz`` / ``delta_rpy`` 分量语义固定为 **``x = 向前 / y = 向左 / z = 向上``**（由
#: ``server.rpent.ego_axes`` 映射到法兰哪根轴），可用 ``EgoAxes.basis()`` 一步换基到法兰系。
#: **0 位（关节全 0）时这一组轴与基座系重合**（dual piper 实测：法兰 ``+z`` = 基座 ``+x`` 即“前”、
#: 法兰 ``-x`` = 基座 ``+z`` 即“上”），臂一动则跟着末端走。没有 ``space`` 开关。
DELTA_FRAME = "tool"

#: ``look_at`` 的 ``keep``：保持不变的 xyz 取哪里——机器人侧目标位姿（缺省）还是实测位姿。
KEEP_TARGET = "target"
KEEP_MEASURED = "measured"
LOOK_AT_KEEPS = (KEEP_TARGET, KEEP_MEASURED)

#: ``look_at`` 转角超过它就在回执里标 ``large_rotation``（负载 / 线缆风险；不拒绝执行）。
LARGE_ROTATION_DEG = 60.0

# ---- RPent 协议 v1 握手（与 RPent ``robots/motrix_edge/env_client.py`` 对齐）----
RPENT_PROTOCOL = {"name": "motrix-edge-rpent", "major": 1, "minor": 0}
# 六项都是**已实现**的语义，不是占位声明：写命令的 command_id 幂等/对账、Edge 租约、
# 到位回执、原子观测信封、显式复位。缺一项 RPent 会拒绝连接。
RPENT_CAPABILITIES = (
    "command.idempotency",
    "command.reconciliation",
    "control.lease",
    "motion.arrival_receipt",
    "observation.atomic",
    "reset.explicit",
)

#: ``get_object_position`` 多帧稳健估计的代码兜底；部署可在 ``server.rpent.object_position`` 覆盖。
OBJECT_POSITION_SAMPLES = 5
OBJECT_POSITION_MIN_SAMPLES = 3
OBJECT_POSITION_MAX_FRAMES = 10
OBJECT_POSITION_OUTLIER_M = 0.03
OBJECT_POSITION_MAD_SCALE = 3.0

# ---- 服务 --------------------------------------------------------------------


class RpentService:
    """``POST /call`` 的控制器：把 RPent 的 ``env.*`` 方法转发到 edge 既有路径。

    ``node``：正在运行的 ``EdgeNode``——本服务只经
    :class:`~motrix_edge.server.rpent.node_view.EdgeNodeView` 读它（adapter / 观测缓存 / 实测频率 /
    会话）；运动写路径经 adapter（``rollout`` / ``reset``），采集回合经 ``CommandService``。
    ``commands``：``CommandService``（``capture_episode_*`` 走命令通道；缺省 None → 这些方法报不支持）。
    ``leases``：Edge 级 ``LeaseManager``（校验与取当前活跃租约）。
    ``base_cfg``：读 ``server.rpent`` 配置段（``lease_id`` 固定租约 / ``step_hz`` 动作节奏）。
    """

    # 免租约方法：自描述 / 握手，无副作用、不含图像——让 agent 在签发租约前就能协商能力
    LEASE_FREE_METHODS = frozenset({"healthz", "env.get_env_meta", "env.get_camera_meta"})

    def __init__(
        self,
        node,
        commands=None,
        leases: LeaseManager | None = None,
        *,
        depth=None,
        base_cfg: dict | None = None,
        lease_id: str | None = None,
        step_hz: float | None = None,
    ):
        self._view = EdgeNodeView(node)
        self._commands = commands
        self._leases = leases or LeaseManager()
        # 像素 → 3D 坐标（``env.get_object_position``）：复用 ``/v1/depth`` 的深度服务实例
        # （同源：同一份最新观测缓存 + 同一套标定外参）。未注入 → 该方法报 ``unavailable``。
        self._depth = depth
        cfg = dict(((base_cfg or {}).get("server") or {}).get("rpent") or {})
        # 末端（工具）系的轴命名（``ego_axes``；缺省 forward=+z / left=+x / up=+y）：
        # 现场自描述给 agent（它不该写死哪根轴是「前方」），也是 ``look_at`` 的指向轴。
        # 「前后左右上下」到底对应法兰哪根轴是现场事实，故可配 + 随回执 / 自描述回显。
        self._ego_axes = EgoAxes.from_mapping(cfg.get("ego_axes"))
        self._pinned_lease_id = lease_id if lease_id is not None else cfg.get("lease_id")
        self._step_hz = step_hz if step_hz is not None else cfg.get("step_hz")
        self._action_layout = cfg.get("action_layout")
        self._dry_run = bool(cfg.get("dry_run", False))
        # 观测图来源：native = 直读 adapter 原图（RPent 内联给模型，小物体要看得清）；
        # preview = 用 FrameManager 的降采样缓存（320x240，省带宽）。
        self._image_source = str(cfg.get("image_source") or "native").strip().lower()
        object_position = dict(cfg.get("object_position") or {})
        self._object_position_samples = max(int(object_position.get("samples", OBJECT_POSITION_SAMPLES)), 1)
        self._object_position_min_samples = min(
            max(int(object_position.get("min_samples", OBJECT_POSITION_MIN_SAMPLES)), 1),
            self._object_position_samples,
        )
        self._object_position_max_frames = max(
            int(object_position.get("max_frames", OBJECT_POSITION_MAX_FRAMES)),
            self._object_position_samples,
        )
        timeout_s = object_position.get("timeout_s")
        self._object_position_timeout_s = None if timeout_s is None else max(float(timeout_s), 0.01)
        self._object_position_outlier_m = max(float(object_position.get("outlier_m", OBJECT_POSITION_OUTLIER_M)), 0.0)
        self._object_position_mad_scale = max(float(object_position.get("mad_scale", OBJECT_POSITION_MAD_SCALE)), 0.0)
        settle = dict(cfg.get("settle") or {})
        # 到位容差：**按 MIT 实际稳态误差标定**（底层只有 P/D、**无重力 / 力矩前馈**，容差小于
        # 稳态误差时 `reached` 永远不成立）——edge.yml 只放**部署值**（偏松，先盖住静态误差），
        # 类兜底故意更紧（宁可判不出到位，也不误报）；参数与回执见 ``rpent/settle.py``。
        self._settle_config = SettleConfig.from_mapping(settle)
        self._handlers = {
            "healthz": self._healthz,
            "env.get_env_meta": self._get_env_meta,
            "env.get_camera_meta": self._get_camera_meta,
            "env.get_observation": self._get_observation,
            "env.get_robot_state": self._get_robot_state,
            "env.get_object_position": self._get_object_position,
            "env.get_task_language": self._get_task_language,
            "env.reset_home": self._reset,
            "env.capture_episode_start": self._capture_episode_start,
            "env.capture_episode_end": self._capture_episode_end,
            "env.translate_tool": self._move_delta,
            "env.translate_world": self._move_delta_abs,
            "env.offset_joints": self._move_joint_delta,
            "env.set_joint_positions": self._move_joint_abs,
            "env.rotate_tool": self._rotate_delta,
            "env.rotate_world": self._rotate_world,
            "env.move_to": self._move_to,
            "env.look_at": self._look_at,
            "env.set_gripper": self._set_gripper,
            "env.recover_joint_posture": self._recover_joint_posture,
            "env.step": self._step,
            "env.chunk_step": self._chunk_step,
            "env.rollout_actions": self._rollout_actions,
            "env.get_command_result": self._get_command_result,
        }
        # command_id → 终态回执：网络超时后 RPent 用 ``env.get_command_result`` 对账；
        # 同一 command_id 重放直接返回缓存，绝不重复动物理动作。
        self._command_results: OrderedDict[str, dict] = OrderedDict()
        self._command_lock = threading.Lock()
        self._commands_in_flight: set[str] = set()
        self._command_result_limit = 256
        self._local_motion_lock = threading.Lock()
        self._local_motion_revision = 0

    # ---- 入口 ---------------------------------------------------------------

    @property
    def methods(self) -> list[str]:
        """已实现的方法名（能力自省 / ``GET /v1/rpent``）。"""
        return sorted(self._handlers)

    def call(self, method: str, args: tuple = (), kwargs: dict | None = None, session_id: str | None = None) -> Any:
        """分派一次 RPC 调用；失败抛 :class:`RpentError`（由 HTTP 层转 ``ok=false`` 信封）。

        ``session_id`` 仅用于日志：edge 的授权载体是 Edge 级租约，不是 RPC 会话。
        """
        handler = self._handlers.get(str(method))
        if handler is None:
            raise RpentError(f"unknown RPC method: {method!r}", kind="unknown_method")
        # ``session_id`` 只进日志：edge 的授权载体是 Edge 级租约，不是 RPC 会话（多客户端排障用）
        debug_print("rpent", f"{method} [session={session_id or '-'}]", "DEBUG")
        if method not in self.LEASE_FREE_METHODS:
            self._require_lease()
        params = dict(kwargs or {})
        command_id = None
        if method != "env.get_command_result":
            raw_command_id = params.pop("command_id", None)
            if raw_command_id is not None:
                command_id = str(raw_command_id)
        config = self._settle_config.with_override(params.get("settle"))
        if command_id is not None:
            with self._command_lock:
                cached = self._command_results.get(command_id)
                if cached is not None:
                    return dict(cached)
                if command_id in self._commands_in_flight:
                    raise RpentError(f"command {command_id!r} is still executing", kind="in_progress")
                self._commands_in_flight.add(command_id)
        receipt_token = _motion_receipt.set(None)
        config_token = _motion_config.set(config)
        baseline_token = _frame_baseline.set(None)
        seq_token = _sample_seq.set(0)
        revision_token = _applied_revision.set(None)
        try:
            try:
                try:
                    result = handler(*tuple(args or ()), **params)
                except _MotionIncomplete as exc:
                    result = {"ok": False, **unreached(str(exc))}
                if method == "env.set_gripper" and isinstance(result, dict):
                    result.setdefault("grasp_status", "unknown")
                receipt = _motion_receipt.get()
                if receipt is not None and isinstance(result, dict):
                    result.update(receipt)
            except RpentError as exc:
                if command_id is None:
                    raise
                self._remember_command(command_id, self._failed_command_receipt(command_id, str(exc), exc.kind))
                raise
            except Exception:
                if command_id is None:
                    raise
                self._remember_command(command_id, {"ok": False, "command_id": command_id, "command_status": "unknown"})
                raise
            if command_id is not None:
                result = self._finalize_command(command_id, result)
                if isinstance(result, dict) and result.get("ok") is False:
                    # 外层信封必须走 ok=false，RPent 才会调用 ``env.get_command_result`` 对账；
                    # 终态已缓存，对账拿到 rejected / unknown，不会被误当成成功。
                    raise RpentError(
                        str(result.get("error") or result.get("reason") or "command failed"),
                        kind=str(result.get("kind") or "state"),
                    )
            return result
        finally:
            if command_id is not None:
                with self._command_lock:
                    self._commands_in_flight.discard(command_id)
            _motion_receipt.reset(receipt_token)
            _motion_config.reset(config_token)
            _frame_baseline.reset(baseline_token)
            _sample_seq.reset(seq_token)
            _applied_revision.reset(revision_token)

    # ---- command_id 回执 / 对账 ---------------------------------------------

    def _get_command_result(self, command_id: str | None = None) -> dict:
        """``env.get_command_result``：按 command_id 查已落地的终态回执（对账用）。

        未见过 / 仍在执行 → ``command_status: "unknown"``：RPent 会转 ``CommandOutcomeUnknown``，
        要求人工确认机器人状态，而不是重发一次可能已经执行的动作。
        """
        name = str(command_id or "").strip()
        if not name:
            raise RpentError("get_command_result: command_id is required", kind="argument")
        cached = self._cached_command(name)
        if cached is None:
            return {"ok": False, "command_id": name, "command_status": "unknown"}
        return dict(cached)

    def _cached_command(self, command_id: str) -> dict | None:
        with self._command_lock:
            cached = self._command_results.get(command_id)
            return dict(cached) if cached is not None else None

    def _remember_command(self, command_id: str, receipt: dict) -> None:
        with self._command_lock:
            self._command_results[command_id] = dict(receipt)
            self._command_results.move_to_end(command_id)
            while len(self._command_results) > self._command_result_limit:
                self._command_results.popitem(last=False)

    def _finalize_command(self, command_id: str, result: Any) -> dict:
        """给写命令结果补上 ``command_id`` / 终态 ``command_status``，并写入对账缓存。"""
        receipt = dict(result) if isinstance(result, dict) else {"ok": False}
        receipt["command_id"] = command_id
        receipt["command_status"] = self._terminal_status(receipt)
        self._remember_command(command_id, receipt)
        return receipt

    def _failed_command_receipt(self, command_id: str, error: str, kind: str) -> dict:
        receipt = {"ok": False, "error": error, "kind": kind, "command_status": "rejected"}
        receipt["command_id"] = command_id
        return receipt

    @staticmethod
    def _terminal_status(result: dict) -> str:
        """写命令的终态：只有明确拒绝才 rejected；可能已到机器人但未确认 → unknown。"""
        execution = result.get("execution_status")
        if execution == "unconfirmed":
            return "unknown"
        if execution == "rejected" or result.get("ok") is False:
            return "rejected"
        return "completed"

    # ---- 租约 ---------------------------------------------------------------

    def lease_status(self) -> dict:
        """租约解析结果（``GET /v1/rpent`` / ``env.get_env_meta`` 展示与排障用）。

        ``satisfied`` 的语义是**租约现在可用**（能通过 ``require``），不是“解析出了 id”：
        配了 pinned ``lease_id`` 但该租约未安装 / 未生效 / 已过期时，``satisfied`` 为 ``false``
        并给出 ``reason``（否则会在调用时才报 ``kind=lease``，白跑一轮）。
        另带 ``expires_at`` / ``expires_in_s``：RPent 连上就 ``env.reset_home``，启动阶段用它们
        自检「有没有租约」「租约能不能盖住整轮 run」（缺口 → 中途变 ``kind=lease``）。
        """
        lease_id = self._resolve_lease_id()
        info = self._leases.status() or {}
        matches = lease_id is not None and info.get("lease_id") == lease_id
        state = info.get("state") if matches else None
        usable = matches and state == LeaseState.ACTIVE.value
        expires_at = info.get("expires_at") if matches else None
        return {
            "lease_id": lease_id,
            "source": "pinned" if self._pinned_lease_id else ("active" if lease_id else None),
            "satisfied": bool(usable),
            "required": True,  # 写方法与 env.reset_home 都要租约（自描述方法免）
            "state": state,
            "expires_at": expires_at,
            "expires_in_s": seconds_until(expires_at),
            "reason": None
            if usable
            else (
                f"resolved lease {lease_id!r} is not installed / not active (state={state})"
                if lease_id
                else "no Edge lease installed (no active lease)"
            ),
        }

    def settle_status(self) -> dict:
        """到位等待与下发模式自描述（回执里的 ``reached`` 靠它；``dry_run`` 让 agent 启动就能告警）。"""
        return {
            "enabled": self._settle_config.enabled,
            "pos_tol_m": self._settle_config.pos_tol,
            "rot_tol_rad": self._settle_config.rot_tol,
            "joint_tol_rad": self._settle_config.joint_tol,
            "gripper_tol": self._settle_config.gripper_tol,
            "max_sample_age_s": self._settle_config.max_sample_age_s,
            "timeout_s": self._settle_config.timeout_s,
            "max_timeout_s": self._settle_config.max_timeout_s,
            "target_wait_s": self._settle_config.target_wait_s,
            "dwell_s": self._settle_config.dwell_s,
            "gripper_dwell_s": self._settle_config.gripper_dwell_s,
            "grasp_gap": self._settle_config.grasp_gap,
            "gripper_blocked_s": self._settle_config.gripper_blocked_s,
            "image_source": self._image_source,
            "dry_run": self._dry_run,
            "action_layout": self._action_layout or None,
        }

    def _resolve_lease_id(self) -> str | None:
        """写 / 读方法的租约 id：配置固定租约优先，否则取当前活跃租约。"""
        if self._pinned_lease_id:
            return str(self._pinned_lease_id)
        return self._leases.status().get("lease_id")

    def _require_lease(self) -> str | None:
        """校验租约（与 ``/v1/commands`` / ``/v1/preview`` 同规则）：无活跃租约即拒绝。"""
        lease_id = self._resolve_lease_id()
        try:
            self._leases.require(lease_id)
        except LeaseError as exc:  # 租约层唯一异常：缺失 / 不匹配 / 过期 / 已撤销
            raise RpentError(
                f"{exc} (no active Edge lease for the RPent face; install a lease first or pin server.rpent.lease_id)",
                kind="lease",
            ) from exc
        return lease_id

    # ---- 自描述 -------------------------------------------------------------

    def _healthz(self) -> dict:
        """存活探针（RPent 连接前轮询它）；免租约。"""
        return {"status": "ok"}

    def _get_env_meta(self) -> dict:
        """环境自描述：能力 / 动作空间 / 臂 / 相机 / 观测布局（RPent 用于工具协商）。

        ``explicit_reset_only: true`` 是 RPent 的硬要求（agent 显式复位，env 不在连接时偷偷复位）
        ——edge 本来就不隐式复位（``reset`` 只设 home 目标），故直接声明。
        ``lease`` / ``settle`` 让 agent 在启动阶段就知道“写操作会不会被拒”“原语会不会阻塞到到位”。
        """
        view = self._view
        arms = view.arms
        pose_dim = view.value_dim(ActionSpace.POSE)
        qpos_stride = self._qpos_stride(ActionSpace.JOINT)
        meta = {
            "ok": True,
            "protocol": dict(RPENT_PROTOCOL),
            "capabilities": list(RPENT_CAPABILITIES),
            "edge": {"adapter_name": view.adapter_name, "adapter_type": view.adapter_type, "node_state": view.state},
            "explicit_reset_only": True,
            # RPent 侧一帧动作 = 一条 **qpos**（每臂「值 + 夹爪」：joint / pose 各 6 + 夹爪 1）
            "action_dim": qpos_stride * len(arms),
            "action_space": ActionSpace.JOINT.value,
            "action_spaces": [space_value(space) for space in view.action_spaces],
            "action_group": {
                "method": "env.rollout_actions",
                "executor_prefix": "arm/",
                "atomic_target_commit": True,
                "waits_for_arrival": self._settle_config.enabled,
                "supported": view.adapter is not None
                and type(view.adapter).rollout_actions is not RobotAdapter.rollout_actions,
            },
            "action_dim_per_arm": qpos_stride,
            "cartesian_dim_per_arm": CARTESIAN_QPOS_DIM_PER_ARM,
            "pose_dim_per_arm": pose_dim,
            # 位姿约定：读（``observations/pose``）与写（``pose`` 动作）同系，均为 `xyz + rpy`
            "pose_convention": "xyz_rpy" if pose_dim else None,
            # 读（位姿值）与写（pose 动作）必须同系；机器人侧用哪个系由它自己声明
            "pose_frame": view.pose_frame,
            # 该系的原点在法兰外的偏移（米，逐臂）；非 tcp 系 → None（见「末端 TCP」设计文档）
            "tcp_offset": view.tcp_offset,
            "gripper_range": [0.0, 1.0],  # 0 = 闭合，1 = 张开（独立 gripper 空间，每臂 1 维）
            "arms": arms,
            "all_arms": view.all_arms,
            # ``env.get_observation`` 返回的键（相机按名展开）；``qpos`` = 状态向量、``action`` = 目标向量
            "observation_keys": ["states", "qpos", "gripper", "pose", "action", "raw_camera_frames", "images"],
            "call_endpoint": "/call",
            # 末端（工具）系的轴命名（``space`` 已删：增量**只**有末端系语义）/ ``look_at`` 的指向轴
            # 都是**装配事实**，由本字段自描述（RPent 侧不要写死），现场可改 ``server.rpent.ego_axes``。
            "ego_axes": self._ego_axes.as_dict(),
            "delta_frame": DELTA_FRAME,
            "delta_axes": ["forward", "left", "up"],
            "translate_tool": {"input_frame": "tool", "delta_axes": ["forward", "left", "up"], "unit": "m"},
            "translate_world": {"input_frame": "world", "delta_axes": ["x", "y", "z"], "unit": "m"},
            "rotate_tool": {"input_frame": "tool", "delta_axes": ["forward", "left", "up"], "unit": "rad"},
            "rotate_world": {"input_frame": "world", "delta_axes": ["x", "y", "z"], "unit": "rad"},
            "set_joint_positions": {
                "unit": "rad",
                "joint_dim_per_arm": view.value_dim(ActionSpace.JOINT),
                "mode": "absolute",
            },
            "offset_joints": {
                "unit": "rad",
                "joint_dim_per_arm": view.value_dim(ActionSpace.JOINT),
                "base": "target",
                "action_space": ActionSpace.JOINT_DELTA.value,
                "supported": view.supports(ActionSpace.JOINT_DELTA),
            },
            "move_to": {
                "input_frame": "world",
                "rpy_optional": True,
                "without_rpy": "robot_ik_grasp_pose_or_keep_target",
            },
            "look_at": {
                "pointing_axis": self._ego_axes.forward,
                "roll": ROLL_FREE,
                "keeps": list(LOOK_AT_KEEPS),
                "large_rotation_deg": LARGE_ROTATION_DEG,
                "input_frame": "world",
                # ``world`` 点会被换算到**该臂基座系**再算方向（见 ``_point_in_arm_base``）：
                # 非 ``left`` 臂要有外参，否则报 ``uncalibrated``。
                "world_arm": WORLD_ARM,
            },
            "object_position": {
                "input": "normalized u / v",
                "source": "/v1/depth",
                "sampling": self._object_position_sampling_config(),
            },
            "capture_episode": {
                "session_managed_by_caller": True,
                "start_required_meta": ["operator", "task_name", "runtime_context"],
            },
            "lease": self.lease_status(),
            "settle": self.settle_status(),
            **self._camera_payload(),
        }
        return meta

    def _camera_payload(self) -> dict:
        """相机段（``cameras`` / ``agent_observation`` / 观测映射）—— ``get_env_meta`` 与
        ``get_camera_meta`` **共用同一实现**：RPent 的 ``dump_state`` 只读 ``get_camera_meta``
        来决定内联哪几路图，两处一旦不一致就会变成“只给路径不给图”（模型盲跑）。
        """
        view = self._view
        images = view.images()
        camera_names = view.cameras
        preview_size = view.image_size()
        # 相机名必须是合法的 artifact 基名（RPent 的 ``EnvState._validate_name`` 拒 ``.`` / ``/``）：
        # ``raw_camera_frames`` 的 key 会被直接当成 PNG 文件名，而 ``inline_cameras`` 必须与之同名。
        native = {name: list(images.get(name) or preview_size) for name in camera_names}
        return {
            "cameras": native,  # 相机原生分辨率（观测图按它给原图）
            "enabled_cameras": camera_names,
            "image_size": list(preview_size),  # FrameManager 预览缓存尺寸（WebRTC）
            "observation_image_size": list(next(iter(native.values()), preview_size)),
            "image_source": self._image_source,
            # RPent 的 ``agent_observation``：哪几路相机进模型上下文（其余只落盘，省 token）
            "agent_observation": {
                "inline_cameras": camera_names[:4],  # RPent 只认 4 个 inline 字节键
                "auxiliary_cameras": camera_names[4:],
            },
            "observation_camera_map": {},  # 我方帧按相机名直出，无别名映射
            "projection_views": {},
        }

    def _get_camera_meta(self) -> dict:
        """相机元信息（RPent 用于解析观测键 / 落盘命名 / **内联哪几路图**）；免租约。

        RPent 的 ``dump_state`` 把本返回值存在该 step 的 ``camera_meta.json``，``view_camera_meta``
        再从文件里读；内联相机名必须与落盘 PNG 基名一致（不能带 ``.png`` 或路径）。
        """
        return {
            "ok": True,
            "encoding": "uint8 HWC (RGB)",  # 解码自观测 JPEG；RPent 侧可直接写 PNG
            **self._camera_payload(),
        }

    # ---- 观测 ---------------------------------------------------------------

    def _get_observation(self) -> dict:
        """当前观测：``states``（同帧 qpos）+ qpos / pose + 全部启用相机的 uint8 帧。

        RPent 的 ``base`` client 要求返回里带 ``states``（缓存为 ``wrapped_state_vector``）；
        ``raw_camera_frames`` 按相机名直出（RPent 的落盘循环按名字写 ``<camera>.png``）。
        图像**必须是 ndarray**（RPent 侧 ``np.asarray`` 后写 PNG），不接受 JPEG bytes；
        默认给**原图**（相机原生分辨率）。
        """
        return self._observation_payload()

    def _get_robot_state(self) -> dict:
        """机器人状态快照：扁平 qpos / pose / 每臂夹爪 + **每臂状态块** + ``wrapped_state_vector``。

        每臂块（``left_arm`` / ``right_arm``）是 RPent 机器人包的期望形态（其 VLA 技能与健康
        判定读它）：``arm_joint_position``（每臂 qpos 段，含夹爪）、``gripper_open``、
        ``tcp_pose`` = ``[x, y, z, qx, qy, qz, qw]``（与 RPent 的 ``Rotation.from_quat`` 一致，
        坐标/长度单位 = 米；而扁平 ``pose`` 是 edge 原生的 ``xyz + rpy``）。
        """
        frame = self._view.frame()
        payload = self._observation_payload(frame=frame, with_images=False)
        return {
            "ok": True,
            "qpos": payload["qpos"],
            "pose": payload["pose"],
            "arms": payload["arms"],
            "gripper": self._gripper_values(frame),
            "wrapped_state_vector": payload["states"],
            **self._arm_state_blocks(frame),
        }

    def _arm_state_blocks(self, frame: dict) -> dict:
        """每臂状态块（RPent 形态）：``<arm>_arm`` → 关节位置 / 夹爪开合 / quat 位姿。

        ``frame`` 由调用方给定：状态块与同一拍的 qpos / pose 同源（不能各自再取一次缓存）。
        """
        _adapter, arms = self._view.require_adapter_with_arms()
        if not arms:
            return {}
        qpos = self._qpos(ActionSpace.JOINT, frame=frame)
        pose_per_arm = self._view.value_dim(ActionSpace.POSE)
        pose = as_float_array(frame.get(KEY_POSE)) if pose_per_arm > 0 else None
        stride = self._qpos_stride(ActionSpace.JOINT)
        blocks = {}
        for index, arm in enumerate(arms):
            block: dict = {}
            if qpos is not None and qpos.size >= stride * (index + 1):
                segment = qpos[index * stride : (index + 1) * stride]
                block["arm_joint_position"] = segment
                block["gripper_open"] = bool(float(segment[-1]) >= 0.5)
            if pose is not None and pose_per_arm >= 6 and pose.size >= pose_per_arm * (index + 1):
                arm_pose = pose[index * pose_per_arm : (index + 1) * pose_per_arm]
                if arm_pose.size == pose_per_arm:
                    block["tcp_pose"] = np.concatenate([arm_pose[:3], matrix_to_quat(rpy_to_matrix(arm_pose[3:6]))])
            if block:
                blocks[f"{arm}_arm"] = block
        return blocks

    def _get_task_language(self) -> str | None:
        """当前任务语言描述：推理会话的 prompt（无会话 / 未设置 → ``None``）。"""
        return self._view.prompt

    def _observation_payload(
        self,
        *,
        frame: dict | None = None,
        source: str | None = None,
        with_images: bool = True,
        native_images: bool = True,
    ) -> dict:
        """观测帧 → RPC 载荷（键名对齐 RPent 期望 + 保留 edge 原生字段）。

        ``frame`` / ``source`` 由调用方给定时**不再自行取帧**：一帧只取一次，状态 / 夹爪 / 图像
        都取自同一拍（杜绝混拍）；缺省才在这里解析（见 :meth:`_payload_frame`）：
        ``image_source: native`` 时直读 ``adapter.observe()``——**原图 + 同一拍的 qpos / pose**，
        保证「图与状态同时刻」（RPent 会原样落盘 PNG 并内联给模型，降采样会让小物体看不清）；
        读失败 / 配了 ``preview`` 则回落 ``FrameManager`` 缓存（降采样，但永不缺帧）。
        ``native_images=False``（动作块的逐帧观测，面向 VLA、不喂 LLM）直接走缓存，省带宽。
        """
        if frame is None:
            frame, source = self._payload_frame(self._view.frame(), native_images=native_images)
        qpos = as_float_array(frame.get(KEY_QPOS))
        gripper = self._gripper_slots(frame, max(len(self._view.arms), 1))
        pose = as_float_array(frame.get(KEY_POSE))
        # RPent 的 ``states`` = ``wrapped_state_vector`` = 实测 qpos（每臂「值 + 夹爪」交错）
        states = self._state_vector(frame)
        payload: dict = {
            "observation_id": uuid.uuid4().hex,
            "captured_at_s": time.time(),
            "states": states,  # RPent：agent 侧 wrapped_state_vector
            "qpos": qpos,
            "gripper": gripper,  # 夹爪（状态向量每臂块的末位，扁平每臂 1 维——展示 / 工具用）
            "pose": pose,
            "arms": self._view.arms,
            "action": as_float_array(frame.get(KEY_ACTION)),
            "joint_target": as_float_array(frame.get(KEY_JOINT_TARGET)),
            "image_source": source,
            "robot_state": {
                "qpos": qpos,
                "pose": pose,
                "arms": self._view.arms,
                "gripper": self._gripper_values(frame),
                "wrapped_state_vector": states,
                **self._arm_state_blocks(frame),
            },
            "camera_meta": self._camera_payload(),
        }
        if with_images:
            frames = self._camera_frames(frame)
            payload["raw_camera_frames"] = frames  # RPent 落盘循环的键
            payload["images"] = sorted(frames)  # 本拍返回的相机名（RPent 记录用）
            payload["image_block_order"] = sorted(frames)
        return payload

    def _payload_frame(self, cached: dict, *, native_images: bool) -> tuple[dict, str]:
        """本拍载荷用的帧 + 来源标签（``native`` / ``preview``）——与状态值同拍的前提。"""
        native = self._observe_native() if native_images else None
        return (native, self._image_source) if native is not None else (cached, "preview")

    def _observe_native(self) -> dict | None:
        """直读 adapter 原图观测（``image_source: preview`` / 无 adapter / 读失败 → ``None``）。"""
        if self._image_source != "native":
            return None
        adapter = self._view.adapter
        if adapter is None:
            return None
        try:
            return adapter.observe()
        except Exception as exc:  # noqa: BLE001 瞬态无帧 / 机器人忙 → 回落缓存，不让 RPC 失败
            debug_print("rpent", f"native observation failed ({exc}); using cached frame", "WARNING")
            return None

    def _camera_frames(self, observation: dict) -> dict[str, np.ndarray]:
        """观测里的相机帧 → ``{相机名: uint8 HWC RGB ndarray}``（JPEG 解码，非空时）。"""
        frames: dict[str, np.ndarray] = {}
        for key, value in observation.items():
            if not (isinstance(key, str) and key.startswith(CAMERA_PREFIX)):
                continue
            array = decode_jpeg(value)
            if array is not None:
                frames[key[len(CAMERA_PREFIX) :]] = array
        return frames

    def _gripper_slots(self, frame: dict, count: int, *, source: str = SOURCE_MEASURED) -> np.ndarray | None:
        """``source`` 那条 **qpos** 里每臂的**夹爪槽**（每臂末位）→ 扁平 ``count`` 维。

        夹爪与值段同属一条 qpos / action，按每臂块末位读取。
        """
        values = as_float_array(frame.get(_VALUE_KEYS[source][0]))
        stride = self._qpos_stride(ActionSpace.JOINT)
        if values is None or stride <= 0 or values.size < stride * count:
            return None
        return values[: stride * count].reshape(count, stride)[:, -1].copy()

    def _gripper_values(self, frame: dict) -> dict[str, float]:
        """每启用臂的夹爪**实测**值（状态向量的夹爪槽；无臂概念 → ``{"": value}``）。

        供 ``env.get_robot_state`` 展示——「到了没」看实测，与基座（取 ``action`` 的目标夹爪）分开。
        """
        arms = self._view.arms
        gripper = self._gripper_slots(frame, max(len(arms), 1))
        if gripper is None or gripper.size == 0:
            return {}
        if not arms:
            return {"": float(gripper[0])}
        if gripper.size < len(arms):
            return {}
        return {arm: float(gripper[index]) for index, arm in enumerate(arms)}

    # ---- qpos（每臂「值 + 夹爪」拼装）读写 --------------------------------------
    def _qpos(self, space: ActionSpace, *, frame: dict, source: str = SOURCE_MEASURED) -> np.ndarray | None:
        """读一条 **qpos**（每臂「值 + 夹爪」交错，扁平 ``臂数 × stride``）；读不到 → ``None``。

        ``space`` 决定**值段**语义（joint / pose —— 真正的控制内容），``source`` 决定读目标还是实测
        （观测键的唯一定义点见 ``_VALUE_KEYS``）：joint 的值段**就是**那条 qpos（``action`` / ``qpos``
        自带夹爪槽）；pose 的值段来自 ``pose_target`` / ``pose``（每臂 6 维、不含夹爪），夹爪槽从
        **同来源**的 joint 向量每臂末位补上——两侧同源，不会拼出「目标值 + 实测夹爪」这种混合基准。

        ``frame`` **必传**（不给缺省）：默认取缓存帧最容易拼出**错拍**的向量，故强制调用方声明用哪一帧
        （要当前帧就自己先 ``self._view.frame()`` 一次）。
        """
        if space is ActionSpace.GRIPPER:
            return None
        stride = self._qpos_stride(space)
        count = max(len(self._view.arms), 1)
        joint_key, pose_key = _VALUE_KEYS[source]
        values = as_float_array(frame.get(joint_key if space is ActionSpace.JOINT else pose_key))
        if stride <= 0 or values is None:
            return None
        if space is ActionSpace.JOINT:
            return values[: stride * count].astype(np.float32) if values.size >= stride * count else None
        value_dim = stride - 1
        gripper = self._gripper_slots(frame, count, source=source)
        if gripper is None or values.size < value_dim * count:
            return None
        blocks = [
            np.concatenate([values[index * value_dim : (index + 1) * value_dim], [gripper[index]]])
            for index in range(count)
        ]
        return np.concatenate(blocks).astype(np.float32)

    def _qpos_base(self, space: ActionSpace, frame: dict) -> tuple[np.ndarray | None, str | None]:
        """写原语的基座 → ``(qpos, source)``：**优先目标**，机器人没发布目标才**整体**退实测。

        为什么不用实测当基座：底层是 MIT 力矩控制，实测恒落后目标一个稳态误差（``τ_gravity / kp``，
        可达 0.05–0.25 rad）——拿实测当基座会把这次的误差写进新目标（逐个原语累积），并把还没走完的
        运动拽回实测值。退避时值段与夹爪槽一起退（``_qpos`` 保证同源），不拼混合基准。
        """
        for source in (SOURCE_TARGET, SOURCE_MEASURED):
            vector = self._qpos(space, frame=frame, source=source)
            if vector is not None:
                return vector, source
        return None, None

    # ---- 控制（转发到既有路径）-----------------------------------------------

    def _reset(self) -> dict:
        """Reset through the robot's synchronous reset, then wait for fresh home feedback."""
        before = self._view.frame()
        states = self._state_vector(before)
        if self._dry_run:
            return {"ok": True, "state": "dry_run", "states": states, **self._dry_run_receipt()}
        adapter = self._view.require_adapter()
        self._dispatch_target(lambda: adapter.reset() or True)
        config = _motion_config.get() or self._settle_config
        arms = self._view.arms
        # reset 已同步应用（HTTP 200 = 控制线程已设置 home 目标）：只认下发后的新鲜目标，
        # 不拿复位前那一帧当结果；目标由机器人配置决定（Edge 不假设 HOME 常量等于 init_joint）。
        reference = self._confirmed_target(ActionSpace.JOINT, config)
        if self._motion_interrupted():
            return {"ok": True, "state": "ready", "states": states, "reached": False, "interrupted": True}
        indices = self._arm_indices(None, arms)
        # 只有复位**真的改了夹爪目标**才把开合度纳入到位判定：夹着物体时实测永远匹配不上
        # init_gripper，把「夹爪没张开」当成「关节没回 home」会白等一个停滞窗口。
        gated = reference if self._gripper_target_changed(before, reference, config) else None
        arrival = (
            self._settle_action(reference, indices, ActionSpace.JOINT, gripper_target=gated)
            if reference is not None
            else unreached("reset target unavailable")
        )
        return {"ok": True, "state": "ready", "states": states, **arrival}

    def _capture_episode_start(
        self,
        operator: str | None = None,
        task_name: str | None = None,
        runtime_context: dict | None = None,
        meta: dict | None = None,
    ) -> dict:
        """同步 RPent 数采元信息并开始一轮 episode；采集 session 由调用方管理。

        元信息必须在 ``capture/episode/start`` 前通过 ``capture/sync`` 写入，因为 collector
        会在 start 时快照本轮基线。显式参数覆盖 ``meta`` 中的同名保留字段，避免调用方意外
        传入两套互相矛盾的采集人 / 任务 / 运行时上下文。
        """
        if meta is not None and not isinstance(meta, dict):
            raise RpentError("capture_episode_start: meta must be an object", kind="argument")

        normalized: dict[str, Any] = {}
        for key, value in {"operator": operator, "task_name": task_name}.items():
            if not isinstance(value, str) or not value.strip():
                raise RpentError(f"capture_episode_start: {key} must be a non-empty string", kind="argument")
            normalized[key] = value.strip()
        if not isinstance(runtime_context, dict) or not runtime_context:
            raise RpentError("capture_episode_start: runtime_context must be a non-empty object", kind="argument")
        try:
            json.dumps(runtime_context, ensure_ascii=False)
        except (TypeError, ValueError) as exc:
            raise RpentError(
                "capture_episode_start: runtime_context must be JSON-serializable", kind="argument"
            ) from exc
        normalized["runtime_context"] = runtime_context

        capture_meta = dict(meta or {})
        capture_meta.update(normalized)
        if self._dry_run:
            return {"ok": True, "recording": False, "meta": capture_meta, **self._dry_run_receipt()}

        synced = self._invoke_command("capture/sync", {"meta": capture_meta})
        started = self._invoke_command("capture/episode/start")
        return {"ok": True, "recording": True, "meta": capture_meta, "sync": synced, "start": started}

    def _capture_episode_end(self) -> dict:
        """保存并结束当前 episode；不退出调用方已经进入的采集 session。"""
        if self._dry_run:
            return {"ok": True, "recording": False, **self._dry_run_receipt()}
        ended = self._invoke_command("capture/episode/end")
        return {"ok": True, "recording": False, "end": ended}

    def _recover_joint_posture(self, reason: str = "", return_to_start: bool = True, settle: Any = None) -> dict:
        """``env.recover_joint_posture`` → 关节回 home、**保持各夹爪开合**（与 RPent 工具描述一致）。

        关节目标 = 每启用臂的 ``HOME["joint"]`` 关节段 + **夹爪基座**（目标优先，见 ``_qpos_base``）
        → ``rollout(joint)``；adapter 没声明关节 home → 退回 ``adapter.reset()``（回执以 ``fallback``
        标注，不静默换语义）。默认阻塞到到位（``settle``）。

        夹爪取**目标**而不是实测：与 ``env.set_gripper`` 同规则——拿实测当基座会把 MIT 稳态误差写进
        新目标，并在上一条夹爪目标还没走完时把它拽回实测值（“保持已夹持物”就保不住了）。
        回执 ``source`` 标注夹爪基座的实际来源（``target`` / ``measured``）。

        ``return_to_start`` 只**回执回显**（本实现回的都是 ``HOME["joint"]``）：RPent 工具签名
        里带它，语义待定，不假装支持。
        """
        adapter, arms = self._view.require_adapter_with_arms()
        frame = self._view.frame()
        reply = {"ok": True, "reason": str(reason or ""), "return_to_start": bool(return_to_start)}
        target, source = self._recover_target(arms, frame)
        if target is None:  # 无关节 home 声明：只能退回整体复位（含夹爪），回执如实标注
            reset_result = self._reset()
            return {
                **reply,
                "fallback": "adapter.reset()",
                "gripper_preserved": False,
                "source": source,
                "states": self._state_vector(frame),
                **reset_result,
            }
        reply = {
            **reply,
            "gripper_preserved": True,
            "source": source,
            "target": target,
            "states": self._state_vector(frame),
        }
        return {**reply, **self._send_qpos(target, ActionSpace.JOINT, list(range(len(arms) or 1)), settle)}

    def _gripper_target_changed(self, before: dict, after: np.ndarray | None, config: SettleConfig) -> bool:
        """复位前后的**夹爪目标**是否真的变了（变化量 > 到位容差才算变）。

        读不到复位前的目标 → 视为没变：调用方（reset）只关心“本次是否在改夹爪”，
        拿不到证据时不做门控，避免夹着物体空等。
        """
        if after is None:
            return False
        count = max(len(self._view.arms), 1)
        previous = self._gripper_slots(before, count, source=SOURCE_TARGET)
        if previous is None:
            return False
        stride = self._qpos_stride(ActionSpace.JOINT)
        current = np.asarray(after, dtype=np.float64).reshape(-1)
        if stride <= 0 or current.size < stride * count:
            return False
        slots = [index * stride + stride - 1 for index in range(count)]
        return bool(np.max(np.abs(current[slots] - previous)) > config.gripper_tol)

    def _recover_target(self, arms: list[str], frame: dict) -> tuple[np.ndarray | None, str | None]:
        """关节回 home + 保持夹爪开合 → ``(qpos 目标, 夹爪来源)``；无关节 home 声明 → ``(None, None)``。

        关节段取 ``HOME["joint"]`` 常量（**不必读当前关节角**，故机器人当下发的是位姿也能回 home）；
        夹爪槽取**基座**（``_qpos_base``：目标优先、缺目标整体退实测）——与 ``set_gripper`` 同一口径，
        所以「保持已夹持物」保得住。夹爪读不到 → 按全开处理（不静默拢住）。
        """
        home = self._view.home(ActionSpace.JOINT)
        value_dim = self._view.value_dim(ActionSpace.JOINT)
        stride = self._qpos_stride(ActionSpace.JOINT)
        if not home or value_dim <= 0:
            return None, None
        base, source = self._qpos_base(ActionSpace.JOINT, frame)
        parts: list[np.ndarray] = []
        for index, _arm in enumerate(arms or [""]):
            arm_home = home[index * value_dim : (index + 1) * value_dim]
            if len(arm_home) != value_dim:
                return None, None
            slot = index * stride + value_dim  # 夹爪槽 = 每臂末位
            grip = float(base[slot]) if base is not None and base.size > slot else 1.0
            parts.append(np.concatenate([np.asarray(arm_home, dtype=np.float32), [grip]]))
        return np.concatenate(parts).astype(np.float32), source

    def _move_delta(
        self,
        *args,
        arm: str | None = None,
        delta_xyz: Any = None,
        settle: Any = None,
    ) -> dict:
        """``env.translate_tool``：**沿末端语义轴**的相对位移 → 下发 ``pose_delta`` 增量。

        ``delta_xyz``（米）的分量固定为 **``x = 向前 / y = 向左 / z = 向上``**（0 位时与基座系一致：
        实测法兰 ``+z`` = 基座 ``+x``（前）、法兰 ``-x`` = 基座 ``+z``（上）），再由 ``ego_axes``
        映射到法兰哪根轴——**不是**“直接拿法兰 xyz”（那在 0 位会变成往下走）。上位用当前**目标位姿**
        的姿态换算到该臂基座系（``d_base = R_cur · d_tool``），叠加仍归机器人侧（见 ``_delta_tool_frame``）。
        """
        arm, delta = split_arm_and_vector(args, arm, delta_xyz, "delta_xyz", expected=3)
        return self._delta_tool_frame(arm, delta, what="translate_tool", offset=0, settle=settle)

    def _rotate_delta(
        self,
        *args,
        arm: str | None = None,
        delta_rpy: Any = None,
        settle: Any = None,
    ) -> dict:
        """``env.rotate_tool``：**绕末端语义轴**的相对姿态（``delta_rpy`` 弧度）。

        “左右转 / 上下转 / 自转” = 绕 **``z = 向上`` / ``y = 向左`` / ``x = 向前``** 三轴（0 位时与基座系
        一致），由 ``ego_axes`` 映射到法兰轴后换基：``ΔR_flange = M · ΔR_semantic · Mᵀ``，再算
        **chart 增量**下发。不下发 ``matrix_to_rpy(R · ΔR · Rᵀ)``：机器人把 rpy **逐分量相加**，
        两者在目标 ``pitch`` 不为 0 时差得很多（``pitch=45°`` 绕轴转 20° 偏 10.7°）——见 ``chart_increment``。
        """
        arm, delta = split_arm_and_vector(args, arm, delta_rpy, "delta_rpy", expected=3)
        return self._delta_tool_frame(arm, delta, what="rotate_tool", offset=3, settle=settle)

    def _rotate_world(
        self,
        *args,
        arm: str | None = None,
        delta_rpy: Any = None,
        settle: Any = None,
    ) -> dict:
        """绕固定 world 轴旋转，保持当前目标作用点位置（TCP / 法兰）。

        world 旋转左乘当前朝向；下发的是换到各臂基座系后的 RPY chart 差，
        由机器人叠加到目标。多轴输入按 Rz(dz) @ Ry(dy) @ Rx(dx) 组合。
        """
        arm, delta = split_arm_and_vector(args, arm, delta_rpy, "delta_rpy", expected=3)
        if not np.all(np.isfinite(delta)):
            raise RpentError("delta_rpy must contain finite angles", kind="argument")
        adapter, arms = self._view.require_adapter_with_arms()
        if not self._view.supports(ActionSpace.POSE_DELTA):
            raise RpentError("rotate_world requires pose_delta capability", kind="unsupported")
        indices = self._arm_indices(arm, arms)
        stride = self._qpos_stride(ActionSpace.POSE)
        snapshot = self._qpos(ActionSpace.POSE, frame=self._view.frame(), source=SOURCE_TARGET)
        vector = np.zeros(stride * max(len(arms), 1), dtype=np.float32)
        converted: list[np.ndarray] = []
        rotation_world = rpy_to_matrix(delta)
        for index in indices:
            start = index * stride
            rpy = None if snapshot is None else snapshot[start + 3 : start + 6]
            if rpy is None or not np.all(np.isfinite(rpy)):
                raise RpentError("rotate_world requires target orientation (observations/pose_target)", kind="state")
            world_from_base = self._world_from_base(adapter, arms[index])[:3, :3]
            composed = world_from_base.T @ rotation_world @ world_from_base @ rpy_to_matrix(rpy)
            step = wrap_angles(matrix_to_rpy(composed) - rpy)
            converted.append(step)
            vector[start + 3 : start + 6] = step
        return self._pose_delta(
            arm,
            delta,
            what="rotate_world",
            settle=settle,
            vector=vector,
            extra={
                "delta_frame": "world",
                "delta_axes": ["x", "y", "z"],
                "converted_delta_base": converted,
                "base_source": SOURCE_TARGET,
            },
        )

    def _move_delta_abs(
        self,
        *args,
        arm: str | None = None,
        delta_xyz: Any = None,
        settle: Any = None,
    ) -> dict:
        """``env.translate_world``：沿固定 ``world`` 坐标轴平移，姿态保持不变。

        ``delta_xyz`` 是 ``world`` 帧中的位移向量（米），不是绝对目标点；绝对点由
        :meth:`_move_to` 承担。逐臂只用 ``T_world_base`` 的旋转部分换基：
        ``d_base = R_world_base.T @ d_world``，平移外参不参与向量换算。换算后仍下发
        ``pose_delta``，由机器人在关节段目标上同拍叠加，避免把实测稳态误差写回目标。
        """
        arm, delta = split_arm_and_vector(args, arm, delta_xyz, "delta_xyz", expected=3)
        adapter, arms = self._view.require_adapter_with_arms()
        if not self._view.supports(ActionSpace.POSE_DELTA):
            raise RpentError(
                f"adapter does not support {ActionSpace.POSE_DELTA.value} actions; translate_world unavailable "
                "(robot side must declare pose_delta: 增量叠加在关节段目标上)",
                kind="unsupported",
            )
        indices = self._arm_indices(arm, arms)
        stride = self._qpos_stride(ActionSpace.POSE_DELTA)
        vector = np.zeros(stride * max(len(arms), 1), dtype=np.float32)
        converted: list[np.ndarray] = []
        delta_world = np.asarray(delta, dtype=np.float64).reshape(3)
        for index in indices:
            start = index * stride
            name = str(arms[index]) if index < len(arms) else ""
            world_from_base = self._world_from_base(adapter, name)
            delta_base = world_from_base[:3, :3].T @ delta_world
            converted.append(delta_base)
            vector[start : start + 3] = delta_base.astype(np.float32)
        return self._pose_delta(
            arm,
            delta,
            what="translate_world",
            settle=settle,
            vector=vector,
            extra={
                "delta_frame": "world",
                "delta_axes": ["x", "y", "z"],
                "converted_delta_base": converted,
                "base_source": SOURCE_TARGET,
            },
        )

    def _delta_tool_frame(self, arm: str | None, delta: np.ndarray, *, what: str, offset: int, settle: Any) -> dict:
        """语义系增量 → 基座系增量后下发（唯一的增量路径，不再有 ``space`` 开关）。

        为什么换算必须在上位：机器人侧的 ``pose_delta`` 是**基座系**的 chart 相加
        （基准 = ``FK(关节段目标)``），它不知道“沿末端哪根轴”。换算用**快照**
        （``observations/pose_target`` 的姿态），窗口内被第三方（遥操作 / CLI / 别的会话）改了目标 →
        既有的 ``base_changed`` 检查会标出来；快照本身就不可用 → 报 ``state``，不猜。

        分量语义（``x/y/z`` = 前/左/上）先经 ``ego_axes.basis()`` 换到**法兰系**（0 位时这组轴与基座
        系重合），再做“法兰系 → 基座系”：平移旋转矢量，旋转换基后取 chart 增量。
        """
        _adapter, arms = self._view.require_adapter_with_arms()
        if not self._view.supports(ActionSpace.POSE_DELTA):
            raise RpentError(
                f"adapter does not support {ActionSpace.POSE_DELTA.value} actions; {what} unavailable "
                "(robot side must declare pose_delta: 增量叠加在关节段目标上)",
                kind="unsupported",
            )
        indices = self._arm_indices(arm, arms)
        stride = self._qpos_stride(ActionSpace.POSE)
        snapshot = self._qpos(ActionSpace.POSE, frame=self._view.frame(), source=SOURCE_TARGET)
        vector = np.zeros(stride * max(len(arms), 1), dtype=np.float32)
        converted: list[np.ndarray] = []
        semantic = np.asarray(delta, dtype=np.float64).reshape(3)[:3]  # (forward, left, up)
        basis = self._ego_axes.basis()  # 语义系 → 法兰系
        for index in indices:
            start = index * stride
            rpy = None if snapshot is None else np.asarray(snapshot, dtype=np.float64)[start + 3 : start + 6]
            if rpy is None or not np.all(np.isfinite(rpy)):
                raise RpentError(
                    f"{what}: 末端系增量需要当前**目标位姿**（observations/pose_target）的姿态做换算，"
                    "但机器人没有发布它——先确认位姿观测",
                    kind="state",
                )
            step = (
                base_delta_from_ego(rpy, basis @ semantic)
                if offset == 0
                else chart_increment(rpy, basis @ rpy_to_matrix(semantic) @ basis.T)
            )
            converted.append(np.asarray(step, dtype=np.float64))
            vector[start + offset : start + offset + 3] += np.asarray(step, dtype=np.float32)
        return self._pose_delta(
            arm,
            delta,
            what=what,
            settle=settle,
            vector=vector,
            extra={
                "delta_frame": DELTA_FRAME,
                "delta_axes": ["forward", "left", "up"],  # delta_xyz / delta_rpy 的分量语义
                "converted_delta_base": converted,
                "ego_axes": self._ego_axes.as_dict(),
                "base_source": SOURCE_TARGET,
            },
        )

    def _move_joint_abs(self, target_joint: Any = None, *, arm: str | None = None, settle: Any = None) -> dict:
        """设置所选臂的绝对关节目标；只下发关节段，不读取或覆盖其他臂与夹爪目标。"""
        adapter, arms = self._view.require_adapter_with_arms()
        width = self._view.value_dim(ActionSpace.JOINT)
        if not self._view.supports(ActionSpace.JOINT) or width <= 0 or not arms:
            raise RpentError("set_joint_positions requires joint capability and named arms", kind="unsupported")
        target = self._joint_vector(target_joint, width, "target_joint")
        indices = self._arm_indices(arm, arms)
        config = self._settle_config.with_override(settle)
        selected = [arms[index] for index in indices]
        command = np.tile(target, len(indices))
        reply = {
            "ok": True,
            "arm": arm,
            "arms": selected,
            "action_space": ActionSpace.JOINT.value,
            "target": command,
            "target_source": "requested",
            "states": self._state_vector(self._view.frame()),
        }
        if self._dry_run:
            return {**reply, **self._dry_run_receipt()}
        self._dispatch_motion(command, layout="joint", arms=selected)
        stride = width + 1
        slots = np.array([index * stride + joint for index in indices for joint in range(width)])
        reference = np.zeros(len(arms) * stride)
        reference[slots] = command
        return {**reply, "sent": True, **self._wait_joint_target(reference, slots, config)}

    @staticmethod
    def _joint_vector(values: Any, width: int, name: str) -> np.ndarray:
        """校验可传给 float32 控制链路的一维关节向量（弧度）。"""
        try:
            vector = np.asarray(values, dtype=np.float64)
        except (TypeError, ValueError) as exc:
            raise RpentError(f"{name} must be a finite joint vector in radians", kind="argument") from exc
        if (
            vector.shape != (width,)
            or not np.all(np.isfinite(vector))
            or np.any(np.abs(vector) > np.finfo(np.float32).max)
        ):
            raise RpentError(f"{name} must contain exactly {width} finite radians", kind="argument")
        return vector

    def _wait_joint_target(self, reference: np.ndarray, slots: np.ndarray, config: SettleConfig) -> dict:
        """只比较所选臂关节的直接误差，夹爪与其他臂不参与到位判断。"""

        def errors(frame):
            current = self._qpos(ActionSpace.JOINT, frame=frame)
            if current is None or not np.all(np.isfinite(current[slots])):
                return None
            error = float(np.max(np.abs(reference[slots] - current[slots])))
            return error, None, error

        return (
            wait_for_reached(
                lambda: self._motion_sample(errors),
                space=ActionSpace.JOINT,
                config=config,
                interrupted=self._motion_interrupted,
            )
            if config.enabled
            else unreached("settle disabled")
        )

    def _move_joint_delta(self, delta_joint: Any = None, *, arm: str | None = None, settle: Any = None) -> dict:
        """逐关节弧度增量：直接下发 ``joint_delta``，基准是机器人当前关节目标。

        增量在机器人提交 guard 内叠加（不经 Edge 读改写），夹爪与未选臂保持不变；回执里的
        ``target`` 仍取自下发后的新鲜观测，用于核对落地结果与检测第三方改动。
        """
        _adapter, arms = self._view.require_adapter_with_arms()
        width = self._view.value_dim(ActionSpace.JOINT)
        if not self._view.supports(ActionSpace.JOINT_DELTA) or self._view.value_dim(ActionSpace.JOINT_DELTA) != width:
            raise RpentError("offset_joints requires the joint_delta action space", kind="unsupported")
        delta = self._joint_vector(delta_joint, width, "delta_joint")
        indices = self._arm_indices(arm, arms)
        config = self._settle_config.with_override(settle)  # 参数错误须在下发前拒绝
        stride = width + 1
        count = max(len(arms), 1)
        slots = np.array([index * stride + joint for index in indices for joint in range(width)])
        vector = np.zeros(count * stride, dtype=np.float64)
        for index in indices:
            vector[index * stride : index * stride + width] = delta
        frame = self._view.frame()
        before = self._qpos(ActionSpace.JOINT, frame=frame, source=SOURCE_TARGET)
        if before is not None and not np.all(np.isfinite(before[slots])):
            before = None
        predicted = None if before is None else before.astype(np.float64) + vector
        reply = {
            "ok": True,
            "arm": arm,
            "delta_joint": delta,
            "action_space": ActionSpace.JOINT_DELTA.value,
            "target": predicted,
            "target_source": "predicted" if predicted is not None else None,
            "states": self._state_vector(frame),
        }
        if self._dry_run:
            return {**reply, **self._dry_run_receipt()}
        # 显式带 arms：部分启用臂时不做 HOME 展开（joint_delta 没有 home，且填充会改掉未选臂目标）
        action = vector.reshape(count, stride)[:, :width].reshape(-1)
        reply["sent"] = self._dispatch_motion(action, layout=ActionSpace.JOINT_DELTA.value, arms=list(arms) or None)
        reference = self._confirmed_target(ActionSpace.JOINT, config)
        if self._motion_interrupted():
            return {**reply, "reached": False, "interrupted": True}
        if reference is None:
            return {**reply, **unreached("robot publishes no joint target action", no_joint_target=True)}
        flags = {}
        if predicted is not None and np.max(np.abs(reference[slots] - predicted[slots])) > config.joint_tol:
            flags["base_changed"] = True

        arrival = self._wait_joint_target(reference, slots, config)
        return {**reply, "target": reference, "target_source": "joint_target", **flags, **arrival}

    def _move_to(
        self,
        *args,
        target: Any = None,
        arm: str | None = None,
        rpy: Any = None,
        settle: Any = None,
    ) -> dict:
        """``env.move_to``：把末端**移到 ``world`` 帧的给定点**（绝对目标，机器人侧 IK 解算）。

        ``target`` = ``world``（= 左臂基座，米）下的 xyz；``rpy`` 可选（同样是 ``world`` 帧的末端
        姿态；不给时由 Piper 机器人按 IK 与关节裕量选径向向下抓取姿态）。
        这是**绝对目标点**工具，也是它跟两类增量工具的分工：
        ``translate_tool`` / ``rotate_tool`` 看末端语义轴，``translate_world`` 的增量看 ``world`` 固定轴，
        ``move_to`` / ``look_at`` / ``get_object_position`` 的目标点则共用 ``world``，agent 不用换算。

        内部按 ``T_world_base(arm)`` 换算到该臂基座系（与 ``look_at`` 同一套，见
        ``_point_in_arm_base``）；非左臂未标定 → ``uncalibrated``，不拿错坐标系去动。
        """
        if args:  # 位置参数：(target) 或 (arm, target)
            values = list(args)
            if arm is None and values and isinstance(values[0], str):
                arm = str(values.pop(0))
            if target is None and values:
                target = values.pop(0)
        point = np.asarray(target, dtype=np.float64).reshape(-1)
        if point.size < 3 or not np.all(np.isfinite(point[:3])):
            raise RpentError(
                f"move_to: target must be 3 finite numbers (world frame, meters), got {target!r}",
                kind="argument",
            )
        point = point[:3]
        rpy_world = None
        if rpy is not None:
            rpy_world = np.asarray(rpy, dtype=np.float64).reshape(-1)
            if rpy_world.size < 3 or not np.all(np.isfinite(rpy_world[:3])):
                raise RpentError(f"move_to: rpy must be 3 finite numbers (world frame), got {rpy!r}", kind="argument")
            rpy_world = rpy_world[:3]
        _adapter, arms = self._view.require_adapter_with_arms()
        if self._view.value_dim(ActionSpace.POSE) <= 0:
            raise RpentError(
                "move_to 需要机器人提供末端位姿（observations/pose）：本机型没声明",
                kind="unsupported",
            )
        frame = self._view.frame()
        pose = self._qpos(ActionSpace.POSE, frame=frame, source=KEEP_TARGET)
        base_source = "pose_target"
        if pose is None:  # 目标位姿不可用 → 整条退实测（姿态基准与回执标注一致，不混源）
            pose, base_source = self._qpos(ActionSpace.POSE, frame=frame, source=SOURCE_MEASURED), "pose"
        if pose is None:
            raise RpentError(
                "move_to 需要当前末端位姿（pose_target / pose）——机器人没有发布它",
                kind="state",
            )
        indices = self._arm_indices(arm, arms)
        stride = self._qpos_stride(ActionSpace.POSE)
        command = np.asarray(pose, dtype=np.float32).copy()
        targets: list[list[float]] = []
        selections: list[dict | None] = []
        for index in indices:
            start = index * stride
            name = str(arms[index]) if index < len(arms) else ""
            point_base = self._point_in_arm_base(_adapter, name, point)
            command[start : start + 3] = point_base.astype(np.float32)
            if rpy_world is not None:
                # ``world`` 下的姿态 → 该臂基座系：``R_base = R_base_world · R_world``。
                T_world_base = self._world_from_base(_adapter, name)
                command[start + 3 : start + 6] = matrix_to_rpy(
                    T_world_base[:3, :3].T @ rpy_to_matrix(rpy_world)
                ).astype(np.float32)
                selections.append(None)
            else:
                suggest = getattr(_adapter, "suggest_grasp_pose", None)
                selected = None
                if callable(suggest):
                    try:
                        selected = suggest(name, point_base.tolist())
                    except httpx.HTTPStatusError as exc:
                        if exc.response.status_code != 501:
                            raise RpentError(f"move_to grasp pose selection failed: {exc}", kind="unreachable") from exc
                if selected is not None:
                    values = np.asarray(selected.get("pose"), dtype=np.float64).reshape(-1)
                    if (
                        values.shape != (6,)
                        or not np.all(np.isfinite(values))
                        or not np.allclose(values[:3], point_base, atol=1e-5)
                    ):
                        raise RpentError("robot returned invalid grasp pose", kind="state")
                    command[start + 3 : start + 6] = values[3:].astype(np.float32)
                selections.append(selected)
            targets.append([round(float(value), 6) for value in point_base])
        reply = {
            "ok": True,
            "arm": arm,
            "action_space": ActionSpace.POSE.value,
            "input_frame": "world",
            "base_source": base_source,
            "target_base": targets,  # 换算到各臂基座系后的点（与 indices 同序，便于现场核对）
            "grasp_selections": selections,
            "target": command,
            "states": self._state_vector(frame),
        }
        if self._dry_run:
            return {**reply, **self._dry_run_receipt()}
        sent = self._push_qpos(command, ActionSpace.POSE, with_gripper=False)
        return {**reply, "sent": sent, **self._settle_action(command, indices, ActionSpace.POSE, settle)}

    def _get_object_position(
        self,
        *args,
        camera: str | None = None,
        x: Any = None,
        y: Any = None,
    ) -> dict:
        """``env.get_object_position``：**归一化**像素 → 该点的 3D 坐标（米，``world`` 帧）。

        与 ``GET /v1/depth`` **同一份实现**（同源观测缓存 + 同一套内参 / 外参），只把回执整成 agent
        好读的形状，并把失败原因**分开**：

        - ``no_depth``：该像素没有有效深度（原始值 0，不是「距离 0」）；
        - ``uncalibrated``：没有外参（未标定 / 产物里没有该相机）——``world`` 不可用；
        - ``no_pose``：腕相机的世界坐标需要**同一拍**的臂位姿，这一拍没有——``xyz_camera`` 照常给。

        只收**归一化**坐标（``x`` / ``y`` ∈ [0, 1]，0.5 = 画面中心）：预览是 320×240 降采样图，与
        源分辨率（如 640×480）不是同一网格，让 agent 自己换算像素反而容易错——统一归一化，回执
        回显 ``u_px`` / ``v_px`` 供核对。

        不可用时回执仍是 ``ok=true``（调用本身成功，只是这个点没答案）：原因在 ``kind`` / ``reason``，
        不逼 agent 走「重试」分支。
        """
        if args:  # 位置参数：(camera, x, y) 或 (x, y)
            values = list(args)
            if camera is None and values and isinstance(values[0], str):
                camera = str(values.pop(0))
            if x is None and values:
                x = values.pop(0)
            if y is None and values:
                y = values.pop(0)
        if self._depth is None:
            raise RpentError(
                "env.get_object_position 需要深度服务（未注入）——用 GET /v1/depth 直查或启用该面",
                kind="unavailable",
            )
        name = str(camera or "").strip()
        if not name:
            raise RpentError("get_object_position: camera is required", kind="argument")
        if x is None or y is None:
            raise RpentError("get_object_position: x / y（归一化）are required", kind="argument")
        try:
            u, v = float(x), float(y)
        except (TypeError, ValueError) as exc:
            raise RpentError(f"get_object_position: x / y must be numbers, got {x!r} / {y!r}", kind="argument") from exc
        if not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0):
            raise RpentError(
                f"get_object_position: x / y must be **normalized** in [0, 1] (0.5 = 画面中心), got {u} / {v}",
                kind="argument",
            )
        started = time.monotonic()
        timeout_s = self._object_position_timeout()
        deadline = started + timeout_s
        revision = self._view.frame_revision()
        bodies: list[dict] = []
        candidate_bodies: list[dict] = []
        world_points: list[np.ndarray] = []
        camera_points: list[np.ndarray] = []
        depths: list[float] = []
        failure_counts: dict[str, int] = {}
        failure_reasons: dict[str, str] = {}
        lease_id = self._resolve_lease_id()

        while len(bodies) < self._object_position_max_frames:
            try:
                body = self._depth.depth(camera=name, u=u, v=v, lease_id=lease_id)
            except ServiceError as exc:  # 租约 / 相机无深度 / 未启用：转成 RPent 错误分类
                raise RpentError(str(exc), kind=self._depth_error_kind(exc.code)) from exc
            bodies.append(body)
            failure = self._object_position_failure(body)
            if failure is None:
                candidate_bodies.append(body)
                world_points.append(np.asarray(body["xyz_world"], dtype=np.float64).reshape(3))
                camera_points.append(np.asarray(body["xyz_camera"], dtype=np.float64).reshape(3))
                depths.append(float(body["depth_m"]))
                if len(world_points) >= self._object_position_samples:
                    break
            else:
                kind, reason = failure
                failure_counts[kind] = failure_counts.get(kind, 0) + 1
                failure_reasons[kind] = reason

            current_revision = self._view.frame_revision()
            if current_revision is not None:
                revision = current_revision
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if revision is None:  # 兼容旧式 frame manager；生产实现始终走帧版本通知
                time.sleep(min(self._view.observe_interval(), remaining))
                continue
            next_revision = self._view.wait_for_frame_update(revision, remaining)
            if next_revision <= revision:  # 等不到新帧：不能把同一缓存值冒充多份样本
                break
            revision = next_revision

        elapsed_s = time.monotonic() - started
        body = bodies[-1]
        rejected_outlier = 0
        spread_m: float | None = None
        xyz_world: list[float] | None = None
        xyz_camera: list[float] | None = None
        depth_m: float | None = None
        kind: str | None = None
        reason: str | None = None
        accepted = 0

        if len(world_points) < self._object_position_min_samples:
            if not world_points and failure_counts:
                kind = max(failure_counts, key=failure_counts.get)
                reason = failure_reasons[kind]
                depth_m = body.get("depth_m")
                xyz_camera = body.get("xyz_camera")
            else:
                kind = "insufficient_samples"
                reason = f"有效 world 坐标只有 {len(world_points)} 个，至少需要 {self._object_position_min_samples} 个"
        else:
            points = np.stack(world_points)
            center = np.median(points, axis=0)
            distances = np.linalg.norm(points - center, axis=1)
            median_distance = float(np.median(distances))
            mad = float(np.median(np.abs(distances - median_distance)))
            limit_m = max(
                self._object_position_outlier_m,
                median_distance + self._object_position_mad_scale * 1.4826 * mad,
            )
            inliers = distances <= limit_m + np.finfo(np.float64).eps
            accepted = int(np.count_nonzero(inliers))
            rejected_outlier = len(world_points) - accepted
            if accepted < self._object_position_min_samples:
                kind = "unstable_depth"
                reason = f"离群过滤后只剩 {accepted} 个样本，至少需要 {self._object_position_min_samples} 个"
            else:
                accepted_world = points[inliers]
                mean_world = np.mean(accepted_world, axis=0)
                mean_camera = np.mean(np.stack(camera_points)[inliers], axis=0)
                xyz_world = self._round_point(mean_world)
                xyz_camera = self._round_point(mean_camera)
                depth_m = round(float(np.mean(np.asarray(depths)[inliers])), 6)
                spread_m = round(float(np.max(np.linalg.norm(accepted_world - mean_world, axis=1))), 6)
                body = candidate_bodies[-1]

        available = xyz_world is not None
        sampling = {
            **self._object_position_sampling_config(timeout_s=timeout_s),
            "frames_observed": len(bodies),
            "candidates": len(world_points),
            "accepted": accepted,
            "rejected_invalid": len(bodies) - len(world_points),
            "rejected_outlier": rejected_outlier,
            "failure_counts": failure_counts,
            "spread_m": spread_m,
            "elapsed_s": round(elapsed_s, 6),
        }
        return {
            "ok": True,
            "available": available,
            "kind": kind,
            "reason": reason,
            "camera": body.get("camera"),
            "x": u,
            "y": v,
            "u_px": body.get("u_px"),
            "v_px": body.get("v_px"),
            "depth_m": depth_m,
            "valid": True if available else bool(body.get("valid")),
            "xyz_camera": xyz_camera,
            "xyz_world": xyz_world,
            "frame": body.get("frame"),
            "world": body.get("world"),
            "source": "/v1/depth",
            "sampling": sampling,
        }

    @staticmethod
    def _depth_error_kind(code: ErrorCode | str | None) -> str:
        """深度服务错误码 → RPent ``kind``（不把确定性失败伪装成 internal）。"""
        value = getattr(code, "value", str(code or ""))
        if value == ErrorCode.NOT_FOUND.value:
            return "not_found"
        if value in (ErrorCode.LEASE_REQUIRED.value, ErrorCode.LEASE_EXPIRED.value, ErrorCode.FORBIDDEN.value):
            return "lease"
        if value == ErrorCode.INVALID_ARGUMENT.value:
            return "argument"
        if value in (ErrorCode.NOT_IMPLEMENTED.value, ErrorCode.UNAVAILABLE.value):
            return "unavailable"
        return "state"

    def _object_position_timeout(self) -> float:
        """多帧查询等待上限：显式配置优先，否则按 Edge 观测缓存刷新周期推导。"""
        if self._object_position_timeout_s is not None:
            return self._object_position_timeout_s
        return max(self._object_position_max_frames * self._view.observe_interval() * 1.5, 0.05)

    def _object_position_sampling_config(self, *, timeout_s: float | None = None) -> dict:
        """自描述与调用回执共用的采样参数。"""
        return {
            "samples": self._object_position_samples,
            "min_samples": self._object_position_min_samples,
            "max_frames": self._object_position_max_frames,
            "timeout_s": self._object_position_timeout() if timeout_s is None else timeout_s,
            "outlier_m": self._object_position_outlier_m,
            "mad_scale": self._object_position_mad_scale,
        }

    @staticmethod
    def _object_position_failure(body: dict) -> tuple[str, str] | None:
        """一帧是否可作为 world 坐标候选；不可用时返回稳定的失败分类。"""
        if not body.get("valid"):
            return "no_depth", "该像素没有有效深度（深度原始值 0）——换一个点或换一台相机"
        raw_depth = body.get("depth_m")
        try:
            depth_m = float(raw_depth)
        except (TypeError, ValueError):
            depth_m = float("nan")
        if raw_depth is None:
            return "uncalibrated", "缺少深度比例（相机元数据未上报）——无法换算米制深度"
        if not np.isfinite(depth_m) or depth_m <= 0:
            return "no_depth", "深度值非法（非有限数 / 非正）——换一个点或换一台相机"
        if body.get("xyz_camera") is None:
            return "uncalibrated", "没有可用内参（产物里没有这台相机或内参非法）"
        if body.get("xyz_world") is None:
            if body.get("calibrated") is False:
                return "uncalibrated", "没有可用外参（未标定或产物里没有这台相机）"
            return "no_pose", "腕相机的 world 坐标需要同一拍臂位姿——先让臂停稳再查"
        try:
            camera = np.asarray(body["xyz_camera"], dtype=np.float64).reshape(-1)
            world = np.asarray(body["xyz_world"], dtype=np.float64).reshape(-1)
        except (TypeError, ValueError):
            return "invalid_sample", "深度坐标不是有效的三维数值"
        if camera.size != 3 or world.size != 3 or not np.all(np.isfinite(camera)) or not np.all(np.isfinite(world)):
            return "invalid_sample", "深度坐标不是有效的三维数值"
        return None

    @staticmethod
    def _round_point(values: np.ndarray) -> list[float]:
        """聚合坐标保留微米级显示精度，避免再次量化掉多帧均值。"""
        return [round(float(value), 6) for value in values]

    def _look_at(
        self,
        *args,
        target: Any = None,
        arm: str | None = None,
        keep: str = KEEP_TARGET,
        settle: Any = None,
    ) -> dict:
        """``env.look_at``：把末端工具轴指向 ``target``（``world`` 帧 / 米），**位置不变**。

        工具轴 = ``ego_axes.forward``（缺省法兰 ``+z`` = 夹爪 / 探针伸出方向）；姿态取**无 roll**
        的规范解（``roll ≡ 0``）：``z`` 轴指向给 ``pitch = acos(±u_z)``、``yaw = atan2(±u_y, ±u_x)``。
        指向轴若被配成 ``y`` 轴，``roll = 0`` 时它恒在水平面内 → 只能指向与末端同高的点，此处
        **直接报错**（``unsupported``），不悄悄给一个歪头解。

        ``target`` 是 ``world`` 点，而末端 xyz 在各臂**自己的基座系**（``observations/pose`` = 该臂
        ``FK(q)``）——故逐臂先按 ``T_world_base`` 换算到基座系再算方向（左臂恒等；右臂差一个基座
        间距，直接用会指错数十度）。没有标定产物时：左臂照做（``world`` 的定义就是它），**其余臂报
        ``uncalibrated``**——不拿一个错方向去转姿态。回执 ``target_base`` 给出换算后的点供核对。

        ``keep`` 决定「不变」的 xyz 取哪里：``target``（缺省）= 机器人侧**目标位姿**（不把 MIT 稳态
        误差写进新目标，与写原语同一口径）；``measured`` = 实测位姿（让姿态绕「现在真实所在的位置」
        转）。目标位姿不可用时**整条**退实测并在回执 ``base_source`` 标注，不混源。

        下发的是**绝对** ``pose`` 目标（机器人侧 IK 解算），随后按 ``settle`` 判到位：位置不变、只改
        姿态**也可能**解不出来（腕部奇异 / 超关节限位）→ 机器人侧拒绝 → ``ok=false`` /
        ``reached=false``；此时正确做法是先 ``translate_tool`` 挪一点再 ``look_at``。
        """
        if args:  # 位置参数：(target) 或 (arm, target)
            values = list(args)
            if arm is None and values and isinstance(values[0], str):
                arm = str(values.pop(0))
            if target is None and values:
                target = values.pop(0)
        point = np.asarray(target, dtype=np.float64).reshape(-1)
        if point.size < 3 or not np.all(np.isfinite(point[:3])):
            raise RpentError(
                f"look_at: target must be 3 finite numbers (world frame, meters), got {target!r}",
                kind="argument",
            )
        point = point[:3]
        source = str(keep or KEEP_TARGET).strip().lower()
        if source not in LOOK_AT_KEEPS:
            raise RpentError(f"look_at: keep must be one of {list(LOOK_AT_KEEPS)}, got {keep!r}", kind="argument")
        _adapter, arms = self._view.require_adapter_with_arms()
        if self._view.value_dim(ActionSpace.POSE) <= 0:
            raise RpentError(
                "look_at 需要机器人提供末端位姿（observations/pose）：本机型没声明",
                kind="unsupported",
            )
        frame = self._view.frame()
        # 回执里的 ``base_source`` 说明「不变的 xyz 取自哪里」——keep 已指定实测时不能被下面的
        # 「目标不可用 → 退实测」分支盖掉，故这里就按 keep 定死。
        base_source = "pose_target" if source == KEEP_TARGET else "pose"
        pose = self._qpos(ActionSpace.POSE, frame=frame, source=source)
        if pose is None and source == KEEP_TARGET:  # 目标位姿不可用 → 整条退实测并标注
            pose, base_source = self._qpos(ActionSpace.POSE, frame=frame, source=SOURCE_MEASURED), "pose"
        if pose is None:
            raise RpentError(
                "look_at 需要当前末端位姿（pose_target / pose）——机器人没有发布它",
                kind="state",
            )
        indices = self._arm_indices(arm, arms)
        stride = self._qpos_stride(ActionSpace.POSE)
        snapshot = np.asarray(pose, dtype=np.float64)
        command = np.asarray(pose, dtype=np.float32).copy()
        turned: list[float] = []
        directions: list[list[float]] = []
        for index in indices:
            start = index * stride
            # ``target`` 是 **world** 点，而 ``snapshot[start:start+3]`` 是**该臂基座系**的 xyz——
            # 两者不同系，必须先换算再相减（左臂恒等；右臂差一个基座间距，直接用会指错 40°+）。
            name = str(arms[index]) if index < len(arms) else ""
            point_base = self._point_in_arm_base(_adapter, name, point)
            try:
                rpy_new = pointing_rpy(self._ego_axes.forward, point_base - snapshot[start : start + 3])
            except ValueError as exc:
                raise RpentError(f"look_at: {exc}", kind="unsupported") from exc
            turned.append(turned_deg(snapshot[start + 3 : start + 6], rpy_new))
            directions.append([round(float(value), 6) for value in point_base])
            command[start + 3 : start + 6] = rpy_new.astype(np.float32)
        reply = {
            "ok": True,
            "arm": arm,
            "action_space": ActionSpace.POSE.value,
            "keep": source,
            "base_source": base_source,
            "input_frame": "world",
            "target_base": directions,  # 换算到各臂基座系后的点（与 turned_deg 同序，便于现场核对）
            "pointing_axis": self._ego_axes.forward,
            "roll": ROLL_FREE,
            "turned_deg": turned,
            "large_rotation": bool(turned) and max(turned) > LARGE_ROTATION_DEG,
            "target": command,
            "states": self._state_vector(frame),
        }
        if self._dry_run:
            return {**reply, **self._dry_run_receipt()}
        sent = self._push_qpos(command, ActionSpace.POSE, with_gripper=False)
        return {**reply, "sent": sent, **self._settle_action(command, indices, ActionSpace.POSE, settle)}

    def _world_from_base(self, adapter, arm: str) -> np.ndarray:
        """``T_world_base(arm)``：``world`` 点 / 姿态 ↔ 该臂基座系的唯一换算入口。

        ``world`` 的定义就是左臂基座（``WORLD_ARM`` / ``WORLD_ALIAS``）——该臂**恒等**、不需要产物；
        其余臂靠产物里的 ``T_world_base``。缺产物 / 该臂没声明锚定 → ``uncalibrated``：宁可拒绝，
        也不拿一个差一个基座间距（这台约 642 mm）的坐标系去动。
        """
        frames = getattr(adapter, "frame_set", None)
        if callable(frames):  # 真实适配器上是**方法**（``HttpShmAdapter.frame_set()``，惰性查询 + 缓存）；
            frames = frames()  # 假件 / 未来实现可能直接给属性，故两者都要认
        if frames is None:
            if str(arm) == WORLD_ARM:
                return IDENTITY.copy()
            raise RpentError(
                f"arm {arm!r} 需要 world 外参（{WORLD_ALIAS} 的 T_world_base）才能把 world 坐标换算到"
                f"该臂基座系，但当前没有标定产物——先标定，或改用 arm={WORLD_ARM!r}",
                kind="uncalibrated",
            )
        try:
            return np.asarray(frames.world_from_base(str(arm)), dtype=np.float64)
        except FrameError as exc:
            raise RpentError(str(exc), kind="uncalibrated") from exc

    def _point_in_arm_base(self, adapter, arm: str, point: np.ndarray) -> np.ndarray:
        """``world`` 点 → **该臂基座系**（``look_at`` 的指向 / ``move_to`` 的位置都在臂自己的系里比）。"""
        return transform_points(invert_transform(self._world_from_base(adapter, arm)), point)

    def _set_gripper(self, *args, arm: str | None = None, open: Any = True, settle: Any = None) -> dict:
        """Send selected grippers; classify a settled closing gap using the rig threshold."""
        if args:
            arm = args[0] if arm is None else arm
        wanted = gripper_openness(open)
        self._view.require_adapter()
        arms = self._view.arms
        indices = self._arm_indices(arm, arms)
        config = self._settle_config.with_override(settle)
        target = np.full(len(indices), wanted, dtype=np.float32)
        reply = {"ok": True, "arm": arm, "open": wanted, "target": target, "grasp_status": "unknown"}
        if self._dry_run:
            return {**reply, **self._dry_run_receipt()}
        self._dispatch_motion(target, layout="gripper", arms=[arms[i] for i in indices] if arms else None)

        def errors(frame):
            current = self._gripper_slots(frame, max(len(arms), 1))
            if current is None or not np.all(np.isfinite(current[indices])):
                return None
            error = float(np.max(np.abs(current[indices] - wanted)))
            return error, None, error

        arrival = (
            wait_for_reached(lambda: self._motion_sample(errors), space=ActionSpace.GRIPPER, config=config)
            if config.enabled
            else unreached("settle disabled")
        )
        grasp = (
            self._grasp_from_opening_gap(indices, config) if arrival.get("stalled") or arrival.get("reached") else {}
        )
        return {**reply, "sent": True, **arrival, **grasp}

    def _grasp_from_opening_gap(self, indices: list[int], config: SettleConfig) -> dict:
        """停在 ``grasp_gap`` 以上的闭合缺口是操作者的抓取启发式，不是到位。"""
        snapshot = self._confirmed_snapshot()
        if snapshot is None or not 0 <= snapshot.get("sample_age_s", float("inf")) <= config.max_sample_age_s:
            return {}
        count = max(len(self._view.arms), 1)
        frame = snapshot["observation"]
        actual = self._gripper_slots(frame, count)
        action = self._gripper_slots(frame, count, source=SOURCE_TARGET)
        if actual is None or action is None:
            return {}
        actual, action = actual[indices], action[indices]
        if not np.all(np.isfinite(actual)) or not np.all(np.isfinite(action)):
            return {}
        gaps = actual.astype(np.float64) - action.astype(np.float64)
        # Readback is float32; treat its numerical noise at the strict boundary as equality.
        threshold = config.grasp_gap
        grasped = (gaps > threshold) & ~np.isclose(gaps, threshold, rtol=0, atol=1e-7)
        names = self._view.arms or ["gripper"]
        return {
            "grasp_status": "grasped" if np.all(grasped) else "unknown",
            "grasp_status_by_arm": {names[i]: "grasped" if yes else "unknown" for i, yes in zip(indices, grasped)},
            "grasp_opening_gap": gaps,
            "grasp_gap_threshold": config.grasp_gap,
        }

    def _step(self, action: Any = None, action_space: str | None = None) -> list:
        """``env.step``：单帧动作 → 返回 gym 形态 5 元组 ``[obs, reward, terminated, truncated, info]``。

        配了 ``action_layout`` 时先按外部布局转换（见模块 docstring）；``dry_run`` → 只回转换结果。
        """
        if action is None:
            raise RpentError("env.step requires an action", kind="argument")
        space = self._action_space_for(action_space)
        row = self._prepare_actions(action)[0]
        if self._dry_run:
            info = {
                "action_space": space.value,
                "action_layout": self._action_layout or None,
                "dry_run": True,
                "converted": row,
            }
            return [self._observation_payload(), 0.0, False, False, info]
        if not self._push_qpos(row, space, allow_refusal=True):
            raise RpentError("robot refused the action", kind="state")
        return [self._observation_payload(), 0.0, False, False, {"action_space": space.value}]

    def _chunk_step(
        self, actions: Any = None, return_all_frames: bool = False, action_space: str | None = None
    ) -> dict:
        """``env.chunk_step``：一整块动作逐帧下发（按控制频率节奏），返回终态观测。

        ``return_all_frames=True`` → ``observation`` 为逐帧观测列表（RPent 的「高密度视频」模式）。
        遥操作（人工接管）中机器人会拒拍：全被拒 → 判失败；部分被拒 → 计数并继续。
        配了 ``action_layout`` 时先按外部布局转换；``dry_run`` → 只回转换结果（不下发、不等待）。
        """
        if actions is None:
            raise RpentError("env.chunk_step requires actions", kind="argument")
        space = self._action_space_for(action_space)
        matrix = self._prepare_actions(actions)
        if matrix.shape[0] == 0:
            raise RpentError("env.chunk_step requires at least one action", kind="argument")
        if self._dry_run:
            final = self._observation_payload(native_images=False)
            return {
                "observation": final,
                "states": final.get("states"),
                "terminated": False,
                "truncated": False,
                "sent": 0,
                "requested": int(matrix.shape[0]),
                "refused": 0,
                "dry_run": True,
                "converted": matrix,
                "action_space": space.value,
                "action_layout": self._action_layout or None,
            }
        period = self._step_period()
        frames: list[dict] = []
        refused = 0
        last = matrix.shape[0] - 1
        for index, row in enumerate(matrix):
            if not self._push_qpos(row, space, allow_refusal=True):
                refused += 1
            if return_all_frames:
                frames.append(self._observation_payload(native_images=False))
            if period > 0 and index != last:  # 帧间限速；最后一帧后不再多睡一拍
                time.sleep(period)
        if refused and refused == matrix.shape[0]:
            raise RpentError(
                "robot refused every action in the chunk (teleop / human takeover in progress)", kind="state"
            )
        final = self._observation_payload(native_images=False)
        return {
            "observation": frames or final,
            "states": final.get("states"),
            "terminated": False,
            "truncated": False,
            "sent": int(matrix.shape[0] - refused),
            "requested": int(matrix.shape[0]),
            "refused": int(refused),
            "action_space": space.value,
        }

    def _rollout_actions(self, actions: Any = None, settle: Any = None) -> dict:
        """原子下发异构动作组；从同一批新观测判断所有 executor 到位。"""
        adapter = self._view.require_adapter()
        try:
            normalized = adapter._normalize_action_group(actions, "rollout")
        except ValueError as exc:
            raise RpentError(str(exc), kind="argument") from exc
        reply = {"ok": True, "actions": normalized}
        if self._dry_run:
            return {**reply, **self._dry_run_receipt()}
        self._dispatch_action_group(normalized)
        config = self._settle_config.with_override(settle)
        if not config.enabled:
            return {**reply, "sent": True, **unreached("settle disabled")}
        targets = self._group_target_reference(normalized, config)
        if self._motion_interrupted():
            return {**reply, "sent": True, "reached": False, "interrupted": True}
        if targets is None:
            return {**reply, "sent": True, **unreached("applied action group targets unavailable")}
        return {
            **reply,
            "sent": True,
            **wait_for_group_reached(
                lambda: self._group_motion_sample(targets),
                config=config,
                interrupted=self._motion_interrupted,
            ),
        }

    def _group_target_reference(self, actions: list[dict], config: SettleConfig) -> dict | None:
        """Freeze the group target only after absolute joint/gripper writes appear in feedback.

        The first Edge frame after the HTTP acknowledgement can still contain a robot state
        sampled before the control thread applied this command. A new frame revision alone
        therefore cannot prove that its ``joint_target`` belongs to this action group.
        """
        deadline = time.monotonic() + config.target_wait_s
        arms = self._view.arms
        adapter = self._view.require_adapter()
        expected: list[tuple[str, int, np.ndarray]] = []
        joint_stride = self._qpos_stride(ActionSpace.JOINT)
        for action in actions:
            index = arms.index(action["executor"].removeprefix("arm/"))
            values = np.asarray(action["values"], dtype=np.float64)
            cursor = 0
            for kind, dim in adapter.parse_layout(action["layout"]):
                if kind == ActionSpace.JOINT.value:
                    expected.append((kind, index, values[cursor : cursor + dim]))
                elif kind == ActionSpace.GRIPPER.value:
                    expected.append((kind, index, np.clip(values[cursor : cursor + dim], 0.0, 1.0)))
                cursor += dim

        while True:
            if self._motion_interrupted():
                return None
            snapshot = self._confirmed_snapshot()
            if snapshot is not None:
                frame = snapshot["observation"]
                joint = self._qpos(ActionSpace.JOINT, frame=frame, source=SOURCE_TARGET)
                if joint is not None and all(
                    np.allclose(
                        joint[index * joint_stride : index * joint_stride + wanted.size]
                        if kind == ActionSpace.JOINT.value
                        else joint[index * joint_stride + joint_stride - 1 : (index + 1) * joint_stride],
                        wanted,
                        rtol=0,
                        atol=1e-5,
                    )
                    for kind, index, wanted in expected
                ):
                    break
            if time.monotonic() >= deadline:
                if snapshot is None:
                    raise _MotionIncomplete("fresh applied-command target unavailable")
                return None
            if snapshot is not None:
                time.sleep(config.poll_s)
        frame = snapshot["observation"]
        joint = self._qpos(ActionSpace.JOINT, frame=frame, source=SOURCE_TARGET)
        pose = self._qpos(ActionSpace.POSE, frame=frame, source=SOURCE_TARGET)
        gripper = self._gripper_slots(frame, max(len(arms), 1), source=SOURCE_TARGET)
        targets = {}
        for action in actions:
            executor = action["executor"]
            arm = executor.removeprefix("arm/")
            segments = {kind for kind, _dim in adapter.parse_layout(action["layout"])}
            space = (
                ActionSpace.POSE
                if segments & {ActionSpace.POSE.value, ActionSpace.POSE_DELTA.value}
                else ActionSpace.JOINT
                if segments & {ActionSpace.JOINT.value, ActionSpace.JOINT_DELTA.value}
                else ActionSpace.GRIPPER
            )
            target = pose if space is ActionSpace.POSE else joint
            if (
                target is None
                or not np.all(np.isfinite(target))
                or (ActionSpace.GRIPPER.value in segments and (gripper is None or not np.all(np.isfinite(gripper))))
            ):
                return None
            targets[executor] = (space, arms.index(arm), target, ActionSpace.GRIPPER.value in segments, gripper)
        return targets

    def _group_motion_sample(self, targets: dict) -> GroupMotionSample | None:
        snapshot = self._confirmed_snapshot()
        if snapshot is None:
            return None
        frame = snapshot["observation"]
        seq = snapshot["sample_seq"]
        gripper = self._gripper_slots(frame, max(len(self._view.arms), 1))
        motions = {}
        for executor, (space, index, target, with_gripper, wanted_gripper) in targets.items():
            if space is ActionSpace.GRIPPER:
                if gripper is None or not np.isfinite(gripper[index]):
                    return None
                error = float(abs(gripper[index] - wanted_gripper[index]))
                errors = (error, None, error)
            else:
                errors = self._settle_errors(target, [index], space, frame=frame)
                if errors is None:
                    return None
            opening_error = None
            if with_gripper and space is not ActionSpace.GRIPPER:
                if gripper is None or not np.isfinite(gripper[index]):
                    return None
                opening_error = float(abs(gripper[index] - wanted_gripper[index]))
            motions[executor] = (space, MotionSample(errors, seq, snapshot["sample_age_s"], opening_error))
        return GroupMotionSample(motions, seq, snapshot["sample_age_s"])

    # ---- 控制内部 -----------------------------------------------------------

    def _pose_delta(
        self,
        arm: str | None,
        delta: np.ndarray,
        *,
        what: str,
        settle: Any = None,
        vector: np.ndarray | None = None,
        extra: dict | None = None,
    ) -> dict:
        """位姿增量下发（``pose_delta``）：增量叠加在**机器人的关节段目标**上（本层不算绝对目标）。

        为何不自己算“实测位姿 + 增量”：底层 MIT 只有 P/D、无重力前馈，实测恒落后目标一个稳态
        误差——以实测为基准会把当前误差写进新目标（逐条累积），且上位「读基准 → 算 → 写」之间
        还有窗口（遥操作接管 / CLI 直控 / 别的会话改目标）。增量语义整体归机器人：基准 / 叠加 /
        逆解在机器人侧**同一拍**完成（见 wiki/design/robot_pipeline_cartesian.md「位姿增量」）。

        夹爪**不碰**（本原语只动位姿）：RPent 布局里的夹爪列只是占位，不再拿实测夹爪当绝对目标重
        发（否则会把刚下发、尚未走完的 ``set_gripper`` 目标抹回实测值）。

        到位判定需要**绝对目标**：取自观测 ``observations/pose_target``（= ``FK(关节段目标)``，
        由机器人随位姿一起发布）。下发后先等它从快照跃迁（确认命令已落地），再以跃迁后的目标为
        参考等到位：目标一直未跃迁（超 ``settle.target_wait_s``）→ ``reached: null`` +
        ``not_applied``（不谎报到位）；跃迁后与「快照 + 增量」不符 → ``base_changed``（基准被第三方
        改动，回执如实标注，不默认为自己的）。
        """
        _adapter, arms = self._view.require_adapter_with_arms()
        action_space = ActionSpace.POSE_DELTA
        if not self._view.supports(action_space):
            raise RpentError(
                f"adapter does not support {action_space.value} actions; {what} unavailable "
                "(robot side must declare pose_delta: 增量叠加在关节段目标上)",
                kind="unsupported",
            )
        stride = self._qpos_stride(action_space)
        indices = self._arm_indices(arm, arms)
        vector = np.asarray(vector, dtype=np.float32).reshape(-1)  # 已逐臂换算好的基座系增量
        frame = self._view.frame()
        before = self._qpos(ActionSpace.POSE, frame=frame, source=SOURCE_TARGET)
        predicted = None if before is None else self._add_pose_delta(before, vector, stride)
        predicted_source = "predicted" if predicted is not None else None
        reply = {
            "ok": True,
            "arm": arm,
            "delta": delta,
            "action_space": action_space.value,
            "states": self._state_vector(frame),
            **(extra or {}),
        }
        if self._dry_run:  # 只回预测的绝对目标，不碰机器人
            return {**reply, "target": predicted, "target_source": predicted_source, **self._dry_run_receipt()}
        self._push_qpos(vector, action_space, with_gripper=False)
        reference, flags = self._pose_target_reference(before, predicted, settle)
        if reference is None:  # 命令未落地 / 无目标位姿：不谎报到位
            return {
                **reply,
                "target": predicted,
                "target_source": predicted_source,
                "reached": None,
                "reason": flags.get("reason", "target pose unavailable"),
                **flags,
            }
        return {
            **reply,
            "target": reference,
            "target_source": "pose_target",
            **flags,
            **self._settle_action(reference, indices, ActionSpace.POSE, settle),
        }

    # ---- 到位等待（settle）---------------------------------------------------

    def _pose_target_reference(
        self, before: np.ndarray | None, predicted: np.ndarray | None, override: Any = None
    ) -> tuple[np.ndarray | None, dict]:
        """Use the target sampled after this exact command was applied, including zero deltas."""
        config = self._settle_config.with_override(override)
        current = self._confirmed_target(ActionSpace.POSE, config)
        if self._motion_interrupted():
            return None, {"reached": False, "interrupted": True, "reason": "motion interrupted by a newer Edge command"}
        if current is None:
            return None, {"no_pose_target": True, "reason": "robot publishes no observations/pose_target"}
        flags = {}
        if predicted is not None and self._pose_targets_differ_beyond(
            current, predicted, self._qpos_stride(ActionSpace.POSE), config
        ):
            flags["base_changed"] = True
        return current, flags

    @staticmethod
    def _pose_values_differ(left: np.ndarray | None, right: np.ndarray | None, per_arm: int) -> bool:
        """两个 RPent 布局向量的**位姿值**（每臂前 6 维）是否不同（夹爪列不参与比较）。"""
        if left is None or right is None or per_arm <= 0:
            return False
        a = np.asarray(left, dtype=np.float64).reshape(-1)
        b = np.asarray(right, dtype=np.float64).reshape(-1)
        for index in range(min(a.size, b.size) // per_arm):
            start = index * per_arm
            if not np.allclose(a[start : start + 6], b[start : start + 6], atol=1e-9, rtol=0.0):
                return True
        return False

    @staticmethod
    def _pose_targets_differ_beyond(left: np.ndarray, right: np.ndarray, per_arm: int, config: SettleConfig) -> bool:
        """两个目标位姿是否差出**到位容差**（位置米 / 姿态弧度分项比）——用于 ``base_changed``。"""
        a = np.asarray(left, dtype=np.float64).reshape(-1)
        b = np.asarray(right, dtype=np.float64).reshape(-1)
        for index in range(min(a.size, b.size) // per_arm):
            start = index * per_arm
            if np.linalg.norm(a[start : start + 3] - b[start : start + 3]) > config.pos_tol:
                return True
            delta_rpy = wrap_angles(a[start + 3 : start + 6] - b[start + 3 : start + 6])
            if np.linalg.norm(delta_rpy) > config.rot_tol:
                return True
        return False

    @staticmethod
    def _add_pose_delta(base: np.ndarray, vector: np.ndarray, per_arm: int) -> np.ndarray:
        """``base + vector``（RPent 布局，逐臂叠加；rpy 相加后 wrap）——仅用于回执里的预测值。"""
        target = np.array(base, dtype=np.float32, copy=True)
        for index in range(min(np.asarray(base).size, np.asarray(vector).size) // per_arm):
            start = index * per_arm
            target[start : start + per_arm] += vector[start : start + per_arm]
            target[start + 3 : start + 6] = wrap_angles(target[start + 3 : start + 6])
        return target

    def _settle_action(
        self,
        target: np.ndarray,
        indices: list[int],
        space: ActionSpace,
        override: Any = None,
        *,
        gripper_target: np.ndarray | None = None,
    ) -> dict:
        """下发后等机器人到位 → ``reached`` / ``final_err`` / ``elapsed_s``（RPent 据此判成败）。

        为什么要等：``rollout`` 只负责“设目标”，由机器人侧循环限速靠近（``observe`` 只读缓存）；
        立即返回会让 RPent 紧接着的 ``dump_state`` 看到**尚未动的那一帧** → planner 以为命令无效、
        重试或振荡。容差 / 停滞 / 超时的语义与回执字段见 :mod:`~motrix_edge.server.rpent.settle`。

        ``override`` 是逐次覆盖：``settle=False`` 关闭、``settle={"timeout_s": 60}`` 只改一项
        （长行程 / 慢原语由调用方自己给足时间，不用改部署配置）。

        ``gripper_target``：**只有本次确实改了夹爪目标**时才传（目标向量），夹爪误差才参与到位判定。
        一直夹着物体却把「开合度没到命令值」当成没到位，会让之后每个关节原语都白等一个停滞窗口。
        """
        if override is None:
            # 逐次 override 由 ``call()`` 提前解析进 context（reset 等无参原语靠它）
            config = _motion_config.get() or self._settle_config
        else:
            config = self._settle_config.with_override(override)
        if self._dry_run or not config.enabled:
            return unreached("dry_run" if self._dry_run else "settle disabled")
        if space is ActionSpace.POSE:
            self._view.require_adapter()  # 未绑定 adapter → state 错
            if self._view.value_dim(ActionSpace.POSE) <= 0:
                return unreached("robot reports no end-effector pose (observations/pose)")
        gated = (gripper_target, indices) if gripper_target is not None and space is ActionSpace.JOINT else None
        return wait_for_reached(
            lambda: self._motion_sample(
                lambda frame: self._settle_errors(target, indices, space, frame=frame),
                gripper_target=gated,
            ),
            space=space,
            config=config,
            interrupted=self._motion_interrupted,
        )

    def _settle_errors(
        self, target: np.ndarray, indices: list[int], space: ActionSpace, *, frame: dict | None = None
    ) -> tuple[float, float | None, float | None] | None:
        """当前观测与目标的误差 → ``(主误差, 位置误差, 姿态/关节误差)``；无帧 → ``None``。

        - ``pose``：位置误差 = ``‖Δxyz‖``（米）、姿态误差 = ``‖Δrpy‖``（弧度；逐臂取最差），
          主误差 = 两者较大者（只用于回执展示与停滞追踪，**到位判定分项比**，见
          :meth:`~motrix_edge.server.rpent.settle.SettleConfig.within`）；
        - 关节：主误差 = 姿态误差 = 逐关节最大 ``|Δq|``（夹爪单独使用开合度容差）；位置误差为 ``None``。

        当前值走 :meth:`_qpos`（每轮询都取当前帧的**实测** qpos，含夹爪槽）且**每次轮询取当前帧**，
        所以 MIT 的稳态误差会被如实计入，不会把「下发过目标」当成「已到位」。
        """
        self._view.require_adapter()  # 未绑定 adapter → state 错
        stride = self._qpos_stride(space)
        source = space if space is ActionSpace.POSE else ActionSpace.JOINT
        current = self._qpos(source, frame=self._view.frame() if frame is None else frame)
        if current is None or stride <= 0 or not np.all(np.isfinite(current)) or not np.all(np.isfinite(target)):
            return None
        if source is ActionSpace.POSE:
            value_dim = self._view.value_dim(ActionSpace.POSE)
            if value_dim < 6:
                return None
            pos_err = 0.0
            rot_err = 0.0
            for index in indices:
                observed = current[index * stride : index * stride + value_dim]
                wanted = target[index * stride : index * stride + value_dim]
                if observed.size != value_dim or wanted.size != value_dim:
                    return None
                pos_err = max(pos_err, float(np.linalg.norm(np.asarray(wanted[:3]) - observed[:3])))
                rot_err = max(rot_err, float(np.linalg.norm(wrap_angles(np.asarray(wanted[3:6]) - observed[3:6]))))
            return max(pos_err, rot_err), pos_err, rot_err
        worst = 0.0
        for index in indices:
            observed = current[index * stride : (index + 1) * stride - 1]
            wanted = target[index * stride : (index + 1) * stride - 1]
            if observed.size != wanted.size:
                return None
            worst = max(worst, float(np.max(np.abs(wanted - observed))))
        return worst, None, worst

    def _qpos_stride(self, space: ActionSpace) -> int:
        """该空间下一条 **qpos** 的每臂宽度（= 值维数 + 夹爪 1）；空间未声明 → ``0``。

        qpos / action 按每臂「值 + 夹爪」交错：值段是真正的
        控制内容（``value_dim``），夹爪是每臂末位；``gripper`` 空间的值段**就是**夹爪，故无 ``+1``。
        未声明时返回 ``0``（而不是 ``1``）：否则会把值段的第 0 维当夹爪槽读出来。
        """
        value_dim = self._view.value_dim(space)
        if value_dim <= 0:
            return 0
        return value_dim if space is ActionSpace.GRIPPER else value_dim + 1

    def _arm_indices(self, arm: str | None, arms: list[str]) -> list[int]:
        """``arm`` → 臂下标列表（``None`` = 全部启用臂；未知臂名 → 拒绝）。"""
        if arm is None or arm == "":
            return list(range(len(arms) or 1))
        name = str(arm).strip().lower()
        if name not in arms:
            raise RpentError(f"unknown arm {arm!r} (enabled: {arms})", kind="argument")
        return [arms.index(name)]

    def _send_qpos(self, target: np.ndarray, space: ActionSpace, indices: list[int], settle: Any) -> dict:
        """写原语尾部：下发一条 **qpos** 并等到位 → ``{"sent": …}`` + settle 回执。

        ``dry_run`` 与「已下发」两种形态在这里统一（写原语不必各自铺一遍 dry-run 回执）。
        """
        if self._dry_run:
            return self._dry_run_receipt()
        return {"sent": self._push_qpos(target, space), **self._settle_action(target, indices, space, settle)}

    def _push_qpos(self, qpos, space: ActionSpace, *, allow_refusal: bool = False, with_gripper: bool = True) -> bool:
        """下发一条 **qpos**：按 ``layout`` 一处下发（遥操作中被拒 → ``False``）。

        ``layout`` = ``"<space>+gripper"``：值段与夹爪段在**同一控制拍**写入（拆成两条做不到
        原子，会留下「夹爪已更新、关节还是上一步」的中间态）。

        ``dry_run`` 下**绝不碰 adapter**：各写方法已在前头早返回并给出 ``sent: false`` 回执，
        这里是兜底——真走到这里说明有路径漏了，响亮报错而不是默默把机器人动了。

        ``with_gripper=False``：只发值段（``pose_delta`` 用——增量原语不动夹爪，qpos 的夹爪槽只是
        占位；顺手把实测夹爪当绝对目标重发会把未走完的夹爪目标抹回实测值）。
        """
        if self._dry_run:
            raise RpentError(
                "dry_run is enabled: this path would send a real action (refusing to move the robot)",
                kind="state",
            )
        vector = np.asarray(qpos, dtype=np.float32).reshape(-1)
        stride = self._qpos_stride(space)
        count = max(len(self._view.arms), 1)
        if stride <= 0 or vector.size != stride * count:
            raise RpentError(
                f"action dim {vector.size} != {space.value} qpos layout ({stride} per arm × {count})",
                kind="argument",
            )
        # qpos 本身就是「每臂块 = 值段 + 夹爪」的排列 → 原样就是 ``<space>+gripper`` 的动作序列
        blocks = vector.reshape(count, stride)
        if space is ActionSpace.GRIPPER:
            layout, action = space.value, blocks[:, -1].copy()
        elif with_gripper:
            layout = f"{space.value}{VALUE_LAYOUT_SEPARATOR}{ActionSpace.GRIPPER.value}"
            action = vector
        else:
            layout, action = space.value, blocks[:, : stride - 1].reshape(-1).copy()
        selected = [str(arm) for arm in self._view.arms] or None
        actions = self._flat_action_group(action, layout=layout, arms=selected)
        try:
            sent = (
                self._view.require_adapter().rollout_actions(actions) is not False
                if allow_refusal
                else self._dispatch_action_group(actions)
            )
        except ValueError as exc:  # 维度 / 布局不符：不静默补齐
            raise RpentError(str(exc), kind="argument") from exc
        if not sent and not allow_refusal:
            raise RpentError("robot refused the action (teleop / human takeover in progress)", kind="state")
        return sent

    def _dispatch_motion(self, action, *, layout, arms=None) -> bool:
        """把旧原语的 flat 动作变成逐 executor 动作组后同步提交。"""
        return self._dispatch_action_group(self._flat_action_group(action, layout=layout, arms=arms))

    def _flat_action_group(self, action, *, layout: str, arms: list[str] | None) -> list[dict]:
        adapter = self._view.require_adapter()
        selected = list(self._view.arms if arms is None else arms)
        if not selected:
            raise RpentError("motion requires at least one arm executor", kind="unsupported")
        try:
            width = sum(dim for _kind, dim in adapter.parse_layout(layout))
        except ValueError as exc:
            raise RpentError(str(exc), kind="argument") from exc
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        if values.size != len(selected) * width or not np.all(np.isfinite(values)):
            raise RpentError("motion values do not match layout and selected arms", kind="argument")
        blocks = values.reshape(len(selected), width)
        return [
            {"executor": f"arm/{arm}", "layout": layout, "values": blocks[index].tolist()}
            for index, arm in enumerate(selected)
        ]

    def _dispatch_action_group(self, actions: list[dict]) -> bool:
        """把整组动作作为一条 rollout 命令提交到控制线程。"""
        adapter = self._view.require_adapter()
        return self._dispatch_target(lambda: adapter.rollout_actions(actions))

    def _dispatch_target(self, send: Callable[[], bool]) -> bool:
        """共享单动作与动作组的同步提交回执、拒绝和不确定结果语义。"""
        command_id = uuid.uuid4().hex
        receipt = {"command_id": command_id, "execution_status": "unconfirmed"}
        _motion_receipt.set(receipt)
        try:
            sent = send()
        except ValueError as exc:
            receipt.update(execution_status="rejected", error=str(exc))
            raise RpentError(str(exc), kind="argument") from exc
        except NotImplementedError as exc:
            receipt.update(execution_status="rejected", error=str(exc))
            raise RpentError(str(exc), kind="unsupported") from exc
        except httpx.HTTPStatusError as exc:
            status = "rejected" if exc.response.status_code == 422 else "unconfirmed"
            receipt.update(execution_status=status, error=str(exc))
            raise _MotionIncomplete(f"motion dispatch failed: {exc}") from exc
        except Exception as exc:
            # The command may have reached the robot; never retry a delta with a new command ID.
            receipt.update(execution_status="unconfirmed", error=str(exc))
            raise _MotionIncomplete(f"motion dispatch failed: {exc}") from exc
        if sent is False:
            receipt.update(execution_status="rejected", error="teleop / human takeover")
            raise _MotionIncomplete("robot refused the action (teleop / human takeover in progress)")
        # 下发返回 = 控制线程已提交目标；此后的新帧才可能携带新目标（避免拿提交前的帧当结果）。
        self._mark_frame_baseline()
        receipt["execution_status"] = "applied"
        adapter = self._view.require_adapter()
        caller_revision = getattr(adapter, "caller_motion_revision", None)
        if callable(caller_revision):
            _applied_revision.set(caller_revision())
        else:
            with self._local_motion_lock:
                self._local_motion_revision += 1
                _applied_revision.set(self._local_motion_revision)
        return True

    def _motion_interrupted(self) -> bool:
        expected = _applied_revision.get()
        if expected is None:
            return False
        adapter = self._view.require_adapter()
        revision = getattr(adapter, "motion_revision", None)
        if revision is None:
            with self._local_motion_lock:
                revision = self._local_motion_revision
        return revision != expected

    def _mark_frame_baseline(self) -> None:
        """Record the current observation revision; only newer frames may prove this command."""
        _frame_baseline.set(self._view.frame_revision())

    def _next_frame(self, config: SettleConfig) -> tuple[int, dict] | None:
        """Return the next control sample **newer than this command's baseline**, or ``None``.

        Versioned caches (production ``FrameManager``) block until a new frame is published, so a
        frozen feed fails stale instead of replaying the cached frame. Caches without revisions
        (test doubles) treat each ``latest()`` as a new sample.
        """
        baseline = _frame_baseline.get()
        if baseline is None:
            frame = self._view.frame()
            seq = _sample_seq.get()
            _sample_seq.set(seq + 1)
            return seq, frame
        revision = self._view.wait_for_frame_update(baseline, config.max_sample_age_s)
        if revision <= baseline:
            return None
        _frame_baseline.set(revision)
        return revision, self._view.frame()

    def _confirmed_snapshot(self) -> dict | None:
        """One fresh post-command observation sample (``None`` = no new frame yet)."""
        config = _motion_config.get() or self._settle_config
        fresh = self._next_frame(config)
        if fresh is None:
            return None
        seq, frame = fresh
        return {"observation": frame, "sample_seq": seq, "sample_age_s": 0.0}

    def _confirmed_target(self, space, config):
        deadline = time.monotonic() + config.target_wait_s
        while True:
            if self._motion_interrupted():
                return None
            snapshot = self._confirmed_snapshot()
            if self._motion_interrupted():
                return None
            if snapshot is not None:
                target = self._qpos(space, frame=snapshot["observation"], source=SOURCE_TARGET)
                return target if target is not None and np.all(np.isfinite(target)) else None
            if time.monotonic() >= deadline:
                raise _MotionIncomplete("fresh applied-command target unavailable")

    def _motion_sample(self, errors, *, gripper_target=None):
        snapshot = self._confirmed_snapshot()
        if snapshot is None:
            return None
        values = errors(snapshot["observation"])
        if values is None or not all(v is None or np.isfinite(v) for v in values):
            return None
        opening_error = None
        if gripper_target is not None:
            target, indices = gripper_target
            stride = self._qpos_stride(ActionSpace.JOINT)
            slots = [index * stride + stride - 1 for index in indices]
            current = self._qpos(ActionSpace.JOINT, frame=snapshot["observation"])
            if current is None or not np.all(np.isfinite(current[slots])):
                return None
            opening_error = float(np.max(np.abs(target[slots] - current[slots])))
        return MotionSample(values, snapshot["sample_seq"], snapshot["sample_age_s"], opening_error)

    def _dry_run_receipt(self) -> dict:
        """``dry_run`` 统一回执：明确「没下发、没到位」（自描述里也能看出节点在 dry-run）。"""
        return {"dry_run": True, "sent": False, "reached": None, "reason": "dry_run"}

    def _invoke_command(self, capability: str, params: dict | None = None) -> dict:
        """经 ``CommandService`` 走命令通道（租约 + 回执）：同一条路，不另建下发链路。"""
        if self._commands is None:
            raise RpentError(f"{capability} requires the command service", kind="unsupported")
        try:
            receipt = self._commands.execute(
                command_id=f"rpent-{uuid.uuid4().hex[:12]}",
                lease_id=self._resolve_lease_id(),
                capability=capability,
                params=params or {},
                source=SOURCE_RPENT,  # 来源标记（仅日志 / 排障）
            )
        except CommandError as exc:
            raise RpentError(str(exc), kind="state") from exc
        if receipt.get("status") != "ok":
            raise RpentError(
                str(receipt.get("error") or f"{capability} rejected ({receipt.get('status')})"),
                kind="state",
            )
        return dict(receipt.get("data") or {})

    # ---- 观测 / 频率（读法全在 EdgeNodeView，这里只做 RPent 视角的拼装）----------

    def _state_vector(self, frame: dict) -> np.ndarray | None:
        """状态向量（RPent 的 ``wrapped_state_vector``）= **实测 qpos**（每臂「值 + 夹爪」交错）。

        取不到（机器人不发布该键 / 未声明 joint 空间）才退原始 ``observations/qpos``，不编造；
        ``frame`` 由调用方给定（与同一拍的状态 / 图像同源）。
        """
        vector = self._qpos(ActionSpace.JOINT, frame=frame)
        return as_float_array(frame.get(KEY_QPOS)) if vector is None else vector

    def _step_period(self) -> float:
        """动作块逐帧下发的间隔（秒）：配置 ``step_hz`` > 机器人实测频率 > 0（不额外限速）。"""
        try:
            value = float(self._step_hz or self._view.control_hz() or 0.0)
        except (TypeError, ValueError):
            value = 0.0
        return 1.0 / value if value > 0 else 0.0

    def _normalize_space(self, action_space: str | None) -> ActionSpace:
        """动作空间：缺省关节空间；适配器不支持 → 拒绝（不猜语义）。"""
        adapter = self._view.require_adapter()
        try:
            return adapter.normalize_action_space(action_space)
        except ValueError as exc:
            raise RpentError(str(exc), kind="unsupported") from exc

    def _action_space_for(self, action_space: str | None) -> ActionSpace:
        """本次下发的动作空间：配了 ``action_layout`` 时布局说了算（恒为笛卡尔目标）。"""
        if self._action_layout:
            self._view.require_adapter()
            return ActionSpace.POSE
        return self._normalize_space(action_space)

    def _prepare_actions(self, actions: Any) -> np.ndarray:
        """动作块 → 可直接下发的 ``[N, action_dim]`` 矩阵（按需做外部布局转换）。"""
        matrix = as_action_matrix(actions)
        if not self._action_layout:
            return matrix
        return self._convert_layout(matrix)

    def _convert_layout(self, matrix: np.ndarray) -> np.ndarray:
        """外部布局块 → edge 每臂 ``[xyz, rpy, gripper]`` 笛卡尔**绝对目标**（逐帧转换）。

        只做数值映射（按臂切分 / rot6d → rpy / 夹爪域 / 臂名对齐）：不缩放、不猜语义。
        布局未覆盖的 edge 启用臂用**当前目标**回填：位姿取 ``observations/pose_target``（= ``action``
        关节段的位姿投影）、夹爪槽取 ``observations/action`` 的每臂末位（**同一条目标向量的两种投影**），
        缺键才整体回落实测（``pose`` + ``qpos`` 夹爪槽）。保持的是**目标**而不是实测：MIT 有稳态误差，
        拿实测回填会把误差写进新目标，逐 chunk 累积。需 ``pose_dim > 0``。
        """
        self._view.require_adapter()  # 未绑定 adapter → state 错（与其余路径一致）
        layout_arms = resolve_layout(self._action_layout)
        edge_arms = self._view.arms
        if self._view.value_dim(ActionSpace.POSE) <= 0:
            # 布局产出的是**位姿**目标：机器人不声明 pose 空间就没法下发（不拿关节值充数）
            raise RpentError(
                f"action_layout {self._action_layout!r} produces pose targets, "
                "but the adapter does not support pose actions",
                kind="unsupported",
            )
        block = layout_block_dim()
        expected = layout_frame_dim(self._action_layout)
        if matrix.shape[1] != expected:
            raise RpentError(
                f"action_layout {self._action_layout!r} expects {expected} dims per frame, got {matrix.shape[1]}",
                kind="argument",
            )
        covered = [arm for arm in layout_arms if arm in edge_arms]
        if not covered:
            raise RpentError(
                f"action_layout {self._action_layout!r} arms {list(layout_arms)} do not match adapter arms {edge_arms}",
                kind="unsupported",
            )
        stride = self._qpos_stride(ActionSpace.POSE)
        base = None
        if any(arm not in covered for arm in edge_arms):  # 未覆盖的臂：保持**当前目标**（不是实测）
            base, _source = self._qpos_base(ActionSpace.POSE, self._view.frame())
        frames = []
        for row in matrix:
            target = (
                np.array(base, dtype=np.float32, copy=True)
                if base is not None
                else np.zeros(stride * len(edge_arms), dtype=np.float32)
            )
            for index, arm in enumerate(layout_arms):
                if arm not in covered:
                    continue
                offset = index * block
                slot = edge_arms.index(arm) * stride
                target[slot : slot + 3] = row[offset : offset + 3]
                target[slot + 3 : slot + 6] = matrix_to_rpy(rot6d_to_matrix(row[offset + 3 : offset + 9]))
                target[slot + stride - 1] = rpent_gripper_to_edge(row[offset + 9])
            frames.append(target)
        return np.asarray(frames, dtype=np.float32)
