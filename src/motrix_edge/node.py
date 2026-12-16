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

"""EdgeNode —— 节点生命周期控制器（本项目的唯一节点入口/启动对象）。

生命周期状态机（5 状态，转移合法性由 NodeLifecycle 校验）：
  INIT    初始化中（构造后默认状态）：initialize()/run() 完成初始化后进入 IDLE，不再回 INIT
  IDLE    无 adapter（探测中）：周期探测配置适配器，等待机器人进程上线
  READY   有 adapter 就绪：session run <type> 一步启动会话 → ACTIVE
  ACTIVE  任务执行中（session run 已启动；session quit 退出回 READY）
  ERROR   硬件故障 / 通信异常 / 机器人进程失联：node reset 恢复回 IDLE

命令驱动（Command / CommandBus，见 ``motrix_edge.command``）：命令词**空格分隔不用点**。
本地命令（CLI / 脚本）无需租约、不走 HTTP；HTTP 经 submit 同步等回执。**进入会话与
启动会话合并为一个流程**：``session run <type>``（type = capture / infer）选择并启动
会话一步完成（原 capture.start/infer.start + session.run 两个流程合并）。adapter 生命
周期归节点（READY 绑定、任务间保持、ERROR 恢复释放），会话复用节点 adapter（只引用
不持有）。run() 持续监听命令源并驱动 _tick 周期任务（IDLE 探测 / READY·ACTIVE 失联
检查），直到 Ctrl-C。
"""

import threading
import time

from motrix_edge.command import (
    CMD_ADAPTER_CONFIG,
    CMD_ADAPTER_CONFIG_CURRENT,
    CMD_ADAPTER_CONFIG_SET,
    CMD_CAPTURE_META_ADD,
    CMD_CAPTURE_META_DELETE,
    CMD_CAPTURE_META_DELETE_KEY,
    CMD_CAPTURE_META_EDIT,
    CMD_CAPTURE_META_LIST,
    CMD_COMPONENT_CANCEL,
    CMD_COMPONENT_EXECUTE,
    CMD_INFER_CONFIG,
    CMD_INFER_CONFIG_SET,
    CMD_INFER_MODEL,
    CMD_INFER_MODEL_SET,
    CMD_INFER_PROMPT,
    CMD_INFER_RTC,
    CMD_INFER_RTC_SET,
    CMD_LEASE_REVOKE,
    CMD_NODE_RESET,
    CMD_ROBOT_ESTOP,
    CMD_ROBOT_EXECUTE,
    CMD_ROBOT_RECORDING_CANCEL,
    CMD_ROBOT_RECORDING_END,
    CMD_ROBOT_RECORDING_START,
    CMD_ROBOT_RESET,
    CMD_ROBOT_TELEOP,
    CMD_SESSION_QUIT,
    CMD_SESSION_RUN,
    META_SOURCE,
    SOURCE_INTERNAL,
    CommandResult,
    expired_command_result,
    handle_capture_meta,
    handle_infer_rtc,
    handle_policy_config,
    ok_result,
    parse_bool,
    parse_execute_params,
    parse_meta,
    parse_teleop_mode,
    policy_config_status,
    set_policy_config,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.frame import FrameManager
from motrix_edge.policy import validate_policy_type
from motrix_edge.session import get_session
from motrix_edge.session.base import RunResult
from motrix_edge.utils.capture_meta import CaptureMetaStore
from motrix_edge.utils.data_handler import debug_print, escape_control, round_floats
from motrix_edge.utils.ports import http_url


def _noop_command_source():
    """默认命令源：无输入（返回 None）。实际 CLI / HTTP 经 CommandBus 注入。"""
    return None


class NodeState:
    """EdgeNode 节点生命周期状态（5 状态）。"""

    INIT = "init"  # 初始化中（构造后默认状态；进入 IDLE 后不再回）
    IDLE = "idle"  # 无 adapter（探测中）
    READY = "ready"  # 有 adapter 就绪
    ACTIVE = "active"  # 任务执行中
    ERROR = "error"


# 合法状态转移表（其余转移被忽略并告警）
NODE_TRANSITIONS = {
    NodeState.INIT: {NodeState.IDLE},  # 初始化完成 → IDLE（单向：进入 IDLE 后不再回 INIT）
    NodeState.IDLE: {NodeState.READY, NodeState.ERROR},
    NodeState.READY: {NodeState.ACTIVE, NodeState.ERROR},
    NodeState.ACTIVE: {NodeState.READY, NodeState.ERROR},
    NodeState.ERROR: {NodeState.IDLE},
}

# 状态 → 命令处理器方法名（处理器返回是否已回执；未处理由 _dispatch 兜底回执）
_STATE_HANDLERS = {
    NodeState.INIT: "_on_idle",  # 初始化中：任务命令被拒（与 IDLE 一致）
    NodeState.IDLE: "_on_idle",
    NodeState.READY: "_on_ready",
    NodeState.ACTIVE: "_on_active",
    NodeState.ERROR: "_on_error",
}


class NodeLifecycle:
    """EdgeNode 生命周期状态机：校验转移合法性并回调状态钩子。"""

    def __init__(self, initial=NodeState.INIT):
        self._state = initial
        self._on_enter = {}
        self._on_exit = {}

    @property
    def state(self):
        return self._state

    def can_transition(self, target):
        return target in NODE_TRANSITIONS[self._state]

    def transition(self, target, reason=""):
        if target == self._state:
            return self._state
        if not self.can_transition(target):
            debug_print(
                "NodeLifecycle",
                f"Illegal transition ignored: {self._state} → {target} ({reason})",
                "ERROR",
            )
            return self._state
        if self._state in self._on_exit:
            self._on_exit[self._state](self._state)
        self._state = target
        if self._state in self._on_enter:
            self._on_enter[self._state](self._state)
        return self._state

    def on_enter(self, state, cb):
        self._on_enter[state] = cb

    def on_exit(self, state, cb):
        self._on_exit[state] = cb


class EdgeNode:
    """EdgeNode 节点控制器 —— 拥有完整持续的控制流程。"""

    def __init__(
        self,
        base_cfg,
        command_source=None,
        poll_interval=0.02,
        frame_manager=None,
        probe_interval=2.0,
        alive_check_interval=2.0,
        capture_status_interval=2.0,
        observe_interval=0.05,
        capture_meta_store=None,
        lease_manager=None,
    ):
        self.base_cfg = base_cfg
        self.command_source = command_source if command_source is not None else _noop_command_source
        self.poll_interval = poll_interval
        # Edge 级观测帧缓存（FrameManager）：session 写入、preview / WebRTC 读取
        self.frame_manager = frame_manager or FrameManager()
        self.lifecycle = NodeLifecycle(NodeState.INIT)  # 构造后默认 INIT；initialize()/run() 后进入 IDLE
        self.session = None
        self.session_type = None
        # Edge 级租约管理器（注入，供 lease revoke 命令清理幽灵租约）：由 __main__ 创建传入
        self.lease_manager = lease_manager
        # 运行时 adapter 能力配置（enabled_arms / enabled_cameras）：由命令 /
        # 前端（adapter config）设置，adapter discover 绑定时应用（不读 edge.yml）。
        self.adapter_config: dict = {}
        # 任务线程（session run 启动后台线程）：启动后置非 None，任务期间主循环不 poll
        # 命令（会话命令由任务线程内的会话循环消费）；_tick 检测线程结束收尾。
        self._task_thread = None
        self._task_result = None

        # 节点级 active adapter（生命周期归节点）：IDLE 探测到可用后绑定，任务间保持，
        # ERROR 恢复时释放；会话复用（注入），不各自实例化。
        self.adapter = None
        self.adapter_name = None  # 绑定 adapter 的展示名称（discover 赋予 name）
        self.adapter_type = None  # 绑定 adapter 的类型（entry point 名，用于实例化）
        self._adapter_target_warned = False  # 探测目标回落的告警只打一次（周期探测不刷屏）
        # 周期任务参数（_tick）：探测间隔 / 失联检查间隔 / 采集状态刷新间隔 / 观测间隔（秒）
        self.probe_interval = probe_interval
        self.alive_check_interval = alive_check_interval
        self.capture_status_interval = capture_status_interval
        self.observe_interval = observe_interval
        self._last_probe = 0.0
        self._last_alive_check = 0.0
        self._last_capture_status = 0.0
        self._last_observe = 0.0
        # adapter.health() 缓存（含 robot 名义/实测控制频率）：由 _check_adapter_alive 周期刷新，
        # server /v1/captures|infers 只读缓存，**不因前端轮询而实时请求 SDK**。
        self.adapter_health = None
        # 采集状态缓存（adapter.capture_status()）；
        # 主循环（READY / ACTIVE）周期刷新，server /v1/captures 只读缓存。
        self._capture_status = None
        # 采集元信息选项存储（config/capture.yml）：capture meta 配置命令读写；缺省用
        # 默认路径（与 server / 会话同源），测试可注入临时 store。
        self.capture_meta_store = capture_meta_store if capture_meta_store is not None else CaptureMetaStore()

        # 状态进入日志钩子（INIT/IDLE/READY/ACTIVE/ERROR 统一注册到 _log_state）
        for state in (NodeState.INIT, NodeState.IDLE, NodeState.READY, NodeState.ACTIVE, NodeState.ERROR):
            self.lifecycle.on_enter(state, self._log_state)

    @property
    def state(self):
        return self.lifecycle.state

    @property
    def capture_status(self):
        """采集状态缓存（adapter.capture_status()；主循环周期刷新，server 只读）。

        Edge 主循环在 READY / ACTIVE 期间自行周期查询并缓存（**不限采集会话**），前端
        轮询 /v1/captures 只读本缓存——edge 运行不依赖前端。
        """
        return self._capture_status

    def _log_state(self, state):
        """状态进入日志（NodeLifecycle.on_enter 钩子，消息在进入时求值）。

        统一格式 ``<状态> · <一句话>``：状态在前便于扫读，“下一步做什么”只给可操作的（IDLE 给探测目标、
        ERROR 给恢复命令）。
        """
        if state == NodeState.INIT:
            debug_print("EdgeNode", "INIT · 节点初始化中（构造后默认状态）", "INFO")
        elif state == NodeState.IDLE:
            host, port = self._adapter_target()
            debug_print("EdgeNode", f"IDLE · 等待机器人进程（探测 {escape_control(http_url(host, port))}）", "INFO")
        elif state == NodeState.READY:
            debug_print(
                "EdgeNode",
                f"READY · 已绑定 {escape_control(str(self.adapter_name or '-'))}"
                f"（{escape_control(str(self.adapter_type or '-'))}）",
                "INFO",
            )
        elif state == NodeState.ACTIVE:
            debug_print("EdgeNode", f"ACTIVE · {self.session_type or '-'} 会话执行中", "INFO")
        else:
            debug_print("EdgeNode", "ERROR · 硬件 / 通信异常，恢复：node reset", "ERROR")

    # ------------------------------------------------------------------
    # 主控制循环（完整持续的控制流程，直到 Ctrl-C）
    # ------------------------------------------------------------------
    def initialize(self):
        """执行节点初始化（INIT → IDLE）：初始化完成后进入 IDLE 探测机器人进程。

        INIT 仅存在于初始化阶段（构造后默认状态）；进入 IDLE 后不再回 INIT（状态机
        单向转移）。重复调用（已离开 INIT）为 no-op。
        """
        self.lifecycle.transition(NodeState.IDLE)  # 状态入日志在 _log_state（不在两处各说一遍）
        return self.state

    def run(self):
        """持续监听命令并驱动生命周期。返回最终状态。"""
        self.initialize()  # 初始化（INIT → IDLE）；INIT 仅存在于初始化阶段
        debug_print("EdgeNode", "EdgeNode 主循环启动，持续监听命令...", "INFO")
        try:
            while True:
                self._tick()  # 周期任务：探测 / 失联检查 / 任务线程收尾
                if self._task_thread is None:
                    cmd = self.command_source()
                    if cmd is not None:
                        self._dispatch(cmd)
                # 安全命令旁路：任务运行期间普通命令由会话消费，但急停必须**任何状态**立即生效
                # （否则一条几分钟级的长操作——如推理预热加载模型——会把急停一起挡住）
                critical = self._poll_critical()
                if critical is not None:
                    self._dispatch(critical)
                time.sleep(self.poll_interval)
        except KeyboardInterrupt:
            debug_print("EdgeNode", "用户中断，退出。", "WARNING")
        finally:
            self._join_task_thread()
            self._shutdown_session()
            self._release_adapter()
        return self.lifecycle.state

    def _poll_critical(self):
        """取一条安全命令（急停等）：命令源支持旁路（``CommandBus.poll_critical``）才取。

        任务线程活着时主循环不 poll 普通命令（避免与会话抢命令），但安全命令例外——
        它们不该被任何长操作（预热 / 推理 / 采集）阻塞。
        """
        poll = getattr(self.command_source, "poll_critical", None)
        return poll() if callable(poll) else None

    # ------------------------------------------------------------------
    # 命令分发（依据当前生命周期状态；处理后统一回执）
    # ------------------------------------------------------------------
    def _dispatch(self, cmd):
        """按当前状态分发命令到处理器；未处理的命令统一回执「not applicable」。"""
        if cmd is None:
            return
        state = self.lifecycle.state

        # 急停：全局安全命令，任何非 ERROR 状态都先转 ERROR 再回执
        if cmd.name == CMD_ROBOT_ESTOP:
            if state != NodeState.ERROR:
                self._enter_error("estop")
            self._reply(cmd, ok_result(node_state=self.state))
            return

        # RTC 配置（infer rtc / infer rtc set <json>）：配置级命令，任何状态均可用；写内存态
        # base_cfg["policy"]["rtc"]，下次 session run infer 实例化 RTCManager 时生效
        # （会话内由 InferSession 额外应用到正在运行的 manager，下一块起生效）。
        if cmd.name in (CMD_INFER_RTC, CMD_INFER_RTC_SET):
            self._reply(cmd, self._on_infer_rtc(cmd))
            return

        # 策略配置命令族（infer config / infer config set <json> / infer prompt <text> /
        # infer model(set)）：**每个策略有自己的独立配置项**（prompt / 模型路径 / 设备…）；
        # 配置级命令，任何状态可用（写内存态 base_cfg["policy"]，不写回 yaml），下次
        # session run infer 生效；会话内由 InferSession 额外写入运行中的策略客户端。
        if cmd.name in (
            CMD_INFER_CONFIG,
            CMD_INFER_CONFIG_SET,
            CMD_INFER_PROMPT,
            CMD_INFER_MODEL,
            CMD_INFER_MODEL_SET,
        ):
            self._reply(cmd, self._on_policy_config(cmd))
            return

        # 采集元信息选项（capture meta list/add/edit/delete/delete-key）：配置级命令，任何状态
        # 均可用（读写 config/capture.yml 的 meta 段；与 infer config 同一语义，与会话状态机解耦）。
        if cmd.name in (
            CMD_CAPTURE_META_LIST,
            CMD_CAPTURE_META_ADD,
            CMD_CAPTURE_META_EDIT,
            CMD_CAPTURE_META_DELETE,
            CMD_CAPTURE_META_DELETE_KEY,
        ):
            self._reply(cmd, handle_capture_meta(cmd, self.capture_meta_store))
            return

        # 运行时 adapter 能力配置（adapter config / adapter config set / adapter config current）：
        # 配置级命令，任何状态均可用；写入节点运行时状态（adapter_config），adapter discover 绑定时应用。
        if cmd.name in (CMD_ADAPTER_CONFIG, CMD_ADAPTER_CONFIG_SET, CMD_ADAPTER_CONFIG_CURRENT):
            self._reply(cmd, self._on_adapter_config(cmd))
            return

        # 撤销 Edge 当前租约（lease revoke）：配置级命令，任何状态均可用；管理员清理幽灵租约，
        # 撤销后 Edge 释放租约槽位（leasable=True），新控制端可重新签发。
        if cmd.name == CMD_LEASE_REVOKE:
            self._reply(cmd, self._on_lease_revoke(cmd))
            return

        # 状态处理器返回是否已回执；未回执（当前状态不适用）→ 兜底回执，避免 submit 挂起
        if not getattr(self, _STATE_HANDLERS[state])(cmd):
            self._reply(
                cmd,
                CommandResult(
                    status="rejected", error=f"{cmd.name} not applicable in {state}", code=ErrorCode.CONFLICT
                ),
            )

    def _reply(self, cmd, result):
        """统一回执：命令携带 reply_to（submit 通道）则回调结果。"""
        if cmd is not None and cmd.reply_to is not None:
            cmd.reply_to(result)
        return result

    def adapter_config_effective(self) -> dict | None:
        """当前绑定 adapter **实际生效**的能力配置；**未绑定 → None**。

        与 ``adapter_config``（节点运行时配置状态，可能尚未应用）不同：读 adapter 实例
        实际生效值（``configure()`` 应用后），并返回位姿动作与观测共用的 ``pose_frame``；
        ``enabled`` 为**能力启用字典**
        ``{"arms": {臂: bool}, "cameras": {相机: bool}}``（前端勾选展示 / 同步用）。

        **未绑定 adapter → None**（调用方回 404 / rejected）：能力布局（臂名 / 相机名）是
        adapter 类常量、**discover 不传**，未绑定就没有任何机型信息——拿某个 adapter 的
        常量当“默认”会展示错误机型（真机项目不猜）。
        """
        adapter = self.adapter
        if adapter is None:
            return None
        home = getattr(adapter, "_home", None)
        enabled_map = getattr(adapter, "enabled_map", None)
        return {
            "adapter": self.adapter_ref,
            "enabled": enabled_map() if callable(enabled_map) else {},
            "action_dim": getattr(adapter, "action_dim", None),
            "action_dims": dict(getattr(adapter, "action_dims", None) or {}),
            "pose_frame": getattr(adapter, "POSE_FRAME", "unknown"),
            # 各空间的全臂 home（未启用臂填充用）。
            "home": {space: [float(v) for v in values] for space, values in (home or {}).items()},
        }

    def _adapter_config_current(self):
        """adapter config current：当前 adapter 实际生效能力。

        已绑定 → 当前 adapter **实际生效**（configure 应用后）；**未绑定 → rejected(409)**
        （没有机型信息，不猜默认；见 ``adapter_config_effective``）。
        """
        cfg = self.adapter_config_effective()
        if cfg is None:
            return CommandResult(status="rejected", error="adapter not bound", code=ErrorCode.CONFLICT)
        return ok_result(**cfg)

    def _on_lease_revoke(self, cmd):
        """lease revoke：撤销 Edge 当前租约（管理员清理幽灵租约，释放可签发槽位）。

        无需指定 lease_id（撤销 Edge 当前持有的租约）；无租约 → 回执 no lease。
        回执带 ``changed``：区分「本次真的撤销」与「本就无租约 / 已撤销」（幂等），
        便于前端提示。撤销后 ``status()`` 清空槽位（leasable=True），新控制端可重新签发。
        """
        lm = self.lease_manager
        if lm is None:
            return CommandResult(status="rejected", error="lease manager not available", code=ErrorCode.NOT_IMPLEMENTED)
        lease, changed = lm.revoke_current()
        if lease is None:
            return ok_result(lease_id=None, changed=False, status="no lease to revoke")
        return ok_result(lease_id=lease.lease_id, state=lease.state.value, changed=changed)

    def _on_infer_rtc(self, cmd):
        """infer rtc / infer rtc set <json>：读写 RTC（实时动作块）参数配置。

        委托给 ``command.config_commands.handle_infer_rtc``（写内存态 ``base_cfg["policy"]["rtc"]``）；
        配置级命令（任何状态可用），下次 ``session run infer`` 生效。
        """
        return handle_infer_rtc(self.base_cfg, cmd)

    def _on_policy_config(self, cmd):
        """策略配置命令族：infer config / infer config set / infer prompt / infer model(set)。

        委托给 ``command.config_commands.handle_policy_config``（写内存态 ``base_cfg["policy"]``，
        按**当前策略的配置项 schema** 校验）；配置级命令（任何状态可用）。
        """
        return handle_policy_config(self.base_cfg, cmd)

    def _on_adapter_config(self, cmd):
        """adapter config / adapter config set <json> / adapter config current：查询 / 设置 / 查询当前生效。

        - ``adapter config``：回执节点运行时配置（enabled_arms / enabled_cameras，存状态）；
        - ``adapter config current``：回执当前绑定 adapter **实际生效**的能力配置
          （configure 应用后：启用臂 / 相机 / 动作维度 / home）；
        - ``adapter config set <json>``：按 JSON 对象（可部分）设置，并应用到当前已绑定
          adapter（经 ``apply_adapter_config``，非法 → rejected，状态不更新）。
        """
        if cmd.name == CMD_ADAPTER_CONFIG_CURRENT:
            return self._adapter_config_current()
        if cmd.name == CMD_ADAPTER_CONFIG:
            return ok_result(**self.adapter_config)
        try:
            config = parse_meta(cmd.params.get("json"))
        except ValueError as exc:
            return CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT)
        if not self.apply_adapter_config(config):
            if self.session is not None:  # 会话中拒绝变更布局（先 session quit）
                return CommandResult(
                    status="rejected",
                    error="adapter config rejected (session active: quit the session first)",
                    code=ErrorCode.CONFLICT,
                )
            return CommandResult(
                status="rejected",
                error="adapter config rejected (check enabled_arms / enabled_cameras)",
                code=ErrorCode.INVALID_ARGUMENT,
            )
        return ok_result(**self.adapter_config)

    def _on_idle(self, cmd):
        """IDLE：无 adapter，拒绝启动会话命令（探测由 _tick 驱动；探测到可用 adapter 才进 READY）。

        返回是否已回执（False 由 _dispatch 兜底回执「not applicable」）。
        """
        if cmd.name in (CMD_SESSION_RUN, CMD_ROBOT_RESET):
            debug_print("EdgeNode", "IDLE · 机器人进程未就绪，等待探测到 adapter 后再启动会话", "WARNING")
            self._reply(
                cmd,
                CommandResult(status="rejected", error="robot process not ready", code=ErrorCode.CONFLICT),
            )
            return True
        return False

    def _on_ready(self, cmd):
        """READY：session run <type> 一步完成「选择会话 + 启动任务」→ ACTIVE。

        推理会话可带 ``policy_type``（缺省用配置）与 ``config``（策略配置项，在会话实例化**之前**
        写入内存态）—— HTTP ``POST /v1/infers`` 与 CLI ``session run infer config=<json>``
        走的是同一条路径。

        返回是否已回执（False 由 _dispatch 兜底回执「not applicable」）。
        """
        if cmd.name == CMD_SESSION_RUN:
            session_type = cmd.params.get("session")
            if session_type not in ("capture", "infer"):
                self._reply(
                    cmd,
                    CommandResult(
                        status="rejected",
                        error=f"unknown session type: {session_type}",
                        code=ErrorCode.INVALID_ARGUMENT,
                    ),
                )
                return True
            policy_type = cmd.params.get("policy_type")
            if session_type == "infer":
                # policy_type 可选：缺省用配置 policy.type（与 HTTP / CLI 的会话启动契约一致，
                # 而非强制调用方显式提供 —— 修复此前真实节点对缺省 400 的分歧）。
                if not policy_type:
                    policy_type = self.base_cfg.get("policy", {}).get("type", "openpi")
                try:
                    policy_type = validate_policy_type(policy_type)
                except ValueError as exc:
                    self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
                    return True
                # 进入会话前的策略配置项（HTTP body / CLI `config=<json>`）：必须在会话实例化
                # **之前**写入内存态，故在此应用而非会话内消费；校验失败不留部分写入。
                config = cmd.params.get("config")
                if config:
                    try:
                        parsed_config = parse_meta(config, what="session run infer config")
                        set_policy_config(self.base_cfg, policy_type, parsed_config)
                    except ValueError as exc:
                        self._reply(
                            cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT)
                        )
                        return True
            # session run <type>：选择 + 启动一步完成（原 capture.start/infer.start + session.run 合并）
            debug_print(
                "EdgeNode",
                f"session run {session_type}（source={cmd.meta.get(META_SOURCE, SOURCE_INTERNAL)}）",
                "INFO",
            )
            self._reply(cmd, self._start_session(session_type, policy_type=policy_type))
            return True
        return self._handle_adapter_command(cmd)

    def _on_active(self, cmd):
        """ACTIVE：session quit 退出当前会话 → READY；robot reset 复位。其余命令不适用。

        （任务运行期间主循环不 poll，会话内命令由任务线程内的会话循环消费。）
        返回是否已回执（False 由 _dispatch 兜底回执「not applicable」）。
        """
        if cmd.name == CMD_SESSION_QUIT:  # 退出当前会话 → READY
            self._shutdown_session()
            self.lifecycle.transition(NodeState.READY)
            self._reply(cmd, ok_result(node_state=self.state))
            return True
        return self._handle_adapter_command(cmd)

    def _handle_adapter_command(self, cmd) -> bool:
        """处理 READY / ACTIVE 共用的 adapter 控制命令并统一回执。"""
        if cmd.name in (
            CMD_ROBOT_RESET,
            CMD_ROBOT_EXECUTE,
            CMD_ROBOT_TELEOP,
            CMD_COMPONENT_EXECUTE,
            CMD_COMPONENT_CANCEL,
            CMD_ROBOT_RECORDING_START,
            CMD_ROBOT_RECORDING_END,
            CMD_ROBOT_RECORDING_CANCEL,
        ):
            expired = expired_command_result(cmd, cmd.name)
            if expired is not None:
                self._reply(cmd, expired)
                return True
        if cmd.name == CMD_ROBOT_RESET:
            try:
                self.adapter.reset()
            except Exception as exc:  # noqa: BLE001 SDK HTTP / 连接失败不得击穿 node 主循环
                self._reply_adapter_error(cmd, "reset", exc)
                return True
            self._reply(cmd, ok_result(node_state=self.state))
            return True
        if cmd.name in (CMD_COMPONENT_EXECUTE, CMD_COMPONENT_CANCEL):
            if self.state != NodeState.READY:
                self._reply(
                    cmd,
                    CommandResult(status="rejected", error="component commands require READY", code=ErrorCode.CONFLICT),
                )
                return True
            operation = getattr(
                self.adapter, "execute_operation" if cmd.name == CMD_COMPONENT_EXECUTE else "cancel_task", None
            )
            if not callable(operation):
                self._reply(
                    cmd,
                    CommandResult(
                        status="rejected", error="component commands unsupported", code=ErrorCode.NOT_IMPLEMENTED
                    ),
                )
                return True
            try:
                params = cmd.params
                expected = (
                    {"component", "operation", "target"}
                    if cmd.name == CMD_COMPONENT_EXECUTE
                    else {"component", "task_id"}
                )
                if set(params) != expected or not isinstance(params["component"], str) or not params["component"]:
                    raise ValueError("component command has invalid parameters")
                if cmd.name == CMD_COMPONENT_EXECUTE:
                    if not isinstance(params["operation"], str) or not params["operation"]:
                        raise ValueError("operation must be a nonempty string")
                    data = operation(params["component"], params["operation"], params["target"])
                else:
                    if not isinstance(params["task_id"], str) or not params["task_id"]:
                        raise ValueError("task_id must be a nonempty string")
                    data = operation(params["component"], params["task_id"])
            except ValueError as exc:
                self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
                return True
            except RuntimeError as exc:
                self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.CONFLICT))
                return True
            except Exception as exc:
                self._reply_adapter_error(cmd, "component command", exc)
                return True
            self._reply(cmd, ok_result(node_state=self.state, **data))
            return True
        recording_methods = {
            CMD_ROBOT_RECORDING_START: "recording_start",
            CMD_ROBOT_RECORDING_END: "recording_end",
            CMD_ROBOT_RECORDING_CANCEL: "recording_cancel",
        }
        if cmd.name in recording_methods:
            if self.state != NodeState.READY:
                self._reply(
                    cmd, CommandResult(status="rejected", error="recording requires READY", code=ErrorCode.CONFLICT)
                )
                return True
            method = getattr(self.adapter, recording_methods[cmd.name], None)
            if not callable(method):
                self._reply(
                    cmd, CommandResult(status="rejected", error="recording unsupported", code=ErrorCode.NOT_IMPLEMENTED)
                )
                return True
            try:
                if cmd.name == CMD_ROBOT_RECORDING_START:
                    if set(cmd.params) != {"meta"} or not isinstance(cmd.params["meta"], dict):
                        raise ValueError("recording start requires a meta object")
                    data = method(cmd.params["meta"])
                else:
                    if cmd.params:
                        raise ValueError("recording end/cancel does not take parameters")
                    data = method()
            except ValueError as exc:
                self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
                return True
            except RuntimeError as exc:
                self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.CONFLICT))
                return True
            except Exception as exc:
                self._reply_adapter_error(cmd, "robot recording", exc)
                return True
            self._reply(cmd, ok_result(node_state=self.state, **data))
            return True
        if cmd.name == CMD_ROBOT_EXECUTE:
            try:
                action, layout, arms = parse_execute_params(
                    cmd.params, source=cmd.meta.get(META_SOURCE, SOURCE_INTERNAL)
                )
                self.adapter.execute(action, layout=layout, arms=arms)
            except ValueError as exc:
                self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
                return True
            except Exception as exc:  # noqa: BLE001 SDK HTTP / 连接失败不得击穿 node 主循环
                self._reply_adapter_error(cmd, "execute", exc)
                return True
            effective_layout = self.adapter.DEFAULT_LAYOUT if layout is None else layout
            data = {"node_state": self.state, "action": round_floats(action), "layout": effective_layout}
            if arms is not None:
                data["arms"] = arms
            self._reply(cmd, ok_result(**data))
            return True
        if cmd.name == CMD_ROBOT_TELEOP:
            try:
                enabled = parse_bool(cmd.params.get("enabled"))
                mode = parse_teleop_mode(cmd.params.get("mode"))
                self.adapter.set_teleop(enabled, mode)
            except ValueError as exc:
                self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
                return True
            except Exception as exc:  # noqa: BLE001 SDK HTTP / 连接失败不得击穿 node 主循环
                debug_print("EdgeNode", f"teleop command failed: {exc}", "WARNING")
                self._reply(
                    cmd,
                    CommandResult(status="error", error=f"teleop command failed: {exc}", code=ErrorCode.UPSTREAM_ERROR),
                )
                return True
            self._reply(cmd, ok_result(node_state=self.state, teleop=enabled, mode=mode if enabled else None))
            return True
        return False

    def _reply_adapter_error(self, cmd, operation: str, exc: Exception) -> None:
        """把 adapter / SDK 异常转成统一回执，保持节点主循环存活。"""
        debug_print("EdgeNode", f"{operation} command failed: {exc}", "WARNING")
        self._reply(
            cmd,
            CommandResult(status="error", error=f"{operation} command failed: {exc}", code=ErrorCode.UPSTREAM_ERROR),
        )

    def _on_error(self, cmd):
        """ERROR：node reset 恢复 → IDLE；其余命令不适用（adapter 已释放）。返回是否已回执。"""
        if cmd.name == CMD_NODE_RESET:  # node reset：故障恢复 → IDLE
            self._recover()
            self._reply(cmd, ok_result(node_state=self.state))
            return True
        return False

    # ------------------------------------------------------------------
    # 核心动作
    # ------------------------------------------------------------------
    def _start_session(self, session_type, policy_type=None):
        """session run <type>：实例化并连接会话（复用节点 active adapter）→ ACTIVE → 启动任务线程。

        选择会话与启动任务**合并为一个流程**（原 capture.start/infer.start + session.run
        两步合并）：实例化 + session_start → 进入 ACTIVE → 后台线程跑会话 run()。
        单 adapter 包：采集 / 推理都基于节点 discover 绑定的唯一 adapter，无选择环节。
        policy_type：推理策略类型（仅 infer；命令携带，缺省用配置）。
        返回 CommandResult（成功带 session state / adapter 身份；失败 rejected）。
        """
        if self._task_thread is not None and self._task_thread.is_alive():
            return CommandResult(status="rejected", error="task already running", code=ErrorCode.CONFLICT)
        try:
            self._shutdown_session()
            self.session = get_session(
                self.base_cfg,
                session_type=session_type,
                command_source=self.command_source,
                frame_manager=self.frame_manager,
                adapter=self.adapter,  # 复用节点 active adapter（生命周期归节点）
                policy_type=policy_type,
                capture_meta_store=self.capture_meta_store,  # 同一实例（单锁）
            )
            self.session_type = session_type
            self.session.session_start()  # 连接硬件/初始化会话（adapter 已就绪则跳过 discover）
            debug_print(
                "EdgeNode",
                f"已实例化并连接会话: {self.session.name} "
                f"(adapter={self.adapter_name or self.adapter_type or 'bound'})",
                "INFO",
            )
            self.lifecycle.transition(NodeState.ACTIVE)  # 进入 ACTIVE
            # 启动任务：后台线程跑会话 run()（任务运行期间主循环不再 poll 命令）
            self._task_result = None
            self._task_thread = threading.Thread(target=self._task_entry, name="session-run", daemon=True)
            self._task_thread.start()
            return ok_result(
                node_state=self.state,
                session=self.session_type,
                state=getattr(self.session, "state", None),
                adapter=self.adapter_ref,
                policy=getattr(self.session, "policy_type", None),
                # 会话启动回执一并带回「当前活跃租约」与策略配置项状态：HTTP 端点
                # （/v1/infers · /v1/captures）与 CLI 拿到的字段完全一致，服务层无需再拼装回执。
                lease_id=self.lease_manager.status()["lease_id"] if self.lease_manager is not None else None,
                policy_config=policy_config_status(self.base_cfg, policy_type) if session_type == "infer" else None,
            )
        except Exception as exc:
            self._shutdown_session()
            debug_print("EdgeNode", f"会话 {session_type} 启动失败: {exc}", "ERROR")
            self._enter_error(str(exc))
            return CommandResult(
                status="rejected", error=str(exc), code=ErrorCode.CONFLICT, data={"node_state": self.state}
            )

    def _task_entry(self):
        """任务线程入口：阻塞跑会话 run()，结果存 _task_result（由 _tick 收尾消费）。"""
        try:
            result = self.session.run()
        except Exception as exc:
            debug_print("EdgeNode", f"会话运行异常: {exc}", "ERROR")
            result = RunResult.ERROR
        self._task_result = result

    def _handle_result(self, result):
        """根据会话 run() 的返回结果推进节点状态（4 状态），并补发退出命令回执。

        退出命令（session quit）由会话记录于 ``session.exit_command``，处理时不立即
        回执，由这里在节点状态落定后补发（HTTP exit 同步等到 node READY）。
        """
        exit_cmd = self._session_exit_command()
        if result == RunResult.ERROR:
            # _enter_error 内部先 safe_stop（急停/异常路径立即停机）再切 ERROR
            self._enter_error("任务执行中发生错误")
            if exit_cmd is not None:
                self._reply(
                    exit_cmd,
                    CommandResult(
                        status="error", error="task error", code=ErrorCode.INTERNAL, data={"node_state": self.state}
                    ),
                )
        else:
            # FINISHED / INTERRUPTED：释放会话，回到 READY（adapter 保留，可再选任务）
            self._shutdown_session()
            self.lifecycle.transition(NodeState.READY)
            if exit_cmd is not None:
                self._reply(exit_cmd, ok_result(node_state=self.state))

    def _session_exit_command(self):
        """当前会话记录的退出命令（任务结束时补发回执用）。"""
        session = self.session
        return getattr(session, "exit_command", None) if session is not None else None

    def _join_task_thread(self):
        """退出前等待任务线程结束（避免后台线程与资源释放竞争）。"""
        thread = self._task_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)

    def _safe_stop(self):
        """安全停止（幂等）：让当前会话立即停止机器人运动；无会话时 no-op。"""
        if self.session is not None:
            try:
                self.session.safe_stop()
            except Exception as exc:
                debug_print("EdgeNode", f"safe_stop failed: {exc}", "ERROR")

    def _enter_error(self, reason):
        # 先安全停止（急停/任意任务异常路径立即停机），再进入 ERROR：状态标签不能替代现场停止动作
        self._safe_stop()
        # 失联/健康失败等由 node 主循环触发的 ERROR 时，任务线程（会话循环）仍在运行，
        # 会继续消费总线命令并把 node reset 等恢复命令拦截为「not applicable」。
        # 终止任务线程，让 node 主循环恢复 poll 命令（ERROR 恢复命令可达 _on_error）。
        self._stop_task_thread()
        self.lifecycle.transition(NodeState.ERROR, reason=reason)

    def _stop_task_thread(self):
        """结束任务线程：请求会话停止并等待线程退出；失败仅清标记（线程 daemon，随进程退出）。"""
        session = self.session
        if session is not None:
            stop = getattr(session, "stop", None)
            if callable(stop):
                try:
                    stop()
                except Exception as exc:  # noqa: BLE001
                    debug_print("EdgeNode", f"stop session failed: {exc}", "ERROR")
        thread = self._task_thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)  # 等会话循环检查 stop 后退出（每轮极快）
        self._task_thread = None
        self._task_result = None

    def _recover(self):
        """ERROR → IDLE：释放会话与 adapter，重新探测机器人进程。"""
        debug_print("EdgeNode", "尝试恢复：释放会话与 adapter 回到 IDLE...", "INFO")
        self._shutdown_session()
        self._release_adapter()
        self.lifecycle.transition(NodeState.IDLE)

    # ------------------------------------------------------------------
    # 周期任务（_tick）：adapter 探测 / 失联检查
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        """主循环周期任务：任务线程收尾 + IDLE 探测 + 失联检查 + 持续观测 + 采集状态刷新。"""
        self._finish_task_thread()
        state = self.lifecycle.state
        if state == NodeState.IDLE:
            self._probe_adapter()
        elif state in (NodeState.READY, NodeState.ACTIVE):
            self._check_adapter_alive()
            self._observe()  # 持续观测（无需进入会话；显示观测统一归节点，会话不再写）
            # 采集状态与 health 同节奏周期刷新（**不限采集会话**）：进会话前也要能看到
            # 进程是否在采集（可能由现场直接启动的采集）、元信息与数据目录。
            self._refresh_capture_status()

    def _observe(self) -> None:
        """节点级持续观测：把最新观测写入 FrameManager（观测不依赖「进入会话」）。

        有绑定 adapter（READY / ACTIVE，含采集会话）时周期 ``adapter.observe()`` →
        ``frame_manager``，供 preview / WebRTC 读取——**显示观测统一由节点负责**，会话
        不再写 frame_manager（采集会话不再 observe；推理会话 observe 仅作推理输入）。
        """
        if self.adapter is None:
            return
        now = time.monotonic()
        if now - self._last_observe < self.observe_interval:
            return
        self._last_observe = now
        try:
            obs = self.adapter.observe()
        except Exception as exc:  # noqa: BLE001 观测失败不中断（瞬态无帧 / 进程忙）
            debug_print("EdgeNode", f"observe failed: {exc}", "WARNING")
            return
        if obs is not None:
            self.frame_manager.update(obs)

    def _finish_task_thread(self) -> None:
        """任务线程结束收尾：清线程标记并按结果推进节点状态。"""
        thread = self._task_thread
        if thread is None:
            return
        if thread.is_alive():
            return
        self._task_thread = None
        result = self._task_result if self._task_result is not None else RunResult.FINISHED
        self._handle_result(result)

    def _adapter_target(self) -> tuple[str, int]:
        """机器人进程的探测目标 ``(host, port)``：推导单点在 :func:`resolve_discover_target`。

        探测（:meth:`_probe_adapter`）与状态日志（``IDLE · 等待机器人进程``）共用。**不抛异常**：
        日志回调 / 周期探测里抛会被生命周期或主循环放大成启动崩溃——端口非法时**只**把端口回落
        缺省（host 仍取配置值，见 :func:`resolve_discover_host`）；host 本身非法则连 host 一起回落
        缺省。两种情况都只告警一次。
        """
        from motrix_edge.adapter import (
            DEFAULT_DISCOVER_HOST,
            DEFAULT_DISCOVER_PORT,
            resolve_discover_host,
            resolve_discover_target,
        )

        try:
            return resolve_discover_target(self.base_cfg)
        except ValueError as exc:
            try:
                host = resolve_discover_host(self.base_cfg)
            except ValueError:  # host 本身非法（不是端口）→ 连 host 一起回落缺省
                host = DEFAULT_DISCOVER_HOST
            if not self._adapter_target_warned:
                self._adapter_target_warned = True
                debug_print(
                    "EdgeNode",
                    f"{exc}；端口按缺省 {DEFAULT_DISCOVER_PORT}、host 用 {escape_control(host)} 探测",
                    "ERROR",
                )
            return host, DEFAULT_DISCOVER_PORT

    def _probe_adapter(self) -> None:
        """IDLE 下周期 discover 机器人进程：找到 → 实例化并绑定 → READY。

        探测失败（机器人进程未上线 / 网络错误 / 实例化失败）**持续重试等待上线**，
        不报错；急停 / 明确异常仍走 ERROR。
        """
        now = time.monotonic()
        if now - self._last_probe < self.probe_interval:
            return
        self._last_probe = now
        from motrix_edge.adapter import discover_adapter

        # 探测目标（host/port）与状态日志共用 ``_adapter_target``：缺省值不在这里再写一遍
        host, port = self._adapter_target()
        adapter = discover_adapter(host=host, port=port)  # 返回 None 或实例化后的 adapter
        if adapter is None:
            return
        # 应用运行时 adapter 配置（adapter config 命令 / 前端设置；不读 edge.yml）：
        # 影响 execute 的动作维度与 observe 布局（见 ``configure()``）。配置非法 → 不绑定，
        # 释放本次 discover 建立的连接等下轮重试（身份随实例一起清，不留陈旧机型）。
        self.adapter = adapter
        if not self.apply_adapter_config():
            self._release_adapter()
            return
        self.adapter_name = getattr(adapter, "name", None) or getattr(adapter, "type", None)
        self.adapter_type = getattr(adapter, "type", None) or getattr(adapter, "name", None)
        self.lifecycle.transition(NodeState.READY)

    def apply_adapter_config(self, config: dict | None = None) -> bool:
        """合并并应用运行时 adapter 配置（enabled_arms / enabled_cameras）。

        ``config`` 只更新提供的键（缺省 / ``None`` = 用已存配置重放，供 discover 绑定时应用）。
        **已绑定** → 对当前 adapter 用 ``configure()`` 原子校验（未知臂 / 相机 → 打印 ERROR、
        返回 False）；**未绑定** → 按已注册 adapter 的**类常量**静态校验（同类错误同样拒绝）。
        两种情况下配置状态都不更新。各空间 home 固定由 adapter 类常量 ``HOME`` 定义
        （不参与运行时配置）。adapter 未实现 ``configure()`` 时只存状态（True）。

        **会话进行中（采集 / 推理）一律拒绝**（返回 False）：``configure()`` 立即改变
        ``action_dim`` 与 ``observe()`` 布局，episode 中途改会让同一 episode 内
        qpos / action 维度不一致（mcap 下游按固定维度解析），推理侧按旧维度下发的动作
        也会被 ``_expand_layout`` 的维度校验拒绝。调用方据此回 409（HTTP）/ rejected
        （命令）；先 ``session quit`` 再改。

        HTTP（``POST /v1/adapters/config``）/ 命令（``adapter config set``）/ discover 绑定
        （``_probe_adapter``）共用本方法（单一入口）。
        """
        if self.session is not None:
            debug_print("EdgeNode", "adapter config rejected: session active (quit the session first)", "ERROR")
            return False
        merged = {**self.adapter_config, **{k: v for k, v in (config or {}).items() if v is not None}}
        adapter = self.adapter
        if adapter is not None:
            configure = getattr(adapter, "configure", None)
            if callable(configure):
                try:
                    configure(
                        enabled_arms=merged.get("enabled_arms"),
                        enabled_cameras=merged.get("enabled_cameras"),
                    )
                except ValueError as exc:
                    debug_print("EdgeNode", f"adapter config rejected: {exc}", "ERROR")
                    return False
        elif not self._validate_adapter_config(merged):
            return False
        self.adapter_config = merged
        return True

    def _validate_adapter_config(self, config: dict) -> bool:
        """未绑定 adapter 时按**类常量**静态校验能力配置（非法 → 打印 ERROR、返回 False）。

        已注册 adapter 的 ``ARM_NAMES`` / ``IMAGES`` 足以判未知臂 / 相机，无需实例化：
        **任一** adapter 接受即通过（不依赖「上次绑过哪个」，避免用旧机型的常量误判），
        全部拒绝才拒。这样错误停在 ``adapter config set`` 时刻，而不是等 ``_probe_adapter``
        因配置非法绑定失败——否则节点静默停在 IDLE，状态里的非法值看不出原因。
        无可用 adapter（缺失 SDK / 未注册）→ 无从校验，返回 True（留给绑定时刻）。
        """
        from motrix_edge.adapter import adapter_classes

        errors = []
        for cls in adapter_classes():
            try:
                cls.normalize_capability_config(config.get("enabled_arms"), config.get("enabled_cameras"))
            except ValueError as exc:
                errors.append(f"{cls.__name__}: {exc}")
            else:
                return True
        if not errors:
            return True  # 无可用 adapter：留给绑定时刻校验
        debug_print("EdgeNode", f"adapter config rejected (adapter not bound): {'; '.join(errors)}", "ERROR")
        return False

    def _check_adapter_alive(self) -> None:
        """READY / ACTIVE 下周期检查 adapter 心跳：进程失联 → ERROR。"""
        if self.adapter is None:
            return
        now = time.monotonic()
        if now - self._last_alive_check < self.alive_check_interval:
            return
        self._last_alive_check = now
        try:
            self.adapter_health = self.adapter.health()  # 缓存整个 HealthStatus（含频率）
            if not self.adapter_health.ok:
                # detail = robot server 给出的原因（env 持续 step 失败 / 机器人未就绪等）；
                # 为空时退回固定文案，避免出现「unreachable: 」这种半截消息
                detail = self.adapter_health.detail or "unreachable"
                self._enter_error(f"robot process {detail}")
        except Exception as exc:  # noqa: BLE001
            self.adapter_health = None
            self._enter_error(f"adapter health check failed: {exc}")

    def _refresh_capture_status(self) -> None:
        """周期查询采集状态并缓存（READY / ACTIVE 期间，与 health 同节奏）。

        ``capture_status()`` 返回采集状态；查询 / 缓存语义与
        ``health`` 一致（edge 自行查询，不依赖前端轮询，
        也不限于采集会话——未进会话时同样能看到进程状态）。
        """
        if self.adapter is None:
            self._capture_status = None
            return
        now = time.monotonic()
        if now - self._last_capture_status < self.capture_status_interval:
            return
        self._last_capture_status = now
        try:
            self._capture_status = self.adapter.capture_status()
        except Exception as exc:  # noqa: BLE001 查询失败 → 缓存置空，不中断
            debug_print("EdgeNode", f"capture_status refresh failed: {exc}", "WARNING")
            self._capture_status = None

    # ------------------------------------------------------------------
    # 资源释放
    # ------------------------------------------------------------------
    @property
    def adapter_ref(self) -> dict:
        """当前节点绑定的唯一 adapter 身份（``name`` / ``type``）——单一来源。

        单 adapter 包：回执 / 状态（``server.state.adapter_ref``）/ adapter 能力配置
        均取这里，不再各自逐字段拼。**未绑定 → 两字段均 ``None``**（与
        ``adapter_config_effective()`` 未绑定 → ``None`` 同构：不猜机型）；身份与实例
        同生命周期（``_probe_adapter`` / ``_release_adapter`` 一起置位 / 清空）。
        """
        adapter = self.adapter
        return {
            "name": self.adapter_name or getattr(adapter, "name", None),
            "type": self.adapter_type or getattr(adapter, "type", None),
        }

    def _shutdown_session(self):
        """释放当前会话资源（注入 adapter 由节点持有，不释放），不改变节点状态。"""
        if self.session is not None:
            try:
                self.session.session_finish()
            except Exception as exc:
                debug_print("EdgeNode", f"释放会话资源失败: {exc}", "ERROR")
            self.session = None
            self.session_type = None
        self._capture_status = None  # 清空采集状态缓存（会话结束后无意义）

    def _release_adapter(self) -> None:
        """释放节点级 active adapter（ERROR 恢复 / 退出时；回到无 adapter）。"""
        if self.adapter is not None:
            try:
                self.adapter.release()
            except Exception as exc:
                debug_print("EdgeNode", f"释放 adapter 失败: {exc}", "ERROR")
            self.adapter = None
            self.adapter_name = None
            self.adapter_type = None
