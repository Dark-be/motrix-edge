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

"""session 基类 —— 会话（任务执行器）的最小接口，不包含节点生命周期。

节点生命周期（IDLE / ACTIVE / ERROR）由 EdgeNode（见 node.py）统一管理。
会话仅作为被节点选择性实例化、启停的任务执行器：
  session_start()  节点进入 ACTIVE 前调用：连接硬件、初始化会话
  run()            节点进入 ACTIVE 时调用：阻塞式会话执行，返回 RunResult 告知结束原因
  session_finish() 节点释放会话资源时调用：断开硬件
  safe_stop()      安全停止（幂等、失败安全）：急停/异常时立即停止机器人运动
"""

import time

from motrix_edge.command import (
    CMD_ROBOT_ESTOP,
    CMD_ROBOT_RESET,
    META_SOURCE,
    SOURCE_INTERNAL,
    CommandResult,
    expired_command_result,
    handle_capture_meta,
    ok_result,
    parse_bool,
    parse_execute_params,
    parse_teleop_mode,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.frame import FrameManager
from motrix_edge.utils.capture_meta import CaptureMetaStore
from motrix_edge.utils.data_handler import debug_print, round_floats


def _noop_command_source():
    """默认命令源：无输入（返回 None）。实际 CLI / HTTP 经 CommandBus 注入。"""
    return None


def _cmd_name(src) -> str | None:
    """命令源返回值 → 命令名（兼容 Command / 命令名字符串 / None）。"""
    if src is None:
        return None
    return getattr(src, "name", None) or (src if isinstance(src, str) else None)


class RunResult:
    """会话 run() 的返回结果 —— session → node 的任务结束契约。

    OK          任务执行成功（会话继续运行）
    FINISHED    任务正常结束（节点释放会话并回到 IDLE，等待下一次任务选择）
    ERROR       硬件/通信异常（已安全停止；节点转 ERROR）
    INTERRUPTED 当前回合被打断（已丢弃未提交数据）、会话仍可继续（会话回 READY）
    """

    OK = "ok"
    FINISHED = "finished"
    ERROR = "error"
    INTERRUPTED = "interrupted"


class SessionState:
    """会话实时状态（供外部随时查询当前任务流程所处阶段）。"""

    INIT = "init"  # 已创建，未连接
    READY = "ready"  # 运行中（持续观测 / 持续推理）
    ERROR = "error"  # 硬件/通信异常
    FINISHED = "finished"  # 会话结束


class BaseSession:
    """所有会话的基类（任务执行器接口）。"""

    def __init__(
        self,
        base_cfg,
        name="BaseSession",
        command_source=None,
        frame_manager=None,
        adapter=None,
        capture_meta_store=None,
    ):
        self.name = name
        self.base_cfg = base_cfg
        self.command_source = command_source if command_source is not None else _noop_command_source
        self.frame_manager = frame_manager or FrameManager()  # 观测帧缓存（preview / WebRTC 消费）
        # 节点级 active adapter（注入，生命周期归节点）：会话只引用，不持有 / 不释放
        self.adapter = adapter
        # 采集元信息选项存储（config/capture.yml）：capture meta 配置命令任务态读写；
        # 进程内单实例——节点注入同一份（与 /v1/captures/meta 共用同一把锁）；
        # 缺省 None 表示会话自行按需创建，测试可注入临时 store。
        self.capture_meta_store = capture_meta_store or CaptureMetaStore()
        # 仅在机器人进程确认 capture sync 后更新；录制门槛基于本会话成功同步的元信息。
        self._synced_capture_meta: dict = {}
        self._recording = False
        # 退出命令（session quit）：submit 通道命令由节点任务结束后补发回执
        self.exit_command = None
        # 外部请求停止标志（node 失联 ERROR 时终止仍在运行的任务线程用）
        self._stop_requested = False

    def stop(self):
        """请求会话停止：设置标志，会话主循环检查后尽快返回（RunResult.ERROR）。

        供 node 失联 / 健康失败进入 ERROR 时终止仍在运行的任务线程——否则会话循环
        会与 node 主循环竞争消费总线命令，把 node reset 等恢复命令拦截为 rejected。
        """
        self._stop_requested = True

    def session_start(self):
        """连接硬件、初始化会话（节点进入 ACTIVE 前调用）。"""
        pass

    def session_finish(self):
        """释放资源（节点释放会话时调用）。"""
        pass

    def _record_capture_sync(self, meta: dict) -> None:
        """记录机器人进程已确认的同步字段；分次同步与 collector 的合并行为一致。"""
        self._synced_capture_meta.update(meta)

    @staticmethod
    def _has_recording_task(meta: dict) -> bool:
        operator = meta.get("operator")
        task_name = meta.get("task_name")
        has_operator = isinstance(operator, str) and any(
            name.strip() for name in operator.replace("，", ",").split(",")
        )
        has_task = isinstance(task_name, str) and bool(task_name.strip())
        return has_operator and has_task

    def _require_capture_sync_task(self, cmd, meta: dict) -> bool:
        """录制期间的增量同步不得清空当前 episode 的必填任务字段。"""
        if not self._recording or self._has_recording_task({**self._synced_capture_meta, **meta}):
            return True
        self._reply(
            cmd,
            CommandResult(
                status="rejected",
                error="capture sync cannot clear operator or task_name while recording",
                code=ErrorCode.CONFLICT,
            ),
        )
        return False

    def _require_recording_task(self, cmd) -> bool:
        """Loop v1 的采集人和任务名都已同步，才允许打开一轮录制。"""
        if self._has_recording_task(self._synced_capture_meta):
            return True
        self._reply(
            cmd,
            CommandResult(
                status="rejected",
                error="recording requires capture sync with non-empty operator and task_name",
                code=ErrorCode.CONFLICT,
            ),
        )
        return False

    def safe_stop(self):
        """安全停止（幂等、失败安全）：委托给机器人适配器的 safe_stop；无适配器时 no-op。"""
        adapter = getattr(self, "adapter", None)
        if adapter is not None:
            try:
                adapter.safe_stop()
            except Exception as exc:
                debug_print(self.name, f"safe_stop failed: {exc}", "ERROR")

    def _wait_ready(self, exit_cmd_name: str) -> RunResult | None:
        """阻塞等待机器人就绪（``adapter.ready``）。期间响应命令：

        - ``exit_cmd_name``（session quit 退出整个会话）→ 记录退出命令并返回 ``FINISHED``；
        - 急停 → 安全停止并返回 ``ERROR``；
        - 复位（robot reset）→ 重新 ``adapter.reset()``。
        就绪后返回 ``None``，调用方继续任务流程。
        """
        debug_print(self.name, "Waiting for robot ready...", "INFO")
        while not self.adapter.ready:
            if self._stop_requested:
                return RunResult.ERROR
            debug_print(self.name, "Robot not started yet, verify hardware.", "WARNING")
            cmd = self.command_source()
            name = _cmd_name(cmd)
            if name == exit_cmd_name:
                self._record_exit(cmd)
                return RunResult.FINISHED
            if name == CMD_ROBOT_ESTOP:
                self.safe_stop()
                # 回执与 node 的急停分支同形（ok + node_state=error）：命令**已执行**（停机），
                # 节点随后进 ERROR——不回执会让 submit 通道的调用方白等到超时
                self._reply(cmd, ok_result(node_state="error"))
                return RunResult.ERROR
            if name == CMD_ROBOT_RESET:
                self._reset_robot(cmd)
            elif cmd is not None:  # 未识别命令（等待就绪阶段不适用）统一回执，避免 submit 挂起
                self._reply(
                    cmd, CommandResult(status="rejected", error=f"{name} not applicable", code=ErrorCode.CONFLICT)
                )
            time.sleep(1)
        return None

    def _on_capture_meta(self, cmd):
        """处理采集元信息选项命令（capture meta list/add/edit/delete/delete-key）。

        会话运行期间（ACTIVE）命令由会话循环 poll，本方法让配置命令在任务态也可用——
        委托 ``command.config_commands.handle_capture_meta``（读写运行根目录下的
        ``config/capture.yml``），与节点
        主循环（非任务态）共用同一逻辑，保证「任何状态可用」。
        """
        return handle_capture_meta(cmd, self.capture_meta_store)

    def _record_exit(self, cmd) -> None:
        """记录退出命令（仅 submit 通道命令需节点补发回执），由节点任务结束后补发。"""
        if cmd is not None and getattr(cmd, "reply_to", None) is not None:
            self.exit_command = cmd

    def _reply(self, cmd, result) -> None:
        """统一回执：命令携带 reply_to（submit 通道）则回调结果。"""
        if cmd is not None and getattr(cmd, "reply_to", None) is not None:
            cmd.reply_to(result)

    def _execute_action(self, cmd) -> None:
        """robot execute：解析 action、layout 与 arms 后交由 adapter 校验并执行。

        参数缺失 / 非法 / 维度不符 → 回执 rejected（不崩溃）；成功 → 回执 ok（回显 action，3 位小数）。
        **下发前自查回执是否已过期**（``deadline_exceeded``）：调用方超时放弃后不再动真机。
        """
        if self._reject_expired_control(cmd, "action"):
            return
        try:
            action, layout, arms = parse_execute_params(cmd.params, source=cmd.meta.get(META_SOURCE, SOURCE_INTERNAL))
            self.adapter.execute(action, layout=layout, arms=arms)
        except ValueError as exc:
            self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
            return
        except Exception as exc:  # noqa: BLE001 SDK HTTP / 连接失败不得终止会话
            self._reply_upstream_error(cmd, "execute", exc)
            return
        effective_layout = self.adapter.DEFAULT_LAYOUT if layout is None else layout
        data = {"state": "ready", "action": round_floats(action), "layout": effective_layout}
        if arms is not None:
            data["arms"] = arms
        self._reply(cmd, ok_result(**data))

    def _set_teleop(self, cmd, state: str = "ready") -> None:
        """robot teleop：解析 enabled（+ 可选 mode）→ ``adapter.set_teleop``（遥操作 / 人工接管）。

        ``mode=delta`` = 人工接管（接管瞬间主 / 从位姿为锚点，只叠加主臂增量）；遥操作开启
        期间轮机侧会拒绝 ``rollout``（推理让位，见 `/v1/rollout` 契约）。
        参数缺失 / 非法 → 回执 rejected（不崩溃）；成功 → 回执 ok（回显 teleop 与模式）。
        """
        if self._reject_expired_control(cmd, "teleop"):
            return
        try:
            enabled = parse_bool(cmd.params.get("enabled"))
            mode = parse_teleop_mode(cmd.params.get("mode"))
            self.adapter.set_teleop(enabled, mode)
        except ValueError as exc:
            self._reply(cmd, CommandResult(status="rejected", error=str(exc), code=ErrorCode.INVALID_ARGUMENT))
            return
        except Exception as exc:  # noqa: BLE001 SDK HTTP / 连接失败不得终止会话或持续推理
            debug_print(self.name, f"teleop command failed: {exc}", "WARNING")
            self._reply(
                cmd,
                CommandResult(status="error", error=f"teleop command failed: {exc}", code=ErrorCode.UPSTREAM_ERROR),
            )
            return
        self._reply(cmd, ok_result(state=state, teleop=enabled, mode=mode if enabled else None))

    def _reset_robot(self, cmd, state: str = "ready") -> None:
        """robot reset：截止时间已过则丢弃，否则复位并回执。"""
        if self._reject_expired_control(cmd, "reset"):
            return
        try:
            self.adapter.reset()
        except Exception as exc:  # noqa: BLE001 SDK HTTP / 连接失败不得终止会话
            self._reply_upstream_error(cmd, "reset", exc)
            return
        self._reply(cmd, ok_result(state=state))

    def _reply_upstream_error(self, cmd, operation: str, exc: Exception) -> None:
        """把 adapter / SDK 异常转成统一回执，避免击穿 node 或会话循环。"""
        debug_print(self.name, f"{operation} failed: {exc}", "WARNING")
        self._reply(
            cmd,
            CommandResult(status="error", error=f"{operation} failed: {exc}", code=ErrorCode.UPSTREAM_ERROR),
        )

    def _reject_expired_control(self, cmd, operation: str) -> bool:
        """调用方已超时则拒绝迟到的机器人副作用；急停是 push 通道，不走此门。"""
        result = expired_command_result(cmd, operation)
        if result is None:
            return False
        self._reply(cmd, result)
        return True

    def run(self):
        """阻塞式会话执行（节点进入 ACTIVE 时调用），返回 RunResult。"""
        return RunResult.FINISHED
