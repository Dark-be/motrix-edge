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

"""EdgeNode / NodeLifecycle 单元测试 —— 状态机转移、急停安全停止、结果处理，无硬件可跑。"""

import threading
import time

import pytest

from motrix_edge.adapter import DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT
from motrix_edge.command import (
    CMD_INFER_CONFIG,
    CMD_INFER_CONFIG_SET,
    CMD_INFER_MODEL_SET,
    CMD_INFER_PROMPT,
    CMD_LEASE_REVOKE,
    CMD_NODE_RESET,
    CMD_ROBOT_ESTOP,
    CMD_ROBOT_EXECUTE,
    CMD_ROBOT_RESET,
    CMD_ROBOT_TELEOP,
    CMD_SESSION_RUN,
    META_REPLY_DEADLINE,
    META_SOURCE,
    SOURCE_HTTP,
    Command,
    CommandBus,
    CommandError,
    _coerce_policy_config_value,
    build_command_registry,
    deadline_exceeded,
    ok_result,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.node import EdgeNode, NodeLifecycle, NodeState
from motrix_edge.session.base import RunResult


class _FakeSession:
    def __init__(self):
        self.safe_stop_calls = 0
        self.session_finish_calls = 0

    def safe_stop(self):
        self.safe_stop_calls += 1

    def session_finish(self):
        self.session_finish_calls += 1


def test_lifecycle_valid_transitions():
    lc = NodeLifecycle(NodeState.IDLE)
    assert lc.transition(NodeState.READY) == NodeState.READY  # 探测到 adapter
    assert lc.transition(NodeState.ACTIVE) == NodeState.ACTIVE  # 选择会话
    assert lc.transition(NodeState.READY) == NodeState.READY  # 任务结束回 READY
    assert lc.transition(NodeState.ERROR) == NodeState.ERROR
    assert lc.transition(NodeState.IDLE) == NodeState.IDLE  # 恢复


def test_lifecycle_illegal_transition_idle_to_active_ignored():
    lc = NodeLifecycle(NodeState.IDLE)
    # IDLE（无 adapter）→ ACTIVE 非法：必须先探测到 adapter（READY）
    assert lc.transition(NodeState.ACTIVE) == NodeState.IDLE


def test_lifecycle_ignores_illegal_transition():
    lc = NodeLifecycle(NodeState.IDLE)
    assert lc.transition(NodeState.ERROR) == NodeState.ERROR
    # ERROR → ACTIVE 非法，被忽略并保持原状态
    assert lc.transition(NodeState.ACTIVE) == NodeState.ERROR


def test_lifecycle_init_is_initial_state():
    """INIT 是默认初始状态（NodeLifecycle 缺省 / EdgeNode 构造后）。"""
    lc = NodeLifecycle()
    assert lc.state == NodeState.INIT
    node = EdgeNode({}, command_source=lambda: None)
    assert node.state == NodeState.INIT


def test_lifecycle_init_to_idle_is_one_way():
    """INIT → IDLE 合法（初始化完成）；进入 IDLE 后不再回 INIT（ERROR 恢复也回 IDLE）。"""
    lc = NodeLifecycle(NodeState.INIT)
    assert lc.transition(NodeState.IDLE) == NodeState.IDLE
    assert lc.transition(NodeState.INIT) == NodeState.IDLE  # 已离开 INIT，不可回
    assert lc.transition(NodeState.READY) == NodeState.READY
    assert lc.transition(NodeState.ERROR) == NodeState.ERROR
    assert lc.transition(NodeState.IDLE) == NodeState.IDLE  # 恢复回 IDLE，而非 INIT


def test_lifecycle_init_only_allows_idle():
    """INIT 下除 IDLE 外的转移（READY / ACTIVE / ERROR）非法，被忽略。"""
    lc = NodeLifecycle(NodeState.INIT)
    assert lc.transition(NodeState.READY) == NodeState.INIT
    assert lc.transition(NodeState.ACTIVE) == NodeState.INIT
    assert lc.transition(NodeState.ERROR) == NodeState.INIT


def test_initialize_enters_idle_and_is_idempotent():
    """initialize()：INIT → IDLE；重复调用（已离开 INIT）为 no-op。"""
    node = EdgeNode({}, command_source=lambda: None)
    assert node.state == NodeState.INIT
    assert node.initialize() == NodeState.IDLE
    assert node.state == NodeState.IDLE
    assert node.initialize() == NodeState.IDLE  # 幂等：不再回 INIT


def test_dispatch_replies_rejected_for_not_applicable_command():
    """READY 下不适用命令（如 node reset）→ 兜底回执 rejected，避免 submit 挂起。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node.lifecycle.transition(NodeState.READY)
    replies = []
    node._dispatch(Command(CMD_NODE_RESET, reply_to=replies.append))
    assert len(replies) == 1
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.CONFLICT
    assert "not applicable" in replies[0].error
    assert node.state == NodeState.READY  # 状态不受影响


def test_estop_calls_safe_stop_and_enters_error():
    """急停：safe_stop 在进入 ERROR 之前被调用（状态标签不能替代停机动作）。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE（急停在 IDLE 下生效）
    stop_states = []

    class _Rec(_FakeSession):
        def safe_stop(self):
            stop_states.append(node.state)  # 记录调用时的节点状态
            super().safe_stop()

    node.session = _Rec()
    node._dispatch(Command(CMD_ROBOT_ESTOP))
    assert node.session.safe_stop_calls == 1
    assert stop_states == [NodeState.IDLE]  # safe_stop 先于状态切换
    assert node.state == NodeState.ERROR


def test_handle_result_error_calls_safe_stop_before_state_switch():
    """任务返回 ERROR：safe_stop 在切 ERROR 前调用（状态标签不能替代停机动作）。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    stop_states = []

    class _Rec(_FakeSession):
        def safe_stop(self):
            stop_states.append(node.state)
            super().safe_stop()

    node.session = _Rec()
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)
    node._handle_result(RunResult.ERROR)
    assert node.session.safe_stop_calls == 1
    assert stop_states == [NodeState.ACTIVE]  # 调用时仍 ACTIVE（未切 ERROR）
    assert node.state == NodeState.ERROR


def test_estop_uses_critical_bypass_while_task_runs():
    """ACTIVE 期间急停走**总线旁路**即时生效：会话侧拿不到它，node 主循环即时处理。

    任务运行期间主循环不 poll 普通命令（由会话消费）；若急停也走普通队列，一条分钟级长操作
    （如推理预热加载模型）会把急停一起挡在队列里。这里验证分流（旁路独占）+ 处理结果。
    """
    bus = CommandBus()
    node = EdgeNode({}, command_source=bus)
    node.initialize()  # INIT → IDLE
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)

    stopped = []

    class _StopSession(_FakeSession):
        def stop(self):
            stopped.append(1)

    node.session = _StopSession()
    node._task_thread = threading.Thread(target=lambda: None, daemon=True)
    node._task_thread.start()
    node._task_thread.join()  # 线程已结束但标记仍在 → 等价于「任务线程运行中」

    bus.push(Command(CMD_ROBOT_ESTOP))  # HTTP / 键盘急停同款：push
    assert bus() is None  # 会话（普通队列）拿不到急停 → 不会被长操作挡住
    critical = node._poll_critical()
    assert critical is not None and critical.name == CMD_ROBOT_ESTOP
    node._dispatch(critical)
    assert node.state == NodeState.ERROR  # 即时生效（不等任务结束）
    assert stopped == [1]  # 会话被请求停止（预热取消挂在这里）
    assert node._task_thread is None


def test_enter_error_stops_task_thread_and_node_reset_recovers():
    """失联进入 ERROR：终止任务线程（会话 stop + 清线程标记），node reset 可达 _on_error 恢复。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node.adapter = _FakeExecAdapter()
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)

    stopped = []

    class _StopSession(_FakeSession):
        def stop(self):
            stopped.append(1)

    node.session = _StopSession()
    # 模拟任务线程（会话循环）仍在运行：失联 ERROR 由 node 主循环触发时会话线程还活着
    node._task_thread = threading.Thread(target=lambda: None, daemon=True)
    node._task_thread.start()
    node._task_thread.join()  # 线程已结束（避免 join 阻塞）；标记仍非 None

    node._enter_error("robot process unreachable")
    assert stopped == [1]  # 会话被请求停止
    assert node._task_thread is None  # 线程标记已清 → node 主循环恢复 poll 命令
    assert node.state == NodeState.ERROR

    # node reset 现在可达 _on_error：恢复 → IDLE
    replies = []
    node._dispatch(Command(CMD_NODE_RESET, reply_to=replies.append))
    assert replies[0].status == "ok"
    assert node.state == NodeState.IDLE


def _start_task_direct(node):
    """直接启动任务线程（模拟 _start_session 启动后的任务执行，供异常路径测试）。"""
    node._task_result = None
    node._task_thread = threading.Thread(target=node._task_entry, name="session-run", daemon=True)
    node._task_thread.start()


def test_run_session_exception_still_safe_stops():
    """会话 run() 抛异常：节点兜底调用 safe_stop（异常路径仍停机）再进入 ERROR。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE

    class _Boom(_FakeSession):
        def run(self):
            raise RuntimeError("boom")

    node.session = _Boom()
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)
    _start_task_direct(node)
    thread = node._task_thread
    if thread is not None:
        thread.join(timeout=2.0)
    node._finish_task_thread()  # 线程结束 → _handle_result(ERROR) → safe_stop + ERROR
    assert node.session.safe_stop_calls == 1  # 异常路径仍调用 safe_stop
    assert node.state == NodeState.ERROR


def test_handle_result_finished_releases_session_and_goes_ready():
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    session = _FakeSession()
    node.session = session
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)
    node._handle_result(RunResult.FINISHED)
    assert session.session_finish_calls == 1
    assert node.state == NodeState.READY  # 任务结束回 READY（adapter 保留）


def test_handle_result_interrupted_releases_session_and_goes_ready():
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    session = _FakeSession()
    node.session = session
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)
    node._handle_result(RunResult.INTERRUPTED)
    assert session.session_finish_calls == 1
    assert node.state == NodeState.READY


def test_enter_error_without_session_no_crash():
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node._enter_error("boom")  # 无会话 → safe_stop no-op，不抛错
    assert node.state == NodeState.ERROR


# ---------------------------------------------------------------------------
# 会话启动：复用节点当前绑定的单一 adapter
# ---------------------------------------------------------------------------


class _FakeRunSession:
    name = "FakeSession"

    def __init__(self):
        self._stop = threading.Event()

    def session_start(self):
        pass

    def run(self):
        self._stop.wait(timeout=1.0)
        return RunResult.FINISHED

    def stop(self):
        self._stop.set()


def _patch_get_session(monkeypatch, captured):
    from motrix_edge import node as node_mod

    def fake_get_session(
        base_cfg,
        session_type=None,
        command_source=None,
        frame_manager=None,
        adapter=None,
        policy_type=None,
        capture_meta_store=None,
    ):
        captured["session_type"] = session_type
        captured["adapter"] = adapter
        captured["policy_type"] = policy_type
        captured["capture_meta_store"] = capture_meta_store
        return _FakeRunSession()

    monkeypatch.setattr(node_mod, "get_session", fake_get_session)


def test_start_session_reuses_node_adapter(monkeypatch):
    """READY 下 session run <type>：复用节点 active adapter（注入 get_session）+ 启动任务一步完成。"""
    captured = {}
    _patch_get_session(monkeypatch, captured)
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node.adapter = _FakeAdapter(available=True)  # 模拟 READY 已绑定
    node.lifecycle.transition(NodeState.READY)
    result = node._start_session("capture")
    assert result.status == "ok"
    assert captured["session_type"] == "capture"
    assert captured["adapter"] is node.adapter  # 复用节点 adapter
    assert captured["capture_meta_store"] is node.capture_meta_store  # 单实例：会话不另建 store
    assert node.state == NodeState.ACTIVE
    assert node._task_thread is not None and node._task_thread.is_alive()  # 任务已启动
    node.session.stop()
    node._join_task_thread()


def test_session_run_infer_defaults_policy_type_from_config(monkeypatch):
    """READY 下 session run infer 不带 policy_type：缺省用配置 policy.type（不再 400）。

    回归 review：HTTP /v1/infers 不带 policy_type 时契约「缺省用配置」，真实节点此前因
    ``_on_ready`` 强制要求 policy_type 而 400（FakeNode 未校验掩盖了分歧）。
    """
    captured = {}
    _patch_get_session(monkeypatch, captured)
    node = EdgeNode({"policy": {"type": "openpi"}}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node.adapter = _FakeAdapter(available=True)  # 模拟 READY 已绑定
    node.lifecycle.transition(NodeState.READY)
    replies = []
    node._dispatch(Command(CMD_SESSION_RUN, params={"session": "infer"}, reply_to=replies.append))
    assert replies[-1].status == "ok"
    assert captured["policy_type"] == "openpi"  # 缺省解析为配置 policy.type
    assert node.state == NodeState.ACTIVE
    node.session.stop()
    node._join_task_thread()


def test_session_run_infer_rejects_unregistered_policy_type(monkeypatch):
    """READY 下 session run infer 携带未注册 policy_type：拒绝（400），不启动会话。"""
    captured = {}
    _patch_get_session(monkeypatch, captured)
    node = EdgeNode({"policy": {"type": "openpi"}}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node.adapter = _FakeAdapter(available=True)  # 模拟 READY 已绑定
    node.lifecycle.transition(NodeState.READY)
    replies = []
    node._dispatch(
        Command(
            CMD_SESSION_RUN,
            params={"session": "infer", "policy_type": "nonexistent"},
            reply_to=replies.append,
        )
    )
    result = replies[-1]
    assert result.status == "rejected"
    assert result.code == ErrorCode.INVALID_ARGUMENT
    assert captured.get("session_type") is None  # 被拒前短路，未启动会话
    assert node.state == NodeState.READY  # 状态不受影响


# ---------------------------------------------------------------------------
# adapter 探测绑定（IDLE → READY）与失联（READY/ACTIVE → ERROR）
# ---------------------------------------------------------------------------


class _FakeAdapter:
    """模拟已 discover 的 adapter：health 反映失联。"""

    def __init__(self, available=True, alive=True):
        self._available = available
        self.alive = alive
        self.release_calls = 0
        self.name = "Fake"
        self.id = "fake"
        self.type = "fake"

    def release(self):
        self.release_calls += 1

    def health(self):
        from motrix_edge.adapter import HealthStatus

        return HealthStatus(ok=self.alive)


def _patch_discover_adapter(monkeypatch, adapter):
    """patch discover_adapter：discover + 实例化一步完成，返回 adapter 或 None。"""

    def fake_discover(host=DEFAULT_DISCOVER_HOST, port=DEFAULT_DISCOVER_PORT, required_capability=None):
        if not adapter._available:
            return None
        return adapter

    monkeypatch.setattr("motrix_edge.adapter.discover_adapter", fake_discover)


def test_probe_binds_adapter_and_enters_ready(monkeypatch):
    """IDLE 下探测到可用 adapter → 实例化并连接（discover）→ READY。"""
    adapter = _FakeAdapter(available=True)
    _patch_discover_adapter(monkeypatch, adapter)
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0)
    node.initialize()  # INIT → IDLE
    node._tick()  # IDLE 下探测
    assert node.adapter is adapter
    assert node.state == NodeState.READY


def test_probe_failure_retries_without_error(monkeypatch):
    """探测失败（机器人进程未上线）→ 持续重试等待，不进 ERROR。"""
    adapter = _FakeAdapter(available=False)
    _patch_discover_adapter(monkeypatch, adapter)
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0)
    node.initialize()  # INIT → IDLE
    node._tick()
    assert node.state == NodeState.IDLE
    assert node.adapter is None


def test_check_adapter_alive_detects_unreachable(monkeypatch):
    """READY 下 adapter 心跳失联 → ERROR。"""
    adapter = _FakeAdapter(available=True)
    _patch_discover_adapter(monkeypatch, adapter)
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0, alive_check_interval=0.0)
    node.initialize()  # INIT → IDLE
    node._tick()  # 绑定 → READY
    assert node.state == NodeState.READY
    adapter.alive = False
    node._tick()  # 失联检查 → ERROR
    assert node.state == NodeState.ERROR


# ---------------------------------------------------------------------------
# robot execute（直接下发 raw action）
# ---------------------------------------------------------------------------


class _FakeExecAdapter:
    """记录 execute / teleop 的 adapter 桩（robot execute / robot teleop 命令处理器用）。"""

    DEFAULT_LAYOUT = "joint+gripper"

    def __init__(self):
        self.executed = []
        self.execute_layouts: list[str | None] = []
        self.execute_arms: list[list[str] | None] = []
        self.reset_calls = 0
        self.teleop_calls: list[tuple[bool, str | None]] = []
        self.reset_error: Exception | None = None
        self.execute_error: Exception | None = None
        self.teleop_error: Exception | None = None

    def reset(self):
        if self.reset_error is not None:
            raise self.reset_error
        self.reset_calls += 1

    def execute_actions(self, actions, **options):
        self.executed.append((actions, options))

    def execute(self, action, *, layout=None, arms=None):
        if self.execute_error is not None:
            raise self.execute_error
        self.executed.append(action)
        self.execute_layouts.append(layout)
        self.execute_arms.append(arms)

    def set_teleop(
        self,
        enabled: bool,
        mode: str | None = None,
        *,
        follow_space: str | None = None,
        follow_axes: list[str] | None = None,
    ):
        del follow_space, follow_axes
        if self.teleop_error is not None:
            raise self.teleop_error
        self.teleop_calls.append((bool(enabled), mode))


def _ready_node_with_exec_adapter():
    """构造 READY 且已绑定 adapter 的节点。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    adapter = _FakeExecAdapter()
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    return node, adapter


def test_robot_execute_in_ready_calls_adapter():
    """READY 下 robot execute：省略 layout 时沿用 adapter 的缺省布局。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "0,0,0,0,0,0,0"}, reply_to=replies.append))
    assert adapter.executed == [[0.0] * 7]
    assert adapter.execute_layouts == [None]
    assert len(replies) == 1
    assert replies[0].status == "ok"
    assert replies[0].data["action"] == [0.0] * 7
    assert replies[0].data["layout"] == "joint+gripper"
    assert node.state == NodeState.READY


def test_robot_execute_group_uses_adapter_group_path():
    node, adapter = _ready_node_with_exec_adapter()
    actions = [{"executor": "arm/arm", "layout": "joint", "values": [0.0] * 6}]
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"actions": actions}, reply_to=replies.append))
    assert replies[0].status == "ok"
    assert adapter.executed == [(actions, {})]


@pytest.mark.parametrize("extra", [{"action": [0]}, {"arms": ["arm"]}, {"layout": "joint"}, {"qpos": [0]}])
def test_robot_execute_group_rejects_mixed_contract(extra):
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(
        Command(
            CMD_ROBOT_EXECUTE,
            params={"actions": [{"executor": "base", "layout": "twist", "values": [0, 0, 0]}], **extra},
            reply_to=replies.append,
        )
    )
    assert replies[0].status == "rejected"
    assert adapter.executed == []


def test_base_command_expiry_and_active_session_gate():
    from motrix_edge.command.execution import execute_action

    adapter = _FakeExecAdapter()
    actions = [{"executor": "base", "layout": "twist", "values": [0.05, 0, 0]}]
    for expiry in [None, time.time() - 1, time.time() + 10, float("nan")]:
        with pytest.raises(ValueError):
            execute_action(adapter, {"actions": actions, "expires_at": expiry}, source=SOURCE_HTTP)
    with pytest.raises(ValueError):
        execute_action(
            adapter, {"actions": actions, "expires_at": time.time() + 0.2}, source=SOURCE_HTTP, allow_base=False
        )
    actions[0]["values"] = [0, 0, 0]
    execute_action(adapter, {"actions": actions, "expires_at": time.time() + 0.2}, source=SOURCE_HTTP, allow_base=False)
    assert len(adapter.executed) == 1


def test_robot_execute_forwards_layout_and_selected_arms():
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(
        Command(
            CMD_ROBOT_EXECUTE,
            params={"action": "0,0,0,0,0,0,1", "layout": "joint+gripper", "arms": ["right"]},
            reply_to=replies.append,
        )
    )
    assert adapter.execute_layouts == ["joint+gripper"]
    assert adapter.execute_arms == [["right"]]
    assert replies[0].status == "ok"
    assert replies[0].data["arms"] == ["right"]


def test_robot_execute_rounds_receipt_without_rounding_dispatched_action():
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "0.123456,0.00049"}, reply_to=replies.append))
    assert adapter.executed == [[0.123456, 0.00049]]
    assert replies[0].data["action"] == [0.123, 0.0]


def test_robot_execute_accepts_cli_arms_and_delegates_layout_support():
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(
        Command(
            CMD_ROBOT_EXECUTE,
            params={"action": "0,0,0", "layout": "future_segment", "arms": "left,right"},
            reply_to=replies.append,
        )
    )
    assert adapter.execute_layouts == ["future_segment"]
    assert adapter.execute_arms == [["left", "right"]]


@pytest.mark.parametrize(
    ("params", "message"),
    [
        ({"qpos": "0,0,0"}, "renamed to action"),
        ({"action_space": "pose"}, "renamed to layout"),
        ({"action": ";，|"}, "nonempty action"),
        ({"action": [[0.0, 0.0, 0.0]], "layout": "joint"}, "flat list"),
        ({"action": [10**400], "layout": "joint"}, "finite numbers"),
        ({"action": "0,0,0", "layout": None}, "expect a string"),
        ({"action": "0,0,0", "layout": "joint++gripper"}, "invalid layout"),
        ({"action": "0,0,0", "arms": None}, "nonempty"),
        ({"action": "0,0,0", "arms": ""}, "nonempty"),
        ({"action": "0,0,0", "arms": ["right", "right"]}, "unique names"),
    ],
)
def test_robot_execute_rejects_legacy_or_malformed_scoped_params(params, message):
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params=params, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert message in replies[0].error
    assert adapter.executed == []


@pytest.mark.parametrize(
    ("params", "message"),
    [
        ({"action": "1,2", "layout": "joint"}, "HTTP action"),
        ({"action": [1, 2], "layout": "joint", "arms": "right"}, "HTTP arms"),
    ],
)
def test_robot_execute_rejects_cli_text_shapes_from_http(params, message):
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(
        Command(
            CMD_ROBOT_EXECUTE,
            params=params,
            meta={META_SOURCE: SOURCE_HTTP},
            reply_to=replies.append,
        )
    )
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert message in replies[0].error
    assert adapter.executed == []


def test_robot_execute_maps_adapter_layout_rejection_to_invalid_argument():
    node, adapter = _ready_node_with_exec_adapter()
    adapter.execute_error = ValueError("invalid layout 'cartesian'")
    replies = []
    node._dispatch(
        Command(
            CMD_ROBOT_EXECUTE,
            params={"action": "0,0,0", "layout": "cartesian"},
            reply_to=replies.append,
        )
    )
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert adapter.executed == []


@pytest.mark.parametrize("name", [CMD_ROBOT_RESET, CMD_ROBOT_EXECUTE])
def test_adapter_http_errors_return_upstream_error_without_stopping_node(name):
    """SDK 拒绝 reset / execute 时返回 upstream_error，节点主循环语义保持 READY。"""
    node, adapter = _ready_node_with_exec_adapter()
    if name == CMD_ROBOT_RESET:
        adapter.reset_error = RuntimeError("HTTP 500")
        params = {}
    else:
        adapter.execute_error = RuntimeError("HTTP 500")
        params = {"action": "0,0,0,0,0,0"}
    replies = []

    node._dispatch(Command(name, params=params, reply_to=replies.append))

    assert replies[0].status == "error"
    assert replies[0].code == ErrorCode.UPSTREAM_ERROR
    assert "HTTP 500" in replies[0].error
    assert node.state == NodeState.READY


def test_robot_execute_supports_brackets_and_spaces():
    """robot execute：兼容方括号 / 空白分隔的 action 参数。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "[1, 2, 3]"}, reply_to=replies.append))
    assert adapter.executed == [[1.0, 2.0, 3.0]]
    assert replies[0].status == "ok"


def test_robot_execute_supports_fullwidth_commas():
    """robot execute：兼容全角逗号 / 分号分隔的 action（中文输入法粘贴）。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "1，1，1，1，1，1，1"}, reply_to=replies.append))
    assert adapter.executed == [[1.0] * 7]
    assert replies[0].status == "ok"


@pytest.mark.parametrize(
    ("name", "params"),
    [
        (CMD_ROBOT_RESET, {}),
        (CMD_ROBOT_EXECUTE, {"action": "1,2,3"}),
        (CMD_ROBOT_TELEOP, {"enabled": "true", "mode": "delta"}),
    ],
)
def test_expired_adapter_commands_do_not_change_robot(name, params):
    """submit 已超时的 reset / execute / teleop 到达 READY 后必须丢弃，不产生真机副作用。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    cmd = Command(
        name,
        params=params,
        meta={META_REPLY_DEADLINE: time.monotonic() - 1},
        reply_to=replies.append,
    )

    node._dispatch(cmd)

    assert adapter.reset_calls == 0
    assert adapter.executed == []
    assert adapter.teleop_calls == []
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.TIMEOUT


def test_robot_execute_supports_semicolon_separated_action():
    """robot execute：兼容分号分隔的 action。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "1;2;3"}, reply_to=replies.append))
    assert adapter.executed[-1] == [1.0, 2.0, 3.0]
    assert replies[0].status == "ok"


def test_robot_execute_rejects_invalid_action():
    """READY 下 robot execute：action 缺失 / 非法 → rejected。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={}, reply_to=replies.append))
    assert len(replies) == 1
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert adapter.executed == []

    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "a,b,c"}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert adapter.executed == []


def test_robot_execute_rejected_when_adapter_dim_mismatch():
    """robot execute：adapter.execute 维度校验失败 → 回执 rejected（异常不外泄）。"""

    class _DimAdapter(_FakeExecAdapter):
        def execute(self, action, *, layout=None, arms=None):
            if len(action) != 14:
                raise ValueError(f"execute action dim {len(action)} != action_dim 14")
            self.executed.append(action)

    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    node.adapter = _DimAdapter()
    node.lifecycle.transition(NodeState.READY)
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "0,0,0,0,0,0,0"}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert "execute action dim" in replies[0].error
    assert node.state == NodeState.READY


def test_robot_execute_not_applicable_in_idle():
    """IDLE（无 adapter）下 robot execute → 兜底回执 rejected。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE（未绑定 adapter）
    replies = []
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "0,0,0,0,0,0,0"}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.CONFLICT


def test_adapter_commands_share_behavior_in_active_state():
    """ACTIVE 与 READY 复用同一 adapter 命令处理器，reset/execute/teleop 行为一致。"""
    node, adapter = _ready_node_with_exec_adapter()
    node.lifecycle.transition(NodeState.ACTIVE)
    replies = []

    node._dispatch(Command(CMD_ROBOT_RESET, reply_to=replies.append))
    node._dispatch(Command(CMD_ROBOT_EXECUTE, params={"action": "1,2,3"}, reply_to=replies.append))
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "true"}, reply_to=replies.append))

    assert node.state == NodeState.ACTIVE
    assert adapter.reset_calls == 1
    assert adapter.executed == [[1.0, 2.0, 3.0]]
    assert adapter.teleop_calls == [(True, None)]
    assert [reply.status for reply in replies] == ["ok", "ok", "ok"]


# ---------------------------------------------------------------------------
# robot teleop（遥操作 / 人工接管，true|false + 可选 mode）
# ---------------------------------------------------------------------------


def test_robot_teleop_in_ready_calls_adapter():
    """READY 下 robot teleop：解析 true/false 参数 → adapter.set_teleop，回执 ok。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "true"}, reply_to=replies.append))
    assert adapter.teleop_calls == [(True, None)]
    assert replies[0].status == "ok"
    assert replies[0].data["teleop"] is True
    assert replies[0].data["mode"] is None  # 未指定模式：进程侧缺省 absolute
    assert node.state == NodeState.READY

    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "false"}, reply_to=replies.append))
    assert adapter.teleop_calls == [(True, None), (False, None)]
    assert replies[0].status == "ok"
    assert replies[0].data["teleop"] is False


def test_robot_teleop_passes_mode():
    """robot teleop true delta：人工接管（增量）模式随遥操作一起下发，回执回显 mode。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "true", "mode": "delta"}, reply_to=replies.append))
    assert adapter.teleop_calls == [(True, "delta")]
    assert replies[0].status == "ok"
    assert replies[0].data["mode"] == "delta"


def test_robot_teleop_disable_omits_ignored_mode_from_reply():
    """关闭遥操作时 mode 不生效，回执应与 health 状态一致为 None。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "false", "mode": "delta"}, reply_to=replies.append))

    assert adapter.teleop_calls == [(False, "delta")]
    assert replies[0].status == "ok"
    assert replies[0].data == {
        "node_state": NodeState.READY,
        "teleop": False,
        "mode": None,
        "follow_space": None,
        "follow_axes": None,
    }


def test_robot_teleop_drops_expired_submit_before_sdk_side_effect():
    """submit 已超时时不得迟到切换真机遥操状态。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    cmd = Command(
        CMD_ROBOT_TELEOP,
        params={"enabled": "true", "mode": "delta"},
        meta={META_REPLY_DEADLINE: time.monotonic() - 1.0},
        reply_to=replies.append,
    )

    node._dispatch(cmd)

    assert adapter.teleop_calls == []
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.TIMEOUT


def test_robot_teleop_rejects_invalid_mode():
    """robot teleop：mode 非法 → rejected（不调用 adapter）。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "true", "mode": "fast"}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert "invalid teleop mode" in replies[0].error
    assert adapter.teleop_calls == []


def test_robot_teleop_rejects_invalid_enabled():
    """robot teleop：enabled 缺失 / 非法 → rejected（不调用 adapter）。"""
    node, adapter = _ready_node_with_exec_adapter()
    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "maybe"}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert "invalid boolean" in replies[0].error
    assert adapter.teleop_calls == []

    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert adapter.teleop_calls == []


def test_robot_teleop_sdk_error_replies_without_crashing_node():
    """SDK 503 / 连接失败转为 502 回执，READY node 继续运行。"""
    node, adapter = _ready_node_with_exec_adapter()
    adapter.teleop_error = OSError("robot sdk unavailable")
    replies = []

    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "true"}, reply_to=replies.append))

    assert replies[0].status == "error"
    assert replies[0].code == ErrorCode.UPSTREAM_ERROR
    assert "robot sdk unavailable" in replies[0].error
    assert node.state == NodeState.READY


def test_robot_teleop_not_applicable_in_idle():
    """IDLE（无 adapter）下 robot teleop → 兜底回执 rejected。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE（未绑定 adapter）
    replies = []
    node._dispatch(Command(CMD_ROBOT_TELEOP, params={"enabled": "true"}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.CONFLICT


def test_recover_releases_adapter_and_goes_idle(monkeypatch):
    """ERROR 恢复（rr）→ IDLE：释放 adapter 重新探测。"""
    adapter = _FakeAdapter(available=True)
    _patch_discover_adapter(monkeypatch, adapter)
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0)
    node.initialize()  # INIT → IDLE
    node._tick()
    assert node.state == NodeState.READY
    node._enter_error("boom")
    node._recover()
    assert node.adapter is None
    assert adapter.release_calls == 1
    assert node.state == NodeState.IDLE


def test_init_tick_does_not_probe(monkeypatch):
    """INIT 下 _tick 不探测（初始化未完成前不绑定 adapter）；initialize() 后才探测。"""
    adapter = _FakeAdapter(available=True)
    _patch_discover_adapter(monkeypatch, adapter)
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0)
    node._tick()  # INIT：不探测
    assert node.state == NodeState.INIT
    assert node.adapter is None
    node.initialize()  # → IDLE
    node._tick()  # IDLE：探测绑定 → READY
    assert node.state == NodeState.READY
    assert node.adapter is adapter


def test_tick_refreshes_capture_status_cache():
    """READY / ACTIVE 下 _tick 周期刷新采集状态缓存（运行位 + 采集员 / 任务名等元信息）。

    回归：曾经只在「ACTIVE + capture」刷新，进会话前完全看不到进程是否在采集。
    """
    from motrix_edge.adapter.base import CaptureStatus

    class _StatusAdapter(_FakeAdapter):
        def __init__(self):
            super().__init__(available=True)
            self.status = CaptureStatus(running=True, meta={"operator": "张三", "task_name": "巡检"})

        def capture_status(self):
            return self.status

    adapter = _StatusAdapter()
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0, capture_status_interval=0.0)
    node.initialize()  # INIT → IDLE
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    node._tick()  # READY：不依赖采集会话也刷新采集状态缓存
    assert node.capture_status is adapter.status


def test_tick_observes_into_frame_manager_when_ready():
    """READY（无会话）下 _tick 持续观测：adapter.observe() → frame_manager（观测无需进入会话）。"""

    class _ObsAdapter(_FakeAdapter):
        def observe(self):
            return {"observations/qpos": [1.0, 2.0, 3.0]}

    adapter = _ObsAdapter()
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0, observe_interval=0.0)
    node.initialize()  # INIT → IDLE
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    node._tick()  # READY：持续观测写入 frame_manager
    latest = node.frame_manager.latest() or {}
    assert list(latest.get("observations/qpos", [])) == [1.0, 2.0, 3.0]


def test_tick_observes_during_capture_session():
    """采集会话（ACTIVE + capture）内也由节点持续观测（会话不再写 frame_manager）。"""

    class _ObsAdapter(_FakeAdapter):
        def observe(self):
            return {"observations/qpos": [9.0]}

    adapter = _ObsAdapter()
    node = EdgeNode({}, command_source=lambda: None, probe_interval=0.0, observe_interval=0.0)
    node.initialize()  # INIT → IDLE
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)
    node.session_type = "capture"
    node._tick()  # ACTIVE + capture：节点持续观测（显示观测统一归节点）
    latest = node.frame_manager.latest() or {}
    assert list(latest.get("observations/qpos", [])) == [9.0]


# ---------------------------------------------------------------------------
# 推理端点（host / port）—— **普通 policy config 项**：配置级命令，任何状态可用
# （端点 = 普通策略配置项，无专用命令）
# ---------------------------------------------------------------------------


def _endpoint_node():
    """构造带 policy 段的节点（IDLE，无需 adapter）。"""
    node = EdgeNode({"policy": {"host": "0.0.0.0", "port": 8765}}, command_source=lambda: None)
    node.initialize()  # INIT → IDLE
    return node


def test_command_bus_submit_marks_deadline_and_drops_late_reply():
    """``submit`` 的提交语义：写入 ``reply_deadline`` + 迟到回执**丢弃**（不阻塞会话线程）。

    真机安全靠前者：动作类处理器（``infer rollout`` / ``robot execute``）在下发前用
    ``deadline_exceeded`` 自查，调用方已放弃就不动真机。后者防「超时 + 回执」把会话线程卡在
    ``Queue.put`` 上（历史写法是阻塞 put）。
    """
    bus = CommandBus()
    timed_out = Command(CMD_NODE_RESET)
    with pytest.raises(CommandError) as exc:
        bus.submit(timed_out, timeout=0.05)  # 无消费方 → 超时
    assert exc.value.code == ErrorCode.TIMEOUT
    assert META_REPLY_DEADLINE in timed_out.meta  # 提交时已写入截止时刻
    assert deadline_exceeded(timed_out)  # 超时后自查为真（处理器据此丢弃动作）
    # 超时后 sink 已关闭：迟到与重复回执均直接丢弃、不阻塞。
    timed_out.reply_to(ok_result())
    timed_out.reply_to(ok_result())
    # 未到期的 deadline / 无 deadline（push 或手工构造）→ 不门控，保持既有语义
    assert not deadline_exceeded(Command(CMD_NODE_RESET, meta={META_REPLY_DEADLINE: time.monotonic() + 5}))
    assert not deadline_exceeded(Command(CMD_NODE_RESET))


def test_session_run_infer_parses_cli_json_config(monkeypatch):
    """CLI 的 config=<json> 文本须先解析为对象，再按策略 schema 应用。"""
    node, _adapter = _ready_node_with_exec_adapter()
    captured = {}

    def fake_start(session_type, policy_type=None):
        captured.update(session_type=session_type, policy_type=policy_type)
        return ok_result()

    monkeypatch.setattr(node, "_start_session", fake_start)
    replies = []
    node._dispatch(
        Command(
            CMD_SESSION_RUN,
            params={"session": "infer", "config": '{"host":"10.0.0.8","port":9000}'},
            reply_to=replies.append,
        )
    )

    assert replies[0].status == "ok"
    assert captured == {"session_type": "infer", "policy_type": "openpi"}
    assert node.base_cfg["policy"]["host"] == "10.0.0.8"
    assert node.base_cfg["policy"]["port"] == 9000


def test_infer_config_reports_endpoint_values():
    """infer config：端点作为公共配置项上报（group=endpoint，含当前值）。"""
    node = _endpoint_node()
    replies = []
    node._dispatch(Command(CMD_INFER_CONFIG, reply_to=replies.append))
    assert replies[0].status == "ok"
    snapshot = replies[0].data["policy_config"]
    values = snapshot["values"]
    assert values["host"] == "0.0.0.0"
    assert values["port"] == 8765
    assert [item["key"] for item in snapshot["items"]][:2] == ["host", "port"]
    assert [item["group"] for item in snapshot["items"][:2]] == ["endpoint", "endpoint"]


def test_infer_config_set_updates_endpoint():
    """infer config set <json>：端点写内存态 policy 段（与 prompt / 模型路径同一通道）。"""
    node = _endpoint_node()
    replies = []
    params = {"json": '{"host": "192.168.1.10", "port": 9000}'}
    node._dispatch(Command(CMD_INFER_CONFIG_SET, params=params, reply_to=replies.append))
    assert replies[0].status == "ok"
    assert replies[0].data["written"] == {"host": "192.168.1.10", "port": 9000}
    assert node.base_cfg["policy"]["host"] == "192.168.1.10"
    assert node.base_cfg["policy"]["port"] == 9000


def test_infer_config_set_rejects_invalid_endpoint():
    """端点非法值走同一套 schema 校验：端口越界 / 非整数（bool 与带小数浮点也拒）→ 400，配置不变。"""
    node = _endpoint_node()
    for bad in ('{"port": 0}', '{"port": 65536}', '{"port": "abc"}', '{"port": true}', '{"port": 9000.7}'):
        replies = []
        node._dispatch(Command(CMD_INFER_CONFIG_SET, params={"json": bad}, reply_to=replies.append))
        assert replies[0].status == "rejected", f"{bad} should be rejected"
        assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert node.base_cfg["policy"]["port"] == 8765  # 配置未被污染
    assert node.base_cfg["policy"]["host"] == "0.0.0.0"
    # 一批里先合法后非法 → 整批拒绝（全量校验通过才写，host 的清除也不落地）
    replies = []
    payload = '{"host": null, "port": 0}'
    node._dispatch(Command(CMD_INFER_CONFIG_SET, params={"json": payload}, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert node.base_cfg["policy"]["host"] == "0.0.0.0"


@pytest.mark.parametrize("kind", ["int", "float"])
@pytest.mark.parametrize("raw", [True, False])
def test_numeric_policy_config_rejects_bool(kind, raw):
    """bool 是 int 子类，但数值配置不得静默将 true/false 当成 1/0。"""
    with pytest.raises(ValueError, match="must be"):
        _coerce_policy_config_value("numeric", {"type": kind}, raw)


@pytest.mark.parametrize("raw", [float("nan"), float("inf"), float("-inf"), "nan", "inf"])
def test_float_policy_config_rejects_non_finite_values(raw):
    """NaN 会绕过 min/max 比较，浮点配置只接受有限值。"""
    with pytest.raises(ValueError, match="finite number"):
        _coerce_policy_config_value("timeout", {"type": "float", "min": 0.0, "max": 10.0}, raw)


def test_float_policy_config_accepts_finite_numeric_values():
    item = {"type": "float", "min": 0.0, "max": 10.0}
    assert _coerce_policy_config_value("timeout", item, 1) == 1.0
    assert _coerce_policy_config_value("timeout", item, "1.25") == 1.25


def test_lease_revoke_command_revokes_current():
    """lease revoke：撤销 Edge 当前租约（清理幽灵租约），回执 lease_id / state。"""
    from datetime import datetime, timedelta, timezone

    from motrix_edge.lease import Lease, LeaseManager, LeaseState

    leases = LeaseManager()
    leases.install(
        Lease(
            lease_id="ls_ghost",
            edge_id="edge-test",
            holder_subject_id="ghost-operator",
            purpose="capture",
            state=LeaseState.ACTIVE,
            expires_at=datetime.now(timezone.utc) + timedelta(seconds=120),
            lease_version=1,
            ttl=120,
        )
    )
    node = EdgeNode({}, command_source=lambda: None, lease_manager=leases)
    node.initialize()
    replies = []
    node._dispatch(Command(CMD_LEASE_REVOKE, reply_to=replies.append))
    assert replies[0].status == "ok"
    assert replies[0].data["lease_id"] == "ls_ghost"
    assert replies[0].data["state"] == "revoked"
    # 撤销后槽位清空（leasable=True），新控制端可重新签发
    info = leases.status()
    assert info["lease_id"] is None
    assert info["leasable"] is True


def test_lease_revoke_without_manager_rejected():
    """lease revoke：未注入 lease_manager → rejected(501)。"""
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()
    replies = []
    node._dispatch(Command(CMD_LEASE_REVOKE, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.NOT_IMPLEMENTED


def test_adapter_config_set_rejected_during_session():
    """会话进行中 `adapter config set` → rejected(409)：布局不能在 episode 中途变化。"""
    from types import SimpleNamespace

    from motrix_edge.command import CMD_ADAPTER_CONFIG_SET

    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()
    node.session = SimpleNamespace()  # 会话进行中（采集 / 推理）
    replies = []
    node._dispatch(
        Command(CMD_ADAPTER_CONFIG_SET, params={"json": '{"enabled_arms": ["right"]}'}, reply_to=replies.append)
    )
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.CONFLICT
    assert node.adapter_config == {}  # 状态未更新


def test_infer_config_set_clears_endpoint_on_empty_value():
    """空值（null / 空串）= 清除该项（回到缺省）：host / port 同一条规则，不写空串脏值。"""
    node = _endpoint_node()
    replies = []
    node._dispatch(
        Command(CMD_INFER_CONFIG_SET, params={"json": '{"host": "", "port": null}'}, reply_to=replies.append)
    )
    assert replies[0].status == "ok"
    assert replies[0].data["written"] == {"host": None, "port": None}  # 回执显式标出清除
    assert "host" not in node.base_cfg["policy"]  # 不写空串（空串会拼出 `ws://` 在连接时才报错）
    assert "port" not in node.base_cfg["policy"]
    replies = []
    node._dispatch(Command(CMD_INFER_CONFIG, reply_to=replies.append))
    assert replies[0].data["policy_config"]["values"]["host"] is None  # 回缺省，前端按「host 非空」门控


def test_infer_prompt_without_text_is_rejected():
    """缺文本的 ``infer prompt`` → 400（不得把必填项写成字面量字符串 "None"）。

    节点侧（非会话）直通 ``handle_policy_config``：若把缺失当成文本值，prompt 会变成 "None"
    （非空 → ``missing`` 清空、推理门控放行），属会静默污染配置的脏值。
    """
    node = _endpoint_node()
    replies = []
    node._dispatch(Command(CMD_INFER_PROMPT, reply_to=replies.append))
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert "prompt" not in node.base_cfg["policy"]


def test_infer_config_works_in_error_state():
    """配置级命令在 ERROR 状态也可用（与状态机解耦）。"""
    node = _endpoint_node()
    node._enter_error("boom")
    assert node.state == NodeState.ERROR
    replies = []
    node._dispatch(Command(CMD_INFER_CONFIG_SET, params={"json": '{"port": 9000}'}, reply_to=replies.append))
    assert replies[0].status == "ok"
    assert node.base_cfg["policy"]["port"] == 9000


def test_infer_config_works_in_active_state():
    """ACTIVE 下配置命令由 node 全局处理，不会落入会话循环拒绝。"""
    node = _endpoint_node()
    node.lifecycle.transition(NodeState.READY)
    node.lifecycle.transition(NodeState.ACTIVE)
    replies = []

    node._dispatch(Command(CMD_INFER_CONFIG_SET, params={"json": '{"host": "10.0.0.8"}'}, reply_to=replies.append))

    assert node.state == NodeState.ACTIVE
    assert replies[0].status == "ok"
    assert node.base_cfg["policy"]["host"] == "10.0.0.8"


def test_infer_config_command_parsing():
    """CLI 解析：infer config / infer config set <json> / infer model set <path>。"""
    import shlex

    registry = build_command_registry()
    cmd = registry.parse_argv(shlex.split("infer config"))
    assert cmd.name == CMD_INFER_CONFIG
    assert cmd.params == {}

    cmd = registry.parse_argv(["infer", "config", "set", '{"host":"10.0.0.8"}'])  # JSON 含引号，不经 shlex
    assert cmd.name == CMD_INFER_CONFIG_SET
    assert cmd.params == {"json": '{"host":"10.0.0.8"}'}

    cmd = registry.parse_argv(shlex.split("infer model set /tmp/model"))
    assert cmd.name == CMD_INFER_MODEL_SET
    assert cmd.params == {"path": "/tmp/model"}


# ---------------------------------------------------------------------------
# 探测目标（_adapter_target）—— 探测 / IDLE 日志 / 启动概览共用同一推导点
# ---------------------------------------------------------------------------


def test_adapter_target_uses_config_and_defaults():
    """``adapter`` 段的 host/port 生效；缺省回落 adapter 包常量。"""
    node = EdgeNode({"adapter": {"host": "10.0.0.5", "port": 9000}})
    assert node._adapter_target() == ("10.0.0.5", 9000)

    node = EdgeNode({})
    assert node._adapter_target() == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)


def test_adapter_target_treats_port_zero_as_invalid(monkeypatch):
    """``adapter.port: 0`` 是非法远端端口 → 与其它非法值同样回退缺省端口（不再当内核分配）。"""
    monkeypatch.setattr("motrix_edge.node.debug_print", lambda *a, **k: None)
    node = EdgeNode({"adapter": {"host": "10.0.0.5", "port": 0}})

    assert node._adapter_target() == ("10.0.0.5", DEFAULT_DISCOVER_PORT)


def test_adapter_target_invalid_port_falls_back_and_warns_once(monkeypatch):
    """非法端口不让日志回调把启动带崩：**只**回落端口、host 保留配置值，且只告警一次。"""
    messages = []
    monkeypatch.setattr(
        "motrix_edge.node.debug_print",
        lambda name, info, level="INFO", **kw: messages.append((level, info)),
    )
    node = EdgeNode({"adapter": {"host": "10.0.0.5", "port": "abc"}})

    # host 合法时不能被端口错误连坐（回归：曾整体回落 DEFAULT_DISCOVER_HOST:8090）
    assert node._adapter_target() == ("10.0.0.5", DEFAULT_DISCOVER_PORT)
    assert node._adapter_target() == ("10.0.0.5", DEFAULT_DISCOVER_PORT)
    assert len(messages) == 1  # 第二次不重复告警
    assert messages[0][0] == "ERROR" and "adapter.port" in messages[0][1]
    assert "10.0.0.5" in messages[0][1]  # 告警写明实际回落目标


def test_adapter_target_invalid_port_without_host_uses_default_host(monkeypatch):
    """没配 host 时端口非法 → host 取缺省（不因端口错误变成别的值）。"""
    monkeypatch.setattr("motrix_edge.node.debug_print", lambda *a, **k: None)
    node = EdgeNode({"adapter": {"port": "abc"}})

    assert node._adapter_target() == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)


def test_log_state_never_raises_with_invalid_adapter_port(monkeypatch):
    """状态日志是 lifecycle 回调：非法端口也必须只回落，不能把 transition 抛崩。"""
    monkeypatch.setattr("motrix_edge.node.debug_print", lambda *a, **k: None)
    node = EdgeNode({"adapter": {"port": "abc"}})
    node.initialize()  # INIT → IDLE：回调里读探测目标
    assert node.state == NodeState.IDLE


def test_idle_rejection_log_uses_unified_state_format(monkeypatch):
    """IDLE 拒绝命令的日志与状态进入日志同格式（``IDLE · ...``），不再出现旧的 ``IDLE:``。"""
    messages = []
    monkeypatch.setattr(
        "motrix_edge.node.debug_print",
        lambda name, info, level="INFO", **kw: messages.append((level, info)),
    )
    node = EdgeNode({})
    node.initialize()  # INIT → IDLE（状态进入日志）
    replies = []
    node._dispatch(Command(CMD_SESSION_RUN, params={"session": "infer"}, reply_to=replies.append))

    assert replies[-1].status == "rejected"
    idle_lines = [info for _, info in messages if info.startswith("IDLE")]
    assert len(idle_lines) == 2, idle_lines  # 状态进入 + 命令拒绝
    assert all(" · " in line and not line.startswith("IDLE:") for line in idle_lines)


def test_state_logs_escape_control_chars_in_external_values(monkeypatch):
    """状态日志里的配置 host / discover 自报 name 含换行或 ANSI 时必须转义（不伪造日志行）。"""
    messages = []
    monkeypatch.setattr(
        "motrix_edge.node.debug_print",
        lambda name, info, level="INFO", **kw: messages.append(info),
    )
    node = EdgeNode({"adapter": {"host": "10.0.0.5\n\x1b[31m", "port": 9000}})
    node.initialize()  # INIT → IDLE（日志里插值 host）
    node.adapter_name = "Robot\nFAKE"
    node.adapter_type = "type\x1b"
    node.lifecycle.transition(NodeState.READY)

    joined = "\n".join(messages)
    assert "\x1b" not in joined
    idle = next(line for line in messages if line.startswith("IDLE"))
    ready = next(line for line in messages if line.startswith("READY"))
    assert "http://10.0.0.5\\n\\x1b[31m:9000" in idle
    assert "Robot\\nFAKE" in ready and "type\\x1b" in ready


def test_adapter_target_invalid_host_falls_back_to_defaults(monkeypatch):
    """``adapter.host`` 本身非法（如 ``0``）→ 连 host 一起回落缺省并只告警一次（不抛崩）。"""
    messages = []
    monkeypatch.setattr(
        "motrix_edge.node.debug_print",
        lambda name, info, level="INFO", **kw: messages.append((level, info)),
    )
    node = EdgeNode({"adapter": {"host": 0, "port": 9000}})

    assert node._adapter_target() == (DEFAULT_DISCOVER_HOST, DEFAULT_DISCOVER_PORT)
    assert len(messages) == 1 and messages[0][0] == "ERROR"


def test_idle_log_uses_bracketed_ipv6_target(monkeypatch):
    """IDLE 日志里的探测目标与 ``http_url`` 同格式：IPv6 必须 ``http://[::1]:8090``。"""
    messages = []
    monkeypatch.setattr(
        "motrix_edge.node.debug_print",
        lambda name, info, level="INFO", **kw: messages.append(info),
    )
    node = EdgeNode({"adapter": {"host": "::1", "port": 8090}})
    node.initialize()

    idle = next(line for line in messages if line.startswith("IDLE"))
    assert "http://[::1]:8090" in idle
