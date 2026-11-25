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

"""CaptureSession 测试 —— 采集会话（无回合流程控制）。

进入会话后持续消费命令（session quit 退出、robot estop 急停、robot execute / teleop、
capture episode / sync）；**显示观测由节点级写入 frame_manager，会话不再 observe /
写 frame_manager**。用进程内 FakeRobotAdapter（内存态），不启动机器人 SDK 进程 / 网络 /
共享内存。
"""

from fake_robot import FakeRobotAdapter

from motrix_edge.command import Command, build_command_registry
from motrix_edge.errors import ErrorCode
from motrix_edge.frame import FrameManager
from motrix_edge.session import capture_session
from motrix_edge.session.base import RunResult

_REGISTRY = build_command_registry()


def make_signals(*seq):
    """命令词（空格分隔，不用点）→ Command（经注册表解析，与 CLI 一致），耗尽后返回 None。"""
    import shlex

    it = iter(seq)

    def source():
        cmd = next(it, None)
        if cmd is None:
            return None
        return _REGISTRY.parse_argv(shlex.split(cmd)) if isinstance(cmd, str) else cmd

    return source


def make_config(tmp_path):
    return {
        "adapter": [
            {
                "name": "Test Robot",
                "type": "test_robot",
                "data_dir": str(tmp_path),  # 运行时行为参数（适配器特有）；能力由适配器返回
            }
        ],
        "capture": {"obs_freq": 30},
    }


def test_capture_consumes_commands_until_exit(tmp_path):
    """采集会话：消费命令直到 session quit 退出；**不写 frame_manager**（显示观测归节点级）。"""
    fm = FrameManager()
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals("session quit"),
        frame_manager=fm,
        adapter=FakeRobotAdapter(config={"data_dir": str(tmp_path)}),
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    session.session_finish()
    # 会话不再 observe / 写 frame_manager（观测由节点级持续写入）
    assert fm.latest() is None


def test_capture_sdk_error_replies_upstream_error_and_keeps_session(tmp_path):
    """采集 SDK 命令失败须回 upstream_error，不能击穿会话循环。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})

    def fail_start():
        raise RuntimeError("HTTP 500")

    adapter.start_capture = fail_start
    replies = []
    start = Command("capture episode start", reply_to=replies.append)
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(
            'capture sync --meta \'{"operator": "张三", "task_name": "巡检"}\'', start, "session quit"
        ),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()

    assert session.run() == RunResult.FINISHED
    assert replies[0].status == "error"
    assert replies[0].code == ErrorCode.UPSTREAM_ERROR
    assert "HTTP 500" in replies[0].error


def test_capture_cancel_error_replies_upstream_error_and_keeps_session(tmp_path):
    """取消失败须回 upstream_error，且会话继续处理后续退出。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})

    def fail_cancel():
        raise RuntimeError("HTTP 500")

    adapter.cancel_capture = fail_cancel
    replies = []
    cancel = Command("capture episode cancel", reply_to=replies.append)
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(cancel, "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()

    assert session.run() == RunResult.FINISHED
    assert replies[0].status == "error"
    assert replies[0].code == ErrorCode.UPSTREAM_ERROR
    assert "capture cancel failed: HTTP 500" in replies[0].error


def test_capture_estop_during_observe_safe_stops(tmp_path):
    """观测期间急停：safe_stop 后回 ERROR。"""
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals("robot estop"),
        adapter=FakeRobotAdapter(config={"data_dir": str(tmp_path)}),
    )
    session.session_start()
    assert session.run() == RunResult.ERROR
    assert session.state == capture_session.SessionState.ERROR
    session.session_finish()


def test_capture_robot_execute_during_observe(tmp_path):
    """观测期间 robot execute：省略 layout 时使用 adapter 的 joint+gripper 缺省布局。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    action = ",".join("0" for _ in range(14))
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(f"robot execute {action}", "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    assert adapter.executed == [[0.0] * 14]
    session.session_finish()


def test_capture_robot_reset_during_observe(tmp_path):
    """观测期间 robot reset：调用 adapter.reset 并回执 ok（会话继续，不复位会话）。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    replies = []
    reset = _REGISTRY.parse_argv(["robot", "reset"])
    reset.reply_to = replies.append
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(reset, "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    assert adapter.reset_calls >= 2  # run() 开头复位 + 命令复位
    assert replies[0].status == "ok"  # 会话内 robot reset 有回执（不阻塞 submit）
    session.session_finish()


def test_capture_session_does_not_handle_policy_config(tmp_path):
    """数采会话不处理策略配置命令（infer config / infer model / infer prompt）→ 409。

    端点（host / port）就是普通 policy config 项，**不再有**会话内可用的专用命令；数采期间
    改策略配置请在空闲态（无会话）或用 CLI / HTTP 配置通道完成。
    """
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    replies = []
    config_set = _REGISTRY.parse_argv(["infer", "config", "set", '{"port": 9000}'])
    config_set.reply_to = replies.append
    cfg = make_config(tmp_path)
    session = capture_session.CaptureSession(
        cfg,
        command_source=make_signals(config_set, "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.CONFLICT
    session.session_finish()


def test_capture_stop_returns_error(tmp_path):
    """外部请求停止（stop）：会话主循环立即返回 ERROR（node 失联 ERROR 时终止任务线程）。"""
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=lambda: None,
        frame_manager=FrameManager(),
        adapter=FakeRobotAdapter(config={"data_dir": str(tmp_path)}),
    )
    session.session_start()
    session.stop()
    assert session.run() == RunResult.ERROR
    assert session.state == capture_session.SessionState.ERROR
    session.session_finish()


def test_capture_robot_teleop_during_observe(tmp_path):
    """观测期间 robot teleop：解析 true/false 参数 → adapter.set_teleop（遥操作开关）。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals("robot teleop true", "robot teleop false delta", "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    # true → false 逐次设置；mode 缺省 None（进程侧缺省 absolute），显式 delta 透传
    assert adapter.teleop_calls == [(True, None), (False, "delta")]
    session.session_finish()


def test_capture_episode_start_end_cancel_during_observe(tmp_path):
    """采集会话转发 episode 的开始、结束与取消。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    replies = []
    clear_after_cancel = _REGISTRY.parse_argv(["capture", "sync", '{"operator": ""}'])
    clear_after_cancel.reply_to = replies.append
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(
            'capture sync --meta \'{"operator": "张三", "task_name": "巡检"}\'',
            "capture episode start",
            "capture episode end",
            "capture episode start",
            "capture episode cancel",
            clear_after_cancel,
            "session quit",
        ),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    assert adapter.capture_episodes == ["start", "end", "start", "cancel"]
    assert replies[0].status == "ok"
    assert adapter.capture_meta == {"operator": "", "task_name": "巡检"}
    session.session_finish()


def test_capture_start_requires_synced_operator_and_task(tmp_path):
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    replies = []
    starts = [Command("capture episode start", reply_to=replies.append) for _ in range(4)]
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(
            starts[0],
            'capture sync --meta \'{"operator": "， ,"}\'',
            starts[1],
            'capture sync --meta \'{"operator": "张三"}\'',
            starts[2],
            'capture sync --meta \'{"task_name": "巡检"}\'',
            starts[3],
            "session quit",
        ),
        adapter=adapter,
    )
    session.session_start()

    assert session.run() == RunResult.FINISHED
    assert [reply.status for reply in replies] == ["rejected", "rejected", "rejected", "ok"]
    assert all(reply.code == ErrorCode.CONFLICT for reply in replies[:3])
    assert adapter.capture_episodes == ["start"]


def test_capture_sync_cannot_clear_task_during_recording(tmp_path):
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    replies = []
    update_during = _REGISTRY.parse_argv(["capture", "sync", '{"operator": "李四"}'])
    clear_during = _REGISTRY.parse_argv(["capture", "sync", '{"operator": ""}'])
    clear_after = _REGISTRY.parse_argv(["capture", "sync", '{"operator": ""}'])
    update_during.reply_to = replies.append
    clear_during.reply_to = replies.append
    clear_after.reply_to = replies.append
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(
            'capture sync --meta \'{"operator": "张三", "task_name": "巡检"}\'',
            "capture episode start",
            update_during,
            clear_during,
            "capture episode end",
            clear_after,
            "session quit",
        ),
        adapter=adapter,
    )
    session.session_start()

    assert session.run() == RunResult.FINISHED
    assert [reply.status for reply in replies] == ["ok", "rejected", "ok"]
    assert adapter.capture_episodes == ["start", "end"]
    assert adapter.capture_meta == {"operator": "", "task_name": "巡检"}


def test_failed_capture_sync_does_not_enable_recording(tmp_path):
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})

    def fail_sync(_meta):
        raise RuntimeError("sync failed")

    adapter.sync_capture_meta = fail_sync
    replies = []
    sync = _REGISTRY.parse_argv(["capture", "sync", '{"operator": "张三", "task_name": "巡检"}'])
    start = Command("capture episode start", reply_to=replies.append)
    sync.reply_to = replies.append
    session = capture_session.CaptureSession(
        make_config(tmp_path), command_source=make_signals(sync, start, "session quit"), adapter=adapter
    )
    session.session_start()

    assert session.run() == RunResult.FINISHED
    assert [reply.status for reply in replies] == ["error", "rejected"]
    assert adapter.capture_episodes == []


def test_capture_sync_meta_during_observe(tmp_path):
    """观测期间 capture sync --meta <json>：解析 JSON → adapter.sync_capture_meta。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(
            'capture sync --meta \'{"operator": "张三", "task_name": "巡检"}\'',
            "session quit",
        ),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    assert adapter.capture_meta == {"operator": "张三", "task_name": "巡检"}  # 元信息已同步到进程
    session.session_finish()


def test_capture_sync_rejects_invalid_meta(tmp_path):
    """capture sync 非法 meta JSON → rejected（400），不崩溃、不污染进程元信息。"""
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})
    replies = []
    cmd = _REGISTRY.parse_argv(["capture", "sync", "--meta", "not-json"])
    cmd.reply_to = replies.append
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(cmd, "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()
    assert session.run() == RunResult.FINISHED
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert adapter.capture_meta == {}
    session.session_finish()


def test_capture_sync_rejects_robot_system_field_conflict(tmp_path):
    adapter = FakeRobotAdapter(config={"data_dir": str(tmp_path)})

    def reject(_meta):
        raise ValueError("capture sync cannot set system metadata: frames")

    adapter.sync_capture_meta = reject
    replies = []
    cmd = _REGISTRY.parse_argv(["capture", "sync", '{"frames": 1}'])
    cmd.reply_to = replies.append
    session = capture_session.CaptureSession(
        make_config(tmp_path),
        command_source=make_signals(cmd, "session quit"),
        frame_manager=FrameManager(),
        adapter=adapter,
    )
    session.session_start()

    assert session.run() == RunResult.FINISHED
    assert replies[0].status == "rejected"
    assert replies[0].code == ErrorCode.INVALID_ARGUMENT
    assert "frames" in replies[0].error
