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

import threading
from types import SimpleNamespace

import pytest
from prompt_toolkit.completion import CompleteEvent
from prompt_toolkit.document import Document

from motrix_edge.command import (
    CommandBus,
    CommandResult,
    build_command_registry,
    parse_action,
    parse_arms,
    parse_layout,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.utils import cli as cli_module
from motrix_edge.utils.cli import CliSession, CommandCompleter


def test_command_completer_uses_registered_commands():
    completer = CommandCompleter(build_command_registry())
    completions = list(completer.get_completions(Document("session r"), CompleteEvent()))

    assert [item.text for item in completions] == ["session run"]


def test_command_completer_skips_argument_position():
    completer = CommandCompleter(build_command_registry())
    # 已输入完整命令词 + 空格：进入参数位置，不补全
    assert list(completer.get_completions(Document("robot execute "), CompleteEvent())) == []


def test_registry_match_spec_returns_positional_hint():
    registry = build_command_registry()
    # 已输入完整命令 + 参数：命中规范命令，位置参数用于工具栏提示
    spec = registry.match_spec("robot execute 0,0,0")
    assert spec is not None
    assert spec.name == "robot execute"
    assert spec.positional == ("action", "layout")
    # 未匹配命令返回 None
    assert registry.match_spec("unknown foo") is None


def test_parse_argv_binds_execute_layout():
    registry = build_command_registry()
    cmd = registry.parse_argv(["robot", "execute", "0,0,0", "pose"])
    assert cmd.params == {"action": "0,0,0", "layout": "pose"}
    cmd = registry.parse_argv(["robot", "execute", "action=0,0,0", "layout=joint"])
    assert cmd.params == {"action": "0,0,0", "layout": "joint"}


def test_parse_layout_requires_text_and_validates_syntax():
    assert parse_layout("POSE") == "pose"
    assert parse_layout("joint+gripper") == "joint+gripper"
    assert parse_layout("future_segment") == "future_segment"
    with pytest.raises(ValueError, match="expect a string"):
        parse_layout(None)
    with pytest.raises(ValueError, match="expect a string"):
        parse_layout(True)
    with pytest.raises(ValueError, match="invalid layout"):
        parse_layout("joint++gripper")
    with pytest.raises(ValueError, match="duplicate segment"):
        parse_layout("joint+joint")
    with pytest.raises(ValueError, match="empty value"):
        parse_layout("")


def test_parse_action_keeps_http_arrays_flat_and_cli_text_flexible():
    assert parse_action([1, 2.5]) == [1.0, 2.5]
    assert parse_action("[1, 2.5]") == [1.0, 2.5]
    assert parse_action("1") == [1.0]
    assert parse_action("1，2.5") == [1.0, 2.5]
    for invalid in (
        0.5,
        [[0.5]],
        [True],
        [],
        "",
        "[]",
        ",",
        ";，|",
        "[1,2)",
        "[[0.5]]",
        [10**400],
        [float("inf")],
    ):
        with pytest.raises(ValueError):
            parse_action(invalid)


def test_parse_arms_accepts_http_array_and_cli_text_forms():
    assert parse_arms(["right", "left"]) == ["right", "left"]
    assert parse_arms("right,left") == ["right", "left"]
    assert parse_arms("right，left") == ["right", "left"]
    assert parse_arms('["right", "left"]') == ["right", "left"]
    for invalid in (None, "", " ", [], "[]", '["right",', ["right", ""], ["right", "right"]):
        with pytest.raises(ValueError):
            parse_arms(invalid)


def test_execute_line_submits_command_and_formats_result():
    cli = CliSession(build_command_registry())
    bus = CommandBus()

    def reply_worker():
        command = None
        while command is None:
            command = bus()
        assert command.reply_to is not None
        command.reply_to(CommandResult(status="ok", data={"node_state": "IDLE"}))

    threading.Thread(target=reply_worker, daemon=True).start()
    result = cli.execute_line("infer config", bus)

    assert result == "[infer config] ok {'node_state': 'IDLE'}"


def test_execute_line_reports_parse_error():
    cli = CliSession(build_command_registry())
    result = cli.execute_line("unknown command", CommandBus())

    assert result is not None
    assert "unknown command" in result


def test_execute_line_estop_is_fire_and_forget():
    cli = CliSession(build_command_registry())
    bus = CommandBus()

    result = cli.execute_line("robot estop", bus)
    command = bus.poll_critical()  # 急停走旁路队列（任务运行期间也即时生效）

    assert result == "[robot estop] accepted"
    assert command is not None
    assert command.name == "robot estop"


def test_execute_line_reports_rejection_with_error_code():
    """命令被拒与 HTTP 同一错误类型 / 同一错误码：CLI 也带 ``code`` 打印。"""
    cli = CliSession(build_command_registry())
    bus = CommandBus()

    def reply_worker():
        command = None
        while command is None:
            command = bus()
        assert command.reply_to is not None
        command.reply_to(CommandResult(status="rejected", error="not in this state", code=ErrorCode.CONFLICT))

    threading.Thread(target=reply_worker, daemon=True).start()
    result = cli.execute_line("infer config", bus)

    assert result == "[infer config] rejected (conflict): not in this state"


def test_format_result_omits_absent_error_code():
    """失败回执未带错误码时也能渲染：判成败只看 ``status``，不依赖「200 = OK」。"""
    line = CliSession.format_result("infer config", CommandResult(status="rejected", error="boom"))

    assert line == "[infer config] rejected: boom"


def test_execute_line_reports_timeout_as_warning(monkeypatch):
    """等不到回执（派发超时）→ 一行 WARNING，不抛异常、不阻塞调用方。"""
    monkeypatch.setattr(cli_module, "_CLI_TIMEOUT", 0.05)  # 免得测试真等 10s
    cli = CliSession(build_command_registry())

    result = cli.execute_line("infer config", CommandBus())  # 无人消费 → 超时

    assert result.startswith("WARNING:")


# ---------------------------------------------------------------------------
# 交互式 CLI 只在终端启动（非终端 stdin 不建输入线程）
# ---------------------------------------------------------------------------


def test_start_cli_if_tty_skips_non_tty(monkeypatch):
    """stdin 不是终端（systemd / nohup / 管道）→ 不建线程、返回 False。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr(main_mod.sys, "stdin", SimpleNamespace(isatty=lambda: False))
    called = []
    monkeypatch.setattr(main_mod, "CliSession", lambda registry: called.append("cli"))
    assert main_mod._start_cli_if_tty(build_command_registry(), CommandBus()) is False
    assert called == []


def test_start_cli_if_tty_starts_thread_on_tty(monkeypatch):
    """stdin 是终端 → 启动 CLI 输入线程（daemon），返回 True。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr(main_mod.sys, "stdin", SimpleNamespace(isatty=lambda: True))
    started = []

    class _Cli:
        def __init__(self, registry):
            pass

        def run(self, bus):
            started.append(bus)

    monkeypatch.setattr(main_mod, "CliSession", _Cli)
    assert main_mod._start_cli_if_tty(build_command_registry(), CommandBus()) is True
    deadline = 1.0
    import time

    end = time.monotonic() + deadline
    while not started and time.monotonic() < end:
        time.sleep(0.005)
    assert started  # 线程真的跑起来了


# ---------------------------------------------------------------------------
# run 装配层：启动概览分支（卡片 / 摘要）与非法端口的干净退出
# ---------------------------------------------------------------------------

_CARD_RULE = "  " + "-" * 48  # 卡片分隔线（ASCII，见 utils/banner._RULE_CHAR）
_SUMMARY_MARK = "| root="  # 一行摘要的特征片段


def _stub_run_node_deps(monkeypatch, tmp_path, *, card_shown, file_logging, server_cfg=None, base_cfg=None):
    """把 ``_run_node`` 的重依赖（node / web / FastAPI 装配）换成桩，返回 ``_start_web`` 收到的参数。"""
    from motrix_edge import __main__ as main_mod

    seen: dict[str, bool] = {}

    class _Node:
        def __init__(self, *args, **kwargs):
            self.capture_meta_store = object()

        def run(self):
            pass

    class _Web:
        should_exit = False

    def _start_web(app, host, port, *, quiet_startup=False):
        seen["quiet_startup"] = quiet_startup
        return _Web()

    if base_cfg is None:
        server_cfg = {"host": "1.2.3.4", "port": 8123} if server_cfg is None else server_cfg
        base_cfg = {"server": server_cfg}
    monkeypatch.setattr("motrix_edge.config.load_config", lambda name: base_cfg)
    monkeypatch.setattr("motrix_edge.config.config_path", lambda name: tmp_path / name)
    monkeypatch.setattr("motrix_edge.config.get_root_dir", lambda: tmp_path)
    monkeypatch.setattr("motrix_edge.node.EdgeNode", _Node)
    monkeypatch.setattr("motrix_edge.server.create_app", lambda *a, **k: object())
    monkeypatch.setattr("motrix_edge.server.command.CommandService", lambda *a, **k: object())
    monkeypatch.setattr("motrix_edge.server.meta.CaptureMetaService", lambda *a, **k: object())
    monkeypatch.setattr("motrix_edge.server.preview.PreviewService", lambda *a, **k: object())
    monkeypatch.setattr("motrix_edge.server.webrtc.WebRTCService", lambda *a, **k: object())
    monkeypatch.setattr("motrix_edge.lease.build_lease_manager", lambda cfg: object())
    monkeypatch.setattr("motrix_edge.utils.banner.show_card", lambda: card_shown)
    monkeypatch.setattr("motrix_edge.utils.data_handler.file_log_enabled", lambda: file_logging)
    monkeypatch.setattr("motrix_edge.utils.data_handler._LOG_FILE", str(tmp_path / "log.txt"))
    monkeypatch.setattr(main_mod, "_start_web", _start_web)
    # 钉住 stdin：交互终端里跑 pytest 时它是 tty，真实 `_start_cli_if_tty` 会拉起 CLI 线程
    monkeypatch.setattr(main_mod.sys, "stdin", SimpleNamespace(isatty=lambda: False))
    return seen


@pytest.mark.parametrize("card_shown,file_logging", [(True, False), (False, False), (True, True)])
def test_run_node_prints_card_or_summary(monkeypatch, capsys, tmp_path, card_shown, file_logging):
    """装配层的三条预览分支：卡片只在终端；非终端或有文件日志时（补）打一行摘要。

    回归：这段组合条件（``card_shown`` / ``file_logging``）此前没有任何测试驱动，
    改成只看 ``card_shown`` 也不会失败。
    """
    from motrix_edge import __main__ as main_mod

    seen = _stub_run_node_deps(monkeypatch, tmp_path, card_shown=card_shown, file_logging=file_logging)
    main_mod._run_node(SimpleNamespace(config=None))
    out = capsys.readouterr().out

    assert (_CARD_RULE in out) is card_shown
    assert (_SUMMARY_MARK in out) is (file_logging or not card_shown)
    assert "http://1.2.3.4:8123" in out  # 概览里的服务地址取实际配置的 host / port
    assert seen["quiet_startup"] is True  # 启动概览已给地址 → uvicorn 启动 INFO 恒静默


def test_run_node_exits_cleanly_on_invalid_adapter_port(monkeypatch, tmp_path):
    """非法 ``adapter.port`` → 启动期 ``SystemExit``（不留到周期探测里静默回落）。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr("motrix_edge.config.load_config", lambda name: {"adapter": {"port": "abc"}})
    monkeypatch.setattr("motrix_edge.config.config_path", lambda name: tmp_path / name)
    monkeypatch.setattr("motrix_edge.config.get_root_dir", lambda: tmp_path)

    with pytest.raises(SystemExit) as excinfo:
        main_mod._run_node(SimpleNamespace(config=None))
    assert "adapter.port" in str(excinfo.value)


@pytest.mark.parametrize("bad_port", [0, "abc", 8000.9, True, -1, 70000])
def test_run_node_exits_on_invalid_server_port(monkeypatch, tmp_path, bad_port):
    """``server.port`` 必须在 ``1..65535``：0（内核分配）会让卡片给出不可连接地址，启动期拒绝。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr("motrix_edge.config.load_config", lambda name: {"server": {"port": bad_port}})
    monkeypatch.setattr("motrix_edge.config.config_path", lambda name: tmp_path / name)
    monkeypatch.setattr("motrix_edge.config.get_root_dir", lambda: tmp_path)

    with pytest.raises(SystemExit) as excinfo:
        main_mod._run_node(SimpleNamespace(config=None))
    assert "server.port" in str(excinfo.value)


@pytest.mark.parametrize("server_cfg", [{}, {"port": None}, {"port": ""}])
def test_server_port_defaults_on_missing_or_empty(server_cfg):
    """``server.port`` 缺失 / 留空回落 8000（与 ``adapter.port`` 的空值语义一致）。"""
    from motrix_edge.__main__ import _server_port

    assert _server_port(server_cfg) == 8000


def test_run_node_falls_back_empty_server_host(monkeypatch, capsys, tmp_path):
    """显式留空的 ``server.host`` 与缺省同样回落 0.0.0.0（否则卡片会显示 ``http://:8123``）。"""
    from motrix_edge import __main__ as main_mod

    _stub_run_node_deps(
        monkeypatch, tmp_path, card_shown=True, file_logging=False, server_cfg={"host": None, "port": 8123}
    )
    main_mod._run_node(SimpleNamespace(config=None))

    assert "http://0.0.0.0:8123" in capsys.readouterr().out


def test_run_node_renders_ipv6_host_in_card(monkeypatch, capsys, tmp_path):
    from motrix_edge import __main__ as main_mod

    _stub_run_node_deps(
        monkeypatch, tmp_path, card_shown=True, file_logging=False, server_cfg={"host": "::1", "port": 8123}
    )
    main_mod._run_node(SimpleNamespace(config=None))

    assert "http://[::1]:8123" in capsys.readouterr().out


@pytest.mark.parametrize("empty_section", [None, ""])
def test_run_node_tolerates_empty_server_section(monkeypatch, capsys, tmp_path, empty_section):
    """``server:`` 整段留空（null / 空串）→ 回落 0.0.0.0:8000，而不是 AttributeError / 报错。"""
    from motrix_edge import __main__ as main_mod

    _stub_run_node_deps(monkeypatch, tmp_path, card_shown=True, file_logging=False, base_cfg={"server": empty_section})
    main_mod._run_node(SimpleNamespace(config=None))

    assert "http://0.0.0.0:8000" in capsys.readouterr().out


@pytest.mark.parametrize("bad_host", [0, False, 8080, ["h"]])
def test_run_node_exits_on_invalid_server_host(monkeypatch, tmp_path, bad_host):
    """非字符串 host 不是「未配置」：启动期干净退出，而不是 TypeError traceback 或静默改监听地址。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr("motrix_edge.config.load_config", lambda name: {"server": {"host": bad_host}})
    monkeypatch.setattr("motrix_edge.config.config_path", lambda name: tmp_path / name)
    monkeypatch.setattr("motrix_edge.config.get_root_dir", lambda: tmp_path)

    with pytest.raises(SystemExit) as excinfo:
        main_mod._run_node(SimpleNamespace(config=None))
    assert "server.host" in str(excinfo.value)


@pytest.mark.parametrize("bad_section", [False, 0, [], "s"])
def test_run_node_exits_on_non_mapping_server_section(monkeypatch, tmp_path, bad_section):
    """``server:`` 段写成标量（``false`` / 列表）→ 启动期报错，不静默降级成 0.0.0.0 监听。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr("motrix_edge.config.load_config", lambda name: {"server": bad_section})
    monkeypatch.setattr("motrix_edge.config.config_path", lambda name: tmp_path / name)
    monkeypatch.setattr("motrix_edge.config.get_root_dir", lambda: tmp_path)

    with pytest.raises(SystemExit) as excinfo:
        main_mod._run_node(SimpleNamespace(config=None))
    assert "server 必须是映射" in str(excinfo.value)


def test_summary_prints_even_when_log_level_filters_info(monkeypatch, capsys, tmp_path):
    """``INFO_LEVEL: ERROR`` + 非终端时，启动摘要仍输出（程序输出不受日志级别过滤）。"""
    from motrix_edge import __main__ as main_mod
    from motrix_edge.utils import data_handler

    monkeypatch.setattr(data_handler, "_LOG_LEVEL", "INFO")  # teardown 恢复到已知值
    _stub_run_node_deps(
        monkeypatch,
        tmp_path,
        card_shown=False,
        file_logging=False,
        base_cfg={"INFO_LEVEL": "ERROR", "server": {"host": "1.2.3.4", "port": 8123}},
    )
    main_mod._run_node(SimpleNamespace(config=None))

    out = capsys.readouterr().out
    assert "| root=" in out and "web=http://1.2.3.4:8123" in out


def test_start_cli_if_tty_skips_closed_stdin(monkeypatch):
    """fd 0 被关闭时 ``sys.stdin`` 是 ``None``：按非交互处理，不建线程也不炸。"""
    from motrix_edge import __main__ as main_mod

    monkeypatch.setattr(main_mod.sys, "stdin", None)
    called = []
    monkeypatch.setattr(main_mod, "CliSession", lambda registry: called.append("cli"))

    assert main_mod._start_cli_if_tty(build_command_registry(), CommandBus()) is False
    assert called == []


def test_run_node_survives_closed_stdout(monkeypatch, tmp_path):
    """``motrix-edge run 1>&-``（``sys.stdout is None``）→ 摘要走 no-op print，装配不崩。"""
    from motrix_edge import __main__ as main_mod

    _stub_run_node_deps(monkeypatch, tmp_path, card_shown=True, file_logging=False)
    monkeypatch.setattr("sys.stdout", None)

    main_mod._run_node(SimpleNamespace(config=None))  # 不抛
