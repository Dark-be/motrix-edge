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

"""``python -m motrix_edge`` / console script ``motrix-edge`` 的命令行入口。

本模块承载入口与**一次性子命令**（run / adapters list / adapters detail / version），以及
``run`` 的运行装配（node + 各服务 + CLI 输入线程）；交互式终端逻辑在
``motrix_edge/utils/cli.py``，`node.py` 只保留 EdgeNode 生命周期核心库。
"""

import sys
import threading

from motrix_edge.command import CommandBus, build_command_registry
from motrix_edge.utils.adapters import print_adapter_details, print_adapters
from motrix_edge.utils.cli import CliSession
from motrix_edge.utils.ports import coerce_host, coerce_port, coerce_section, http_url
from motrix_edge.utils.version import get_package_version


def _print_version() -> None:
    """打印版本号（motrix-edge version / --version）。"""
    print(f"motrix-edge {get_package_version()}")


def _server_port(server_cfg: dict) -> int:
    """``server.port`` → 本地监听端口（``1..65535``；校验口径与 ``adapter.port`` 同源，见
    :func:`motrix_edge.utils.ports.coerce_port`：浮点 / 布尔 / 越界都不静默截断）。

    键缺失 / 显式留空（``null`` / ``""``）回落缺省 8000——与 ``adapter.port`` 的空值语义一致
    （YAML 里把值注释掉或留空是常见写法）。非法值抛 ``ValueError``（调用方转成 ``SystemExit``）。

    **拒绝 0**：``port: 0`` 会让 uvicorn 由内核分配临时端口，而启动卡片 / 摘要是在绑定前生成的
    （``StartupOverview`` 契约是“实际生效上下文”），只能显示 ``:0`` 这种不可连接地址——与其
    误导不如启动期干净退出，提示显式配置端口。
    """
    return coerce_port(server_cfg.get("port"), "server.port", default=8000)


def _start_web(app, host: str, port: int, *, quiet_startup: bool = False):
    """后台线程运行 FastAPI 服务，返回 uvicorn.Server（置 should_exit=True 停止）。

    uvicorn 日志由 ``MOTRIX_EDGE_LOG_FILE`` 开关控制（与 ``debug_print`` 同一开关，缺省关闭）：
    开启时 access / error 写入 ``logs/uvicorn.log``（RotatingFileHandler，10MB × 5，与
    ``logs/log_*.txt`` 分开），HTTP access 只写文件；关闭时只静默 HTTP access（不写文件、
    不刷终端），uvicorn 启动 / 错误日志仍写终端（端口占用等排障信息不丢）。

    ``quiet_startup``（启动概览——卡片或那一行摘要——已给出服务地址时置位；当前唯一生产调用
    点恒为 ``True``）：把 uvicorn 的**启动 / 关停 INFO** 降到 WARNING——“Started server
    process” / “Uvicorn running on …” 与概览里的地址重复；WARNING 以上的排障信息（如端口被
    占用）照常输出。
    """
    import os

    import uvicorn

    from motrix_edge.config import get_log_dir
    from motrix_edge.utils.data_handler import file_log_enabled, stdout_is_tty
    from motrix_edge.utils.logging import uvicorn_log_config, uvicorn_log_level

    log_dir = get_log_dir()
    # 开关的单点在 ``file_log_enabled()``（``uvicorn_log_config`` 缺省就读它）：关闭时不建目录
    # （不留空 logs/），也不在此处另判一次环境变量（同一开关两处判会口径漂移）
    if file_log_enabled():
        os.makedirs(log_dir, exist_ok=True)
    log_config = uvicorn_log_config(os.path.join(log_dir, "uvicorn.log"), quiet_startup=quiet_startup)
    # log_level 与 log_config 的级别解耦（取值单点见 utils/logging.uvicorn_log_level）：
    # uvicorn 在 dictConfig 之后还会用 log_level 覆盖 uvicorn.error，写死 "info" 会静默掉 quiet_startup
    server = uvicorn.Server(
        uvicorn.Config(
            app,
            host=host,
            port=port,
            log_level=uvicorn_log_level(quiet_startup),
            log_config=log_config,
            # 着色判定显式传入：uvicorn 的 DefaultFormatter 在 ``sys.stdout is None``（fd 1 关闭）
            # 时自己调 ``sys.stdout.isatty()`` 会 AttributeError；显式传布尔即与「非终端不带 ANSI」一致
            use_colors=stdout_is_tty(),
        )
    )
    threading.Thread(target=server.run, name="web", daemon=True).start()
    return server


def _start_cli_if_tty(registry, bus) -> bool:
    """交互式 CLI **只在终端**启用（返回是否启动），否则不建输入线程。

    非终端 stdin（systemd / ``nohup`` / 管道 / ``docker -d``）既没有可读输入（起了只会刷 ^M），
    构造 ``PromptSession`` 还会打 "Input is not a terminal (fd=0)" 警告；prompt_toolkit 负责行编辑 /
    历史 / 补全 / 并发输出保护。

    stdin 被**关闭**（``motrix-edge run 0<&-``）时 ``sys.stdin`` 是 ``None``：同样按非交互处理，
    不能让它把装配阶段炸崩（``AttributeError``）。
    """
    if sys.stdin is None or not sys.stdin.isatty():
        return False
    cli = CliSession(registry)
    threading.Thread(target=cli.run, args=(bus,), name="cli-input", daemon=True).start()
    return True


def _run_node(args) -> None:
    """加载配置并启动 EdgeNode（阻塞式主循环，直到 Ctrl-C）。

    配置来源：``run --config <path>`` 指定 yaml 文件路径；缺省读取
    ``<root>/config/edge.yml``，其中 ``root`` 来自 ``MOTRIX_EDGE_DIR``，未设置时为
    ``<cwd>/motrix-edge``；现场文件不存在则读取包内只读默认值。
    node 主线程持续运行 + web 作为 node 的独立线程（接收外部 HTTP 请求并驱动
    node），本地 CLI 按键保留（**仅当 stdin 是终端**；非交互场景不启用输入线程）。
    """
    from motrix_edge.config import config_path, get_root_dir, load_config
    from motrix_edge.utils.load_file import load_yaml

    explicit = getattr(args, "config", None)
    if explicit:
        try:
            base_cfg = load_yaml(explicit)
        except FileNotFoundError as exc:  # 显式 --config 路径不存在：干净报错退出，不回显 traceback
            raise SystemExit(f"error: {exc}") from exc
        config_source = explicit
    else:
        base_cfg = load_config("edge.yml")
        local_config = config_path("edge.yml")
        # ``StartupOverview.config_source`` 的契约是 str：``config_path`` 返回 Path，这里统一成字符串
        config_source = str(local_config) if local_config.exists() else "packaged default (config/edge.yml)"

    from motrix_edge.adapter import resolve_discover_target
    from motrix_edge.lease import build_lease_manager
    from motrix_edge.node import EdgeNode
    from motrix_edge.server import create_app
    from motrix_edge.server.command import CommandService
    from motrix_edge.server.depth import DepthService
    from motrix_edge.server.meta import CaptureMetaService
    from motrix_edge.server.preview import PreviewService
    from motrix_edge.server.rpent import RpentService
    from motrix_edge.server.webrtc import WebRTCService
    from motrix_edge.utils.banner import StartupOverview, show_card, startup_card, startup_summary
    from motrix_edge.utils.data_handler import debug_print, file_log_enabled, set_log_level

    # 日志级别：**只**读 ``edge.yml`` 的 ``INFO_LEVEL``（不写 → 代码缺省 INFO），经
    # ``set_log_level`` 解析进进程内 ``_LOG_LEVEL``——**不写 ``os.environ``**，也无环境变量开关。
    # 必须先于启动概览：``StartupOverview.log_level`` 要显示生效级别（摘要本身不受级别过滤，
    # 见下方 debug_print(..., force=True)）
    log_level = set_log_level(base_cfg.get("INFO_LEVEL"))

    # server 段 / host / port 的校验口径与 adapter 段同源（utils/ports）：只有「缺失 / null /
    # 空串」算未配置；``false`` / 数字等非法类型一律干净退出，不静默降级成 0.0.0.0
    try:
        server_cfg = coerce_section(base_cfg.get("server"), "server")
        host = coerce_host(server_cfg.get("host"), "0.0.0.0", "server.host")
        port = _server_port(server_cfg)  # 0 会被拒绝：绑定前无法在卡片里给出实际地址
    except ValueError as exc:
        raise SystemExit(f"error: {exc}") from exc
    # 探测目标：与 node 的探测 / IDLE 日志同一推导点；端口非法在启动期干净退出（不留到周期探测）
    try:
        adapter_host, adapter_port = resolve_discover_target(base_cfg)
    except ValueError as exc:
        raise SystemExit(f"error: {exc}") from exc

    # 启动概览（终端卡片 / 一行摘要，规则见 ``utils/banner.py``）
    overview = StartupOverview(
        version=get_package_version(),
        root=str(get_root_dir()),
        config_source=config_source,
        log_level=log_level,
        file_logging=file_log_enabled(),
        web_url=http_url(host, port),
        adapter_target=http_url(adapter_host, adapter_port),
    )
    card_shown = show_card()
    if card_shown:
        print(startup_card(overview))
    if not card_shown or overview.file_logging:
        # 摘要是**程序输出**（非终端时的唯一启动信息），不受 INFO_LEVEL 过滤；开启文件日志时
        # debug_print 仍会归档到 logs/（force 只跳过控制台级别过滤，不改变文件写入条件）
        debug_print("EdgeNode", startup_summary(overview), "INFO", force=True)

    # 共享命令总线：web / CLI 输入线程 push，EdgeNode 主循环 poll。
    registry = build_command_registry()
    bus = CommandBus()

    _start_cli_if_tty(registry, bus)

    # node 主线程持续运行；web 是 node 的独立线程（node 接收 web 请求）
    # 单 adapter 包：node 启动后按 adapter.host/port 探测并绑定唯一 adapter，采集 / 推理都基于它
    # Edge 级租约（独立于任务）：受控 HTTP 操作（进入任务 / 命令含 estop）须持有；
    # Console 按 renew_interval 定时续租，超期 ttl 未续租则失效需重新激活。
    # 同一实例也交给 node：命令面的 ``lease revoke`` 由 node 执行（不传只回 501）。
    leases = build_lease_manager(base_cfg)
    node = EdgeNode(base_cfg, command_source=bus, lease_manager=leases)
    # 命令写通道（唯一）：REST 端点与 /v1/commands 共用（见 wiki/design/motrix_edge_server.md）
    commands = CommandService(bus, leases=leases)
    # 采集元信息选项（capture.yml）：与 CLI / 会话共用节点持有的那一份 store（同一把锁）
    meta = CaptureMetaService(store=node.capture_meta_store, leases=leases)
    webrtc = WebRTCService(node, leases=leases)
    # 观测预览服务（独立于采集 / 推理会话）：直接读 node.frame_manager 观测缓存
    preview_service = PreviewService(node, leases=leases)
    depth_service = DepthService(node, leases=leases)
    rpent = RpentService(node, commands, leases=leases, depth=depth_service, base_cfg=base_cfg)
    # 注：``uploads`` 不在此传 —— ``create_app`` 缺省按 ``base_cfg.upload`` 自建（见其 docstring）。
    web = _start_web(
        create_app(
            base_cfg,
            node=node,  # /v1/health 与状态快照读 node 内存状态，不实时 discover
            commands=commands,
            lease_manager=leases,
            webrtc=webrtc,
            preview=preview_service,
            depth=depth_service,
            meta=meta,
            rpent=rpent,
        ),
        host,
        port,
        # 启动概览（卡片或那一行摘要）总会给出服务地址，uvicorn 的启动 / 关停 INFO 一律静默，
        # 非终端才真正满足「只输出一行摘要」；WARNING 以上（端口占用等）照常输出
        quiet_startup=True,
    )
    try:
        node.run()  # 主线程：持续运行，直到 Ctrl-C
    finally:
        web.should_exit = True  # 停止 web 线程


def main():
    """CLI 入口。

    子命令：
      run [--config <path>]  启动 EdgeNode（--config 指定配置文件路径；缺省 config/edge.yml）
      adapters list          列出所有已注册的机器人 / 策略适配器
      adapters detail        列出所有已注册机器人适配器的能力详情（静态，不探活）
      version                显示 motrix-edge 版本号

    无子命令时等价 ``run``（缺省加载 config/edge.yml）。
    """
    import argparse

    parser = argparse.ArgumentParser(description="EdgeNode 节点生命周期（CLI 信号驱动）")
    parser.add_argument("--version", action="version", version=f"motrix-edge {get_package_version()}")
    subparsers = parser.add_subparsers(dest="command")

    run_parser = subparsers.add_parser("run", help="启动 EdgeNode（--config 指定配置文件路径）")
    run_parser.add_argument("--config", default=None, help="配置文件路径（yaml），如 /etc/motrix-edge/edge.yaml")

    adapters_parser = subparsers.add_parser("adapters", help="硬件适配器（机器人 / 策略）管理")
    adapters_sub = adapters_parser.add_subparsers(dest="adapter_action", required=True)
    adapters_sub.add_parser("list", help="列出所有支持的机器人 / 策略适配器")
    adapters_sub.add_parser("detail", help="列出所有已注册机器人适配器的能力详情（静态，不探活）")
    subparsers.add_parser("version", help="显示 motrix-edge 版本号")
    args = parser.parse_args()

    # 一次性子命令：直接打印后退出（无需交互会话）。
    if args.command == "adapters" and args.adapter_action == "list":
        print_adapters()
        return
    if args.command == "adapters" and args.adapter_action == "detail":
        print_adapter_details()
        return
    if args.command == "version":
        _print_version()
        return
    if args.command not in (None, "run"):
        parser.error(f"unknown command: {args.command}")
    _run_node(args)


if __name__ == "__main__":
    main()
