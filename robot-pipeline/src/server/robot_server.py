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

"""通用机器人进程服务器入口（**按 config 自动匹配机器人**）。

单一入口取代 per-robot 的 xxx_server.py，全部由配置驱动：
- 配置文件名：``--config <name>`` 或环境变量 ``MOTRIX_ROBOT_PIPELINE_CFG``
  （默认 ``test_robot.yml``，虚拟机器人、无硬件，最安全）。
- 机器人：由配置 ``robot.type`` 经 robot 注册表懒加载实例化（``get_robot``）。
- 运行环境：由 ``get_env(cfg)`` 自动构造（BaseEnv + 对应机器人 + 采集配置）。
- HTTP / 共享内存契约：``server.contract_server``（create_app / serve）。
- 启动清单：``build_app`` 打一段 ``config`` / ``machine`` / ``robot`` / ``runtime`` / ``log`` / ``collect``
  （现场排障先看这几行；清单以 INFO 输出，``INFO_LEVEL`` 设成 WARNING / ERROR 时整段不打）。

新增机器人只需在 ``ROBOT_REGISTRY`` 注册 + 写一个 yml 配置，无需新增 server/env 文件。

启动方式（二选一）:
  1) MOTRIX_ROBOT_PIPELINE_CFG=test_robot.yml uv run uvicorn server.robot_server:app --host 0.0.0.0 --port 8090
  2) uv run python src/server/robot_server.py --config test_robot.yml --host 0.0.0.0 --port 8090
"""

from __future__ import annotations

import argparse
import os
import threading

from collector.mcap_collector import OUTPUT_IMAGE_FORMAT, resolve_save_dir  # noqa: E402
from config import (  # noqa: E402
    ENV_CONFIG_NAME,
    ENV_MACHINE,
    config_source,
    load_config_resolved,
    machine_path,
)
from env import BaseEnv, get_env  # noqa: E402
from robot import ROBOT_REGISTRY  # noqa: E402
from robot.dynamics.gravity import DEFAULT_ALPHA, T_FF_LIMIT_NM, resolve_arm_config  # noqa: E402
from server.contract_server import create_app, serve  # noqa: E402
from utils.data_handler import debug_print, set_log_level  # noqa: E402

_DEFAULT_CFG = "test_robot.yml"
_LABEL_WIDTH = 9  # 启动清单的标签列宽（最长的 ``collect`` 7 字符 + 2 空格）


def _machine_note(machine: str | None) -> str:
    """启动清单的机器档案行：``<名>（档案 <路径>）`` / ``（无档案 → 按机型默认）``。

    ``machine`` 是 :func:`config.load_config_resolved` 交回的**实际叠加**的档案名（不是原始参数）：
    非 ``None`` 就意味着那份文件当时存在且已合并，所以这里不再自己判一次 ``is_file()``——重复判定
    会让「清单显示哪份」和「实际合并哪份」多出一个分歧窗口。

    「无档案」要分清**为什么无**：环境变量给了名字却没有这份档案时 server 静默不叠加（不回退到唯一
    档案），清单必须把那个没匹配上的名字一并说出来——只写「无档案 → 按机型默认」，现场看到的像是
    「这台机器没配档案」，正是「以为加载了档案」最难查的一侧。
    """
    if not machine:
        env_machine = (os.getenv(ENV_MACHINE) or "").strip()
        if env_machine:
            return f"（无档案 → 按机型默认；{ENV_MACHINE}={env_machine} 未匹配，已忽略）"
        return "（无档案 → 按机型默认）"
    return f"{machine}（档案 {machine_path(machine)}）"


def _robot_note(robot_cfg: dict | None, present: bool = True) -> str:
    """启动清单的机器人行：``<type>（<类名>）`` + 配置里出现的接线摘要（没有的项不写）。

    ``robot`` 段 / 段内值写错时抛**带键名**的 ValueError：段写成非映射（``robot: [1, 2]``）、
    ``type`` 非字符串、``ports`` / ``cameras`` / ``gravity`` 非映射（含 ``[]`` / ``0`` 这类 falsy 非 ``None``）都算。
    与 :func:`collector.mcap_collector.resolve_save_dir` 对 ``collector`` 段的加固同口径——清单先于
    ``get_env`` 执行，报错必须指得出是哪一段写错了，而不是裸 ``'list' object has no attribute 'get'``。

    ``present`` 区分「段缺失」与「段写成显式 ``null``」：机型配置缺 ``robot`` 段本就不合法（下游
    ``get_robot`` 会报），但**档案里写一行 ``robot:``** 会把整段抹成 ``None``（深合并对非映射整体替换），
    那种写法要在这里就带键名报出来，别让清单打完再崩一个没有上下文的 ``AttributeError``。
    """
    if not isinstance(robot_cfg, dict) and (present or robot_cfg is not None):
        raise ValueError(f"robot 段必须是映射（键 / 值对），实际是 {type(robot_cfg).__name__}")
    robot_cfg = robot_cfg or {}
    # 先判类型再兜默认值：`or` 会把 falsy 非 None（`0` / `False` / `[]` / `""`）静默换成默认，
    # 类型写错就查不出来了（与 `resolve_save_dir` 对 falsy 段的处理同口径）。
    robot_type = robot_cfg.get("type")
    if robot_type is not None and not isinstance(robot_type, str):
        raise ValueError(f"robot.type 必须是字符串（robot 注册表键），实际是 {type(robot_type).__name__}")
    robot_type = robot_type or "-"  # 缺省 / 空串都显示「-」（空串过不了 get_env，不必在这里另报）
    class_name = (ROBOT_REGISTRY.get(robot_type) or (None, None))[1]
    bits = [f"{robot_type}（{class_name}）" if class_name else robot_type]
    for key in ("ports", "cameras"):
        value = robot_cfg.get(key)
        if value is not None and not isinstance(value, dict):
            raise ValueError(f"robot.{key} 必须是映射（角色 / 相机名 → 设备名），实际是 {type(value).__name__}")
    gravity = robot_cfg.get("gravity")
    if gravity is not None and not isinstance(gravity, dict):
        raise ValueError(
            f"robot.gravity 必须是映射（enabled / alpha / t_ff_limit / params），实际是 {type(gravity).__name__}"
        )
    ports = robot_cfg.get("ports") or {}
    cameras = robot_cfg.get("cameras") or {}
    if ports:
        bits.append(f"ports {len(ports)} 路")
    if cameras:
        bits.append(f"cameras {len(cameras)} 路")
    if gravity is not None:
        enabled = gravity.get("enabled", True)
        if not isinstance(enabled, bool):
            raise ValueError(f"robot.gravity.enabled 必须是布尔值，实际是 {type(enabled).__name__}")
        arms = gravity.get("arms")
        if arms is not None and not isinstance(arms, dict):
            raise ValueError(f"robot.gravity.arms 必须是映射，实际是 {type(arms).__name__}")
        # 启动清单只能确定公共段：臂拓扑属于惰性加载的机器人类，server 不为了展示而导入
        # 硬件 SDK。数值复用实际装载侧的解析器，避免清单把字符串等非法值当成已生效参数打印。
        common = resolve_arm_config({key: value for key, value in gravity.items() if key not in {"arms", "params"}}, "")
        override_count = len(arms or {})
        if common["enabled"]:
            alpha = common.get("alpha", DEFAULT_ALPHA)
            limit = common.get("t_ff_limit", T_FF_LIMIT_NM)
            label = "gravity common" if override_count else "gravity"
            bits.append(f"{label} α={alpha} / t_ff_limit={limit} N·m")
        elif override_count:
            bits.append("gravity common disabled")
        if override_count:
            bits.append(f"gravity arms overrides {override_count}")
    return " | ".join(bits)


def _collector_note(collector_cfg: dict | None) -> str:
    """启动清单的采集行：落盘目录（**绝对路径**，按启动时 cwd 解析）+ 实际图像编码。

    与 collector **同一个函数**算落盘目录（:func:`collector.mcap_collector.resolve_save_dir`）：
    **不展开 ``~``**，``collector`` 缺段 / ``null`` 或 ``save_dir`` 空串按缺省、其它非法值同样报错——清单
    不会报一个数据实际不会落到的地方，也不会自己先崩在一个不带上下文的位置。

    ``image_format`` 报的是**实际输出编码**（``OUTPUT_IMAGE_FORMAT``，恒为 JPEG）：``collector.image_format``
    只是输入侧的兼容字段（写 ``raw`` 也照收、不影响落盘），把它当成「生效值」回显会让现场误以为关掉了
    有损压缩，所以配置值只作为附加信息放在括号里。
    """
    save_dir = resolve_save_dir(collector_cfg).resolve()
    want = (collector_cfg or {}).get("image_format", OUTPUT_IMAGE_FORMAT)
    return f"save_dir={save_dir} | image_format={OUTPUT_IMAGE_FORMAT}（MCAP 落盘；配置值 {want}）"


def _runtime_note(stream_cfg) -> str:
    """启动清单的运行时行；缺省相机 profile 由 env 按机型声明生成。"""
    config = BaseEnv.validate_stream_config(stream_cfg)
    profiles = config.get("cameras", {}).get("profiles", {})
    cameras = ", ".join(f"{name}={float(profile['read_hz']):g}Hz" for name, profile in profiles.items())
    if "profiles" not in config.get("cameras", {}):
        cameras = "auto (see /v1/health)"
    return (
        f"multistream | control={config['control_hz']:g}Hz | state={config['follower_state_hz']:g}Hz | "
        f"leader={config['leader_read_hz']:g}Hz | cameras={cameras or 'none'}"
    )


def _log_startup(name: str, machine: str | None, cfg: dict, level: str) -> None:
    """启动清单：一次把**实际生效**的上下文列全（现场排障先看这几行）。

    ``machine`` 传 :func:`config.load_config_resolved` 返回的**实际叠加**名（``None`` = 没叠加），
    这样「合并用哪份」与「清单显示哪份」同源，不会各扫一遍目录后对不上。

    ``config`` 行给实际读到的文件（本地副本 / 包内示例），``machine`` 行给档案实际路径——
    现场「改了包内示例不生效」「以为加载了档案」这两个问题看这两行就能判断。
    """
    debug_print("SERVER", "robot process server 启动", "INFO")
    # `config` 行仍在这里重新定位一次文件（`config_source` 内部再查现场 / 包内），与 `machine` 行复用
    # 的加载结果不是同一次解析；闭合这个窗口要改 `load_config_resolved` 的返回值（让它一并交回来源），
    # 属 issue #96 的范围，本 MR 不动读侧签名。
    for label, value in (
        ("config", config_source(name)),
        ("machine", _machine_note(machine)),
        ("robot", _robot_note(cfg.get("robot"), present="robot" in cfg)),
        ("runtime", _runtime_note(cfg.get("streams", {}))),
        ("log", f"{level}（yml 的 INFO_LEVEL；不写 → 代码缺省 INFO）"),
        ("collect", _collector_note(cfg.get("collector"))),
    ):
        debug_print("SERVER", f"  {label:<{_LABEL_WIDTH}} {value}", "INFO")


def build_app(config_name: str | None = None, machine: str | None = None):
    """按机器人控制配置构造运行环境并构建 /v1 契约应用（服务器本身不读配置）。

    Args:
        config_name: 机型配置名；``None`` → ``$MOTRIX_ROBOT_PIPELINE_CFG``，仍为 ``None`` → ``test_robot.yml``。
        machine: 机器档案名；``None`` → 按 ``$MOTRIX_ROBOT_PIPELINE_MACHINE`` / 目录里唯一的那份解析。
            取值顺序、缺档语义与合并规则见 ``wiki/design/robot_pipeline_machine_profile.md``（单一事实来源）。

    监听地址取自配置 ``server`` 段（host/port），存入 ``app.state`` 供启动时读取；
    discover 上报的 endpoint 也使用该地址。
    """
    # 显式 ``--config ""`` 是用法错误（交给 check_config_name 报），不能静默回退到 env / 默认机型；
    # 相反，**环境变量**里的纯空白与机器档案名链同口径按「未设置」处理（start.sh 也这么判）。
    env_name = (os.getenv(ENV_CONFIG_NAME) or "").strip()
    name = config_name if config_name is not None else (env_name or _DEFAULT_CFG)
    # 档案解析只做一次：合并用哪份、清单就显示哪份（不再各扫一遍目录）
    cfg, applied_machine = load_config_resolved(name, machine)
    # 日志级别只取 yml 的 INFO_LEVEL（缺省 / 非法字符串 → INFO）；不设环境变量开关（见 utils.data_handler）。
    # 非字符串真值（档案里写 `INFO_LEVEL: 5` / `true`）要带键名报：`set_log_level` 的 `.upper()` 会抛
    # 一个指不出是哪一行的 AttributeError，而 `INFO_LEVEL` 是清单阶段唯一消费的顶层标量键。
    info_level = cfg.get("INFO_LEVEL")
    if info_level is not None and not isinstance(info_level, str):
        raise ValueError(
            f"INFO_LEVEL 必须是字符串（DEBUG / INFO / WARNING / ERROR），实际是 {type(info_level).__name__}"
        )
    level = set_log_level(info_level)
    assembly_mode = isinstance(cfg.get("robot"), dict) and cfg["robot"].get("type") in {
        "assembly",
        "dual_piper_assembly",
        "dual_alicia_piper_assembly",
        "dual_arm_teleop",
    }
    if assembly_mode:
        debug_print(
            "SERVER", f"robot assembly config={config_source(name)} machine={_machine_note(applied_machine)}", "INFO"
        )
    else:
        _log_startup(name, applied_machine, cfg, level)
    server_cfg = cfg.get("server")
    if server_cfg is not None and not isinstance(server_cfg, dict):
        # 与 `robot` / `collector` 段同口径：清单已经打完，崩在 `server_cfg.get` 就是一段没有键名的
        # traceback（`server: [1, 2]` 这类写法现场最难看出是哪一段）。
        raise ValueError(f"server 段必须是映射（host / port），实际是 {type(server_cfg).__name__}")
    server_cfg = server_cfg or {}
    host = server_cfg.get("host")
    port = server_cfg.get("port")
    if assembly_mode:
        from robot.assembly_config import build_assembly
        from server.assembly_server import create_assembly_app

        runtime = cfg.get("runtime", {})
        if not isinstance(runtime, dict) or set(runtime) - {"control_hz"}:
            raise ValueError("runtime must contain only control_hz")
        robot = build_assembly(cfg["robot"])
        if "collector" in cfg:
            from robot.dual_arm_capture import DualArmMcapCapture
            from robot.dual_arm_teleop import DualArmTeleopRobot

            if not isinstance(robot, DualArmTeleopRobot):
                raise ValueError("collector is supported only by a dual-arm assembly")
            robot_type = cfg["robot"]["type"].removesuffix("_assembly")
            robot.capture = DualArmMcapCapture(
                robot, cfg["collector"], state_hz=runtime.get("control_hz", 100.0), robot_type=robot_type
            )
        app = create_assembly_app(robot, control_hz=runtime.get("control_hz", 100.0))
    else:
        app = create_app(get_env(cfg), host=host, port=port)
    app.state.host = host
    app.state.port = port
    return app


# uvicorn CLI 入口：`uvicorn server.robot_server:app`（也可 `--factory server.robot_server:build_app`）。
# 惰性构建（PEP 562）：uvicorn 取属性时才建一份并缓存回模块命名空间；直接跑本文件（方式二）也只建一次——
# 若在此处直接 `app = build_app()`，方式二会「先建一份再丢弃、再用 --config 重建第二份」：白读一遍配置、
# 日志打两遍，且丢弃的那份已经建过 robot / collector（将来构造函数里接硬件就会变成双开）。
_APP_LOCK = threading.Lock()  # 首访竞态：两线程同时取 ``app`` 时只能建一份


def __getattr__(name: str):
    if name == "app":
        # 双检：``__getattr__`` 只在属性缺失时被调用，但「查缺失 → 构建 → 写回」之间有窗口，
        # 并发首访会各建一份（真机上等于 robot / collector 双开）。
        with _APP_LOCK:
            app_obj = globals().get("app")
            if app_obj is None:
                app_obj = build_app()
                globals()["app"] = app_obj
        return app_obj
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def main():
    parser = argparse.ArgumentParser(
        description="Robot process server (config-driven, auto-matches robot by robot.type)",
        # 禁止 `--conf` / `--mach` 这类无歧义前缀缩写：argparse 默认会把它们当成 `--config` /
        # `--machine`，于是 `start.sh dual_piper --conf test_robot` 能绕过脚本的「配置名只写一次」
        # 守卫，再由 argparse「取最后一个」静默起成另一台机器人。
        allow_abbrev=False,
    )
    parser.add_argument(
        "--config", default=None, help=f"config file name under config; default: ${ENV_CONFIG_NAME} or test_robot"
    )
    parser.add_argument(
        "--machine",
        default=None,
        help="machine profile name under <root>/config/robot ($MOTRIX_ROBOT_PIPELINE_DIR); "
        f"default: ${ENV_MACHINE}, else the only profile in <root>/config/robot",
    )
    parser.add_argument("--host", default=None, help="override host (default: config server.host or 0.0.0.0)")
    parser.add_argument("--port", type=int, default=None, help="override port (default: config server.port or 8090)")
    args = parser.parse_args()
    # 只建一次：不再复用导入期构建的 app（惰性构建见 __getattr__，导入本模块不再有副作用）
    app_obj = build_app(args.config, args.machine)
    host = args.host or getattr(app_obj.state, "host", None)
    port = args.port or getattr(app_obj.state, "port", None)
    serve(app_obj, host=host, port=port)


if __name__ == "__main__":
    main()
