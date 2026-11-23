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

import datetime
import os
import sys

import numpy as np

from motrix_edge.config import get_log_dir

# 环境变量名（单点定义：与 robot-pipeline 侧同名，读取方 / 写入方共用，避免字面量散落
# 漂移）。产品变量统一 ``MOTRIX_EDGE_`` 前缀，隔离同机其他 Motrix 产品。
# 只留**文件日志开关**：日志级别是配置项（``edge.yml`` 的 ``INFO_LEVEL``），刻意不设环境变量
# ——多一个开关就会有人用，就会静默盖掉 yml（容器里最难查）。
ENV_LOG_FILE = "MOTRIX_EDGE_LOG_FILE"

# 日志级别（与 robot-pipeline 侧同一套语义）：``_LOG_LEVEL`` 由 ``set_log_level`` 在启动时
# 解析一次，``debug_print`` 只读它——**不借 ``os.environ`` 传递配置**（否则会继承给子进程、
# 也可能被第三方库读到）。
DEFAULT_LOG_LEVEL = "INFO"
LOG_LEVELS = {"DEBUG": 10, "INFO": 20, "WARNING": 30, "ERROR": 40}
_LOG_LEVEL: str = DEFAULT_LOG_LEVEL

# 终端着色（只在 tty）：重定向 / 管道 / 日志采集里带 ANSI 转义会把内容弄脏（grep / diff / 看板都受影响）。
_COLORS = {"DEBUG": "\033[94m", "INFO": "\033[92m", "WARNING": "\033[93m", "ERROR": "\033[91m"}
_ENDC = "\033[0m"


def stdout_is_tty() -> bool:
    """``sys.stdout`` 是否终端：**唯一判据**（着色 / 启动卡片共用）。

    fd 1 被关闭启动（``motrix-edge run 1>&-`` / 无控制台的服务进程）时 CPython 把 ``sys.stdout``
    置为 ``None``——按非终端处理（``print`` 此时是静默 no-op，文件日志照写）。
    """
    return sys.stdout is not None and sys.stdout.isatty()


def _colorize(text: str, level: str) -> str:
    """按级别给终端文本上色；**非终端（含 ``sys.stdout is None``）原样返回**。"""
    if not stdout_is_tty():
        return text
    return f"{_COLORS.get(level.upper(), '')}{text}{_ENDC}"


def escape_control(value: str) -> str:
    """外部可控文本（配置路径 / host / discover 自报名）→ 单行安全文本。

    可能含换行（会撕开「一行」契约、伪造日志行）或 ANSI 控制序列（非终端输出里混进转义符，
    破坏 grep / 看板）。控制字符一律转成可见转义（``\n`` → ``\\n``、ESC → ``\\x1b``），
    可打印字符（含 CJK）原样保留。启动卡片 / 摘要与节点状态日志共用本口径。
    """
    return "".join(char if char.isprintable() else char.encode("unicode_escape").decode("ascii") for char in value)


# 展示用数值精度（日志 / HTTP 回执 / 网页）：真机动作、qpos 等浮点一律保留 3 位小数，
# 避免出现 ``-0.06196591258049011`` 这种无意义的长尾数（人看、日志和前端都变清爽）。
# **仅用于对外展示**：推理、控制、录制等内部链路仍用全精度。
DISPLAY_FLOAT_DIGITS = 3

# 进程内缓存日志文件路径：首次 debug_print 时确定（含时间戳），之后固定复用——
# 避免每次写日志都重新 makedirs + 生成新文件名（旧实现跨秒产生海量日志文件）。
_LOG_FILE: str | None = None


def file_log_enabled() -> bool:
    """文件日志开关（环境变量 ``MOTRIX_EDGE_LOG_FILE``，**缺省关闭**，防长期运行塞满磁盘）。

    单点定义：``debug_print``（``logs/log_*.txt``）与 uvicorn 日志
    （``utils/logging.uvicorn_log_config``，``logs/uvicorn.log``）共用本函数，
    避免同一个开关在两处各判一次（口径漂移 / 求值时机不同）。终端打印不受影响。
    """
    return os.getenv(ENV_LOG_FILE, "0").strip().lower() in {"1", "true", "yes", "on"}


def set_log_level(configured: str | None = None) -> str:
    """解析并设置进程内日志级别，返回生效值（启动时调用一次）。

    唯一来源是 ``configured``（``edge.yml`` 的 ``INFO_LEVEL``）：不设 / 值非法 → ``"INFO"``。
    **只写模块级 ``_LOG_LEVEL``，不写 ``os.environ``**：配置不该借进程环境传递
    （会继承给子进程、也可能被其他库读到）。
    """
    global _LOG_LEVEL
    level = (configured or DEFAULT_LOG_LEVEL).upper()
    _LOG_LEVEL = level if level in LOG_LEVELS else DEFAULT_LOG_LEVEL
    return _LOG_LEVEL


def _get_log_file() -> str:
    global _LOG_FILE
    if _LOG_FILE is None:
        log_dir = get_log_dir()
        os.makedirs(log_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        _LOG_FILE = os.path.join(log_dir, f"log_{timestamp}.txt")
    return _LOG_FILE


def round_floats(value, ndigits=DISPLAY_FLOAT_DIGITS):
    """递归把浮点数四舍五入到 ``ndigits`` 位，得到**可 JSON 化**的展示值。

    - ``ndarray`` / ``list`` / ``tuple`` → list（元素递归）；``dict`` → dict（值递归）；
    - ``int`` / ``bool`` / ``str`` / ``None`` 原样返回（bool 是 int 子类，先判）；
    - ``-0.0`` 归零，避免日志/回执里出现无意义的负零。
    """
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, (float, np.floating)):
        rounded = round(float(value), ndigits)
        return 0.0 if rounded == 0 else rounded
    if isinstance(value, np.ndarray):
        return [round_floats(v, ndigits) for v in value.reshape(-1)]
    if isinstance(value, dict):
        return {key: round_floats(item, ndigits) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [round_floats(item, ndigits) for item in value]
    return value


def debug_print(name, info, level="INFO", end="\n", flush=True, force=False):
    """按级别过滤后输出并（可选）写日志文件。

    ``force=True`` 跳过**控制台**级别过滤（用于启动概览这类属于「程序输出」而非日志的记录）；
    文件写入条件不变（INFO 及以上 + 文件日志开关）。
    """
    if level.upper() not in LOG_LEVELS:
        debug_print("DEBUG_PRINT", f"level setting error : {level}", "ERROR")
        return
    if not force and LOG_LEVELS[level.upper()] < LOG_LEVELS.get(_LOG_LEVEL, 20):
        return

    msg = f"[{level}][{name}] {info}"
    print(_colorize(msg, level), end=end, flush=flush)

    # 写入日志文件（INFO 及以上；MOTRIX_EDGE_LOG_FILE=0 关闭文件写入）
    if LOG_LEVELS[level.upper()] >= 20 and file_log_enabled():
        log_file_path = _get_log_file()
        timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        try:
            with open(log_file_path, "a", encoding="utf-8") as f:
                f.write(f"[{timestamp}]{msg}\n")
        except Exception as e:
            print(_colorize(f"[ERROR][DEBUG_PRINT] Failed to write log to file: {e}", "ERROR"), end=end, flush=flush)
