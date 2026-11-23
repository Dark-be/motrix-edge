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

"""启动概览：终端**卡片**（给人看）+ 一行**摘要**（给日志 / 机器看）。

两条互补规则（同一份信息不在同一处刷两遍）：

- **终端**（``stdout`` 是 tty）：打印卡片——根目录 / 配置 / 日志 / 服务 / 机器人探测目标。用
  ``print`` 而不是 ``debug_print``：它是 UI，不该被日志级别过滤，也不该每行都挂
  ``[INFO][EdgeNode]`` 前缀；
- **非终端**（systemd / ``nohup`` / 管道 / 只看 ``docker logs``）**或**开启了文件日志：改打
  （补打）一行摘要，走 ``debug_print(..., force=True)``（程序输出，不受 ``INFO_LEVEL`` 过滤）——
  这些场景要的是可 grep / 可归档的一行日志，卡片只是噪音。

卡片按**显示宽度**（CJK 双宽）对齐，不按 ``len()``：否则中英混排会把列串开。

两个渲染函数都只吃 :class:`StartupOverview`：字段契约只有一份（不在两处参数表里各写一遍）。
"""

from __future__ import annotations

import unicodedata
from dataclasses import dataclass
from pathlib import Path

from motrix_edge.utils.data_handler import escape_control, stdout_is_tty

# 卡片列宽（**显示宽度**，不是字符数）：标签列 / 分隔线（2 缩进 + 11 + 值，常见 80 列终端不折行）。
_LABEL_WIDTH = 11
_RULE_WIDTH = 48
# 分隔线用 **ASCII** ``-``（East Asian Width ``Na`` = 1 列）。``─`` / ``·`` 这类 ``Ambiguous``
# 字符在把 ambiguous 当双宽的中文终端里会翻倍，分隔线会折行（48 × 2 + 2 = 98 列）。
_RULE_CHAR = "-"


def display_width(text: str) -> int:
    """字符串在终端里占的列数（East Asian 宽 / 全角 = 2，其余 = 1）。

    ``Ambiguous``（``A``）按 1 列算：卡片里这类字符只用在标签文案（``·``），布局锚点（缩进 /
    标签列 / 分隔线）全用 ``W``/``F``/``Na``，两种终端口径下都不会折行。
    """
    return sum(2 if unicodedata.east_asian_width(char) in ("W", "F") else 1 for char in text)


def pad(text: str, width: int) -> str:
    """按显示宽度右侧补空格到 ``width``（已超宽则原样返回，不截断）。"""
    return text + " " * max(0, width - display_width(text))


def show_card() -> bool:
    """是否打印卡片：**只在终端**（管道 / 重定向 / systemd / stdout 关闭走摘要行）。"""
    return stdout_is_tty()


def _display_path(path: str, root: Path) -> str:
    """配置路径的显示形式：在根内 → 相对根的短路径（``config/edge.yml``）；否则原样。

    根外的路径通常是 ``run --config <外部文件>`` 指定的，相对化只会得到一串 ``../..``，
    不如原样给出。
    """
    target = Path(path)
    return str(target.relative_to(root)) if target.is_relative_to(root) else str(target)


@dataclass(frozen=True)
class StartupOverview:
    """启动概览的字段契约（卡片与摘要共用一份）：启动时**实际生效**的上下文。"""

    version: str
    root: str
    config_source: str
    log_level: str
    file_logging: bool
    web_url: str
    adapter_target: str


def startup_card(overview: StartupOverview) -> str:
    """启动卡片文本（纯函数：调用方自行 ``print``，便于测试与复用）。"""
    lines = [
        f"  motrix-edge {overview.version}",
        "  " + _RULE_CHAR * _RULE_WIDTH,
        "  " + pad("根目录", _LABEL_WIDTH) + escape_control(overview.root),
        "  " + pad("配置", _LABEL_WIDTH) + escape_control(_display_path(overview.config_source, Path(overview.root))),
        "  " + pad("日志", _LABEL_WIDTH) + ("logs/" if overview.file_logging else "logs/（文件日志关闭）"),
        "  " + pad("日志级别", _LABEL_WIDTH) + overview.log_level,
        "  " + pad("服务", _LABEL_WIDTH) + escape_control(overview.web_url),
        "  " + pad("机器人", _LABEL_WIDTH) + f"{escape_control(overview.adapter_target)} · 等待绑定",
    ]
    return "\n".join(lines)


def startup_summary(overview: StartupOverview) -> str:
    """一行摘要（非终端 / 有文件日志时用）：``key=value``，便于 grep 与归档。"""
    return (
        f"motrix-edge {overview.version} | root={escape_control(overview.root)} "
        f"| config={escape_control(overview.config_source)} | web={escape_control(overview.web_url)} "
        f"| adapter={escape_control(overview.adapter_target)} | log_level={overview.log_level} "
        f"| file_logging={'on' if overview.file_logging else 'off'}"
    )


__all__ = [
    "StartupOverview",
    "display_width",
    "pad",
    "show_card",
    "startup_card",
    "startup_summary",
]
