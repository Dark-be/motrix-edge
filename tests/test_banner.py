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

"""启动概览（``utils/banner``）：卡片内容 / 列对齐 / 一行摘要 / tty 判定。

钉住三件事：**卡片只在终端打**（管道走摘要行）、**配置路径相对根显示**（可读）、
**列按显示宽度对齐**（CJK 双宽，不按 ``len()``）。
"""

from __future__ import annotations

import sys
import unicodedata
from dataclasses import replace
from pathlib import Path

import pytest

from motrix_edge.utils.banner import (
    StartupOverview,
    display_width,
    pad,
    show_card,
    startup_card,
    startup_summary,
)

_OVERVIEW = StartupOverview(
    version="0.1.0",
    root="/root/workspace/motrix-edge",
    config_source="/root/workspace/motrix-edge/config/edge.yml",
    log_level="INFO",
    file_logging=False,
    web_url="http://0.0.0.0:8000",
    adapter_target="http://127.0.0.1:8090",
)


def test_card_shows_root_relative_config_and_services():
    """卡片给出根目录、**相对根**的配置短路径、服务与机器人地址。"""
    card = startup_card(_OVERVIEW)

    assert "motrix-edge 0.1.0" in card
    assert pad("根目录", 11) + "/root/workspace/motrix-edge" in card
    assert pad("配置", 11) + "config/edge.yml" in card  # 相对根，不打印一长串绝对路径
    assert "http://0.0.0.0:8000" in card
    assert "http://127.0.0.1:8090" in card


def test_card_keeps_config_path_outside_root():
    """``run --config <外部文件>``（根外）原样显示——相对化只会得到一串 ``../``。"""
    card = startup_card(replace(_OVERVIEW, config_source="/etc/motrix-edge/edge.yml"))

    assert "/etc/motrix-edge/edge.yml" in card


def test_card_marks_file_logging_state():
    """文件日志开关在卡片里可见（关闭时明说，避免以为日志写在别处）。"""
    off = startup_card(_OVERVIEW)
    on = startup_card(replace(_OVERVIEW, file_logging=True))

    assert "logs/（文件日志关闭）" in off
    assert "文件日志关闭" not in on


def _terminal_width(line: str, ambiguous: int) -> int:
    """**独立于实现**的宽度口径：``ambiguous`` 指定 ``East Asian Width == A`` 算几列。

    中文终端有把 ambiguous 当双宽的，也有当单宽的——卡片必须在两种口径下都不折行，所以断言走
    这里而不是 ``display_width``（后者与实现同源，写错了也自证通过）。
    """
    return sum(
        ambiguous
        if unicodedata.east_asian_width(char) == "A"
        else 2
        if unicodedata.east_asian_width(char) in ("W", "F")
        else 1
        for char in line
    )


@pytest.mark.parametrize("ambiguous", [1, 2], ids=["ambiguous-narrow", "ambiguous-wide"])
def test_card_fits_in_80_columns(ambiguous):
    """卡片每行都要 ≤ 78 列（两种 ambiguous 口径都算）：否则分隔线在中文终端折行。

    回归：分隔线曾用 ``─``（Ambiguous），按双宽算 2 + 48×2 = 98 列，必然折行；且旧断言用
    ``display_width`` 自证，缺陷存在时测试仍绿。
    """
    for line in startup_card(_OVERVIEW).splitlines():
        assert _terminal_width(line, ambiguous) <= 78, (line, _terminal_width(line, ambiguous))


def test_display_width_counts_cjk_as_two():
    """显示宽度：CJK 算 2 列（``len()`` 会把 ``日志级别`` 算成 4 → 串列）。"""
    assert display_width("日志级别") == 8
    assert display_width("INFO") == 4


def test_pad_pads_by_display_width_and_never_truncates():
    assert display_width(pad("日志", 11)) == 11
    assert pad("已超出宽度", 2) == "已超出宽度"


def test_summary_is_single_line_with_key_values():
    """摘要行：单行、``key=value``（可 grep / 归档），与卡片同一份信息。"""
    line = startup_summary(_OVERVIEW)

    assert "\n" not in line
    assert "root=/root/workspace/motrix-edge" in line
    assert "config=/root/workspace/motrix-edge/config/edge.yml" in line
    assert "file_logging=off" in line


def test_show_card_follows_tty(monkeypatch):
    """卡片只在终端打：重定向 / 管道 / systemd 一律走摘要行。"""
    monkeypatch.setattr(sys.stdout, "isatty", lambda: True, raising=False)
    assert show_card() is True

    monkeypatch.setattr(sys.stdout, "isatty", lambda: False, raising=False)
    assert show_card() is False


def test_relative_config_display_uses_path_arithmetic():
    """相对化用 ``Path.relative_to``（不靠字符串前缀匹配，避免 ``…/motrix-edge-2`` 误判）。"""
    card = startup_card(replace(_OVERVIEW, root="/repo", config_source="/repo-2/config/edge.yml"))

    assert "/repo-2/config/edge.yml" in card
    assert Path("/repo-2/config/edge.yml").is_relative_to(Path("/repo")) is False  # 与实现同一判据


def test_card_and_summary_escape_control_chars_from_config_values():
    """外部配置值（路径 / host）里的换行与 ANSI 转义不能撕开单行摘要或卡片布局。

    回归：``--config`` / ``MOTRIX_EDGE_DIR`` / YAML 的 host 都是外部输入，直接插值会让摘要变成
    多行、并在非终端输出里混进控制字符。
    """
    evil = replace(
        _OVERVIEW,
        root="/root\npath",
        config_source="/etc/x\x1b[31m/edge.yml",  # 根外 → 原样显示，再被转义
        web_url="http://h\x1b:8000",
        adapter_target="http://h\n:8090",
    )

    line = startup_summary(evil)
    card = startup_card(evil)

    assert "\n" not in line and "\x1b" not in line
    assert "\\n" in line and "\\x1b" in line
    assert "\x1b" not in card
    assert len(card.splitlines()) == 8  # 换行被转义，卡片仍是固定 8 行


def test_show_card_false_when_stdout_closed(monkeypatch):
    """fd 1 关闭（``sys.stdout is None``）→ 走摘要分支，不能抛 AttributeError。"""
    monkeypatch.setattr("sys.stdout", None)
    assert show_card() is False
