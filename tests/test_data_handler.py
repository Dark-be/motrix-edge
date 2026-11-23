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

"""展示用数值精度（``round_floats``）：日志 / HTTP 回执 / 网页统一 3 位小数。

只影响对外展示值，内部推理 / 控制链路仍用全精度（见 ``utils/data_handler.py``）。
"""

import numpy as np
import pytest

from motrix_edge.utils.data_handler import DISPLAY_FLOAT_DIGITS, debug_print, round_floats


def test_round_floats_nested_and_arrays():
    """ndarray / list / dict 递归取整为可 JSON 化的值。"""
    assert round_floats(np.array([0.123456789, 1.987654321])) == [0.123, 1.988]
    assert round_floats([0.1, [0.23456789]]) == [0.1, [0.235]]
    assert round_floats({"a": np.array([0.00049]), "b": 3}) == {"a": [0.0], "b": 3}


def test_round_floats_passthrough_and_edge_cases():
    """非浮点原样返回；NaN / Inf 保持（inf 不能取整）；负零归零。"""
    assert round_floats(None) is None
    assert round_floats(True) is True  # bool 是 int 子类：不能被当成 1 输出
    assert round_floats(7) == 7
    assert round_floats("1.23456") == "1.23456"
    assert round_floats(-0.0004) == 0.0  # -0.0 → 0.0（日志里不出现 -0.0）
    assert round_floats(float("inf")) == float("inf")


def test_display_digits_default_is_three():
    """默认展示精度 = 3 位小数（改这里等于改全局日志 / 网页口径）。"""
    assert DISPLAY_FLOAT_DIGITS == 3
    with pytest.raises(TypeError):
        round_floats(np.array([1.23456]), "3")  # ndigits 必须是整数


# ---------------------------------------------------------------------------
# 终端着色（只在 tty；重定向 / 管道不带 ANSI）
# ---------------------------------------------------------------------------


def test_debug_print_colors_only_on_tty(monkeypatch, capsys):
    """tty 带 ANSI；重定向 / 管道原样（grep / 看板不被转义符污染）。"""
    from motrix_edge.utils.data_handler import set_log_level

    set_log_level("DEBUG")
    try:
        monkeypatch.setattr("sys.stdout.isatty", lambda: False, raising=False)
        debug_print("T", "plain", "INFO")
        plain = capsys.readouterr().out
        assert "\033[" not in plain and "plain" in plain

        monkeypatch.setattr("sys.stdout.isatty", lambda: True, raising=False)
        debug_print("T", "color", "INFO")
        colored = capsys.readouterr().out
        assert "\033[92m" in colored and "\033[0m" in colored
    finally:
        set_log_level("INFO")  # 复原模块级状态


def test_escape_control_keeps_printable_and_escapes_control_chars():
    """控制字符（换行 / ANSI）转成可见转义，可打印字符（含 CJK）原样保留。"""
    from motrix_edge.utils.data_handler import escape_control

    assert escape_control("日志/edge.yml") == "日志/edge.yml"
    assert escape_control("a\nb\x1b[31m") == "a\\nb\\x1b[31m"


def test_debug_print_force_bypasses_console_level_filter(monkeypatch, capsys):
    """``force=True`` 跳过控制台级别过滤（启动摘要这类程序输出），普通 INFO 仍被 ERROR 级别过滤。"""
    from motrix_edge.utils.data_handler import set_log_level

    set_log_level("ERROR")
    try:
        debug_print("T", "filtered", "INFO")
        assert "filtered" not in capsys.readouterr().out
        debug_print("T", "forced", "INFO", force=True)
        assert "forced" in capsys.readouterr().out
    finally:
        set_log_level("INFO")


def test_stdout_is_tty_handles_closed_stdout(monkeypatch):
    """``sys.stdout is None``（fd 1 关闭）按非终端处理——不能抛 AttributeError。"""
    from motrix_edge.utils.data_handler import stdout_is_tty

    monkeypatch.setattr("sys.stdout", None)
    assert stdout_is_tty() is False


def test_debug_print_survives_closed_stdout(monkeypatch):
    """回归：``_colorize`` 曾在 ``sys.stdout is None`` 时崩（base 的 ``print`` 是静默 no-op）。"""
    from motrix_edge.utils.data_handler import set_log_level

    set_log_level("DEBUG")
    try:
        monkeypatch.setattr("sys.stdout", None)
        debug_print("T", "no console")  # 不抛
    finally:
        set_log_level("INFO")
