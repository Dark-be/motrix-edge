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

"""配置端口校验（``utils/ports.coerce_port``）：``adapter.port`` / ``server.port`` 共用同一口径。"""

import pytest

from motrix_edge.utils.ports import coerce_host, coerce_port, coerce_section, http_url


@pytest.mark.parametrize(("raw", "expected"), [(8090, 8090), ("8090", 8090), (1, 1), (65535, 65535)])
def test_coerce_port_accepts_int_and_decimal_string(raw, expected):
    assert coerce_port(raw, "x.port") == expected


@pytest.mark.parametrize(
    "raw",
    [0, -1, 65536, 8090.9, "8090.9", True, False, "abc", None, [8090], " 8090 ", "8_090", "８０９０", "+8090"],
)
def test_coerce_port_rejects_truncation_and_out_of_range(raw):
    """浮点 / 布尔 / 越界 / 非数字都不静默截断（``int(8090.9)`` / ``int(True)`` 是静默错误）。"""
    with pytest.raises(ValueError, match=r"x\.port"):
        coerce_port(raw, "x.port")


@pytest.mark.parametrize(
    ("host", "port", "expected"),
    [
        ("127.0.0.1", 8090, "http://127.0.0.1:8090"),
        ("0.0.0.0", 8000, "http://0.0.0.0:8000"),
        ("::1", 8090, "http://[::1]:8090"),  # IPv6 字面量必须带方括号
        ("[::1]", 8090, "http://[::1]:8090"),  # 已带括号不重复加
        ("fe80::1%eth0", 8090, "http://[fe80::1%eth0]:8090"),  # zone id
    ],
)
def test_http_url_formats_ipv6_literals(host, port, expected):
    """启动概览与 discover 共用同一 URL 渲染：IPv6 必须是 ``http://[::1]:port``。"""
    assert http_url(host, port) == expected


@pytest.mark.parametrize(("raw", "expected"), [("10.0.0.5", "10.0.0.5"), ("::1", "::1")])
def test_coerce_host_accepts_strings(raw, expected):
    assert coerce_host(raw, "127.0.0.1", "x.host") == expected


@pytest.mark.parametrize("raw", [None, ""])
def test_coerce_host_falls_back_only_for_missing_or_empty(raw):
    assert coerce_host(raw, "127.0.0.1", "x.host") == "127.0.0.1"


@pytest.mark.parametrize("raw", [0, 1, False, True, 8080, ["h"], {"h": 1}])
def test_coerce_host_rejects_non_string_types(raw):
    """``0`` / ``false`` / 数字不是「未配置」——truthy 回落会静默换掉监听 / 探测目标。"""
    with pytest.raises(ValueError, match=r"x\.host"):
        coerce_host(raw, "127.0.0.1", "x.host")


def test_coerce_section_accepts_mapping_and_treats_none_or_empty_as_empty():
    assert coerce_section(None, "x") == {}
    assert coerce_section("", "x") == {}  # 空串与 null 同义（与 host / port 的「留空」口径一致）
    assert coerce_section({"a": 1}, "x") == {"a": 1}


@pytest.mark.parametrize("raw", [False, 0, [], "s"])
def test_coerce_section_rejects_non_mapping(raw):
    with pytest.raises(ValueError, match="x 必须是映射"):
        coerce_section(raw, "x")


def test_coerce_port_empty_falls_back_to_default_when_given():
    """「空值回落」收敛在 utils/ports：给 ``default`` 时 None / "" 回落，未给仍是错误。"""
    assert coerce_port(None, "x.port", default=8000) == 8000
    assert coerce_port("", "x.port", default=8090) == 8090
    with pytest.raises(ValueError, match=r"x\.port"):
        coerce_port(None, "x.port")
