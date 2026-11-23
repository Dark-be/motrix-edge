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

"""配置里的 ``host`` / ``port`` / 配置段：**唯一校验口径** + HTTP URL 渲染。

- :func:`coerce_port`：``1..65535`` 的整数，**不静默截断**（``adapter.port`` / ``server.port`` 共用，
  避免两处判据分叉：``int()`` 会把 ``8000.9`` 截成 ``8000``、把 ``True`` 当成 ``1``）；
- :func:`coerce_host` / :func:`coerce_section`：``None`` / 空串才是「未配置」；其它类型
  （``0`` / ``false`` / 数字 host）一律 ``ValueError``，不靠 truthy 判断把非法值静默换成缺省；
- :func:`http_url`：``host:port`` → 可连接 URL（IPv6 字面量补方括号），启动概览与
  ``discover_adapter`` 共用，保证「展示的地址」就是「实际请求的地址」。
"""

from __future__ import annotations


def coerce_section(raw: object, key: str) -> dict:
    """配置段 → ``dict``：``None`` / ``""``（段留空）→ ``{}``；非映射（``false`` / 列表 / 标量）→
    ``ValueError``。空串与 ``None`` 同义，和 host / port 的「留空」口径一致。"""
    if raw is None or raw == "":
        return {}
    if not isinstance(raw, dict):
        raise ValueError(f"{key} 必须是映射（当前 {raw!r}）")
    return raw


def coerce_host(raw: object, default: str, key: str) -> str:
    """配置 host → 字符串：``None`` / ``""`` 回落 ``default``；非字符串 → ``ValueError``。

    **不用 truthy 判断**：``0`` / ``false`` 不是「未配置」，当成缺省会把监听 / 探测目标静默换成
    另一个地址（``0.0.0.0`` 甚至扩大暴露面）。
    """
    if raw is None or raw == "":
        return default
    if not isinstance(raw, str):
        raise ValueError(f"{key} 必须是字符串（当前 {raw!r}）")
    return raw


def coerce_port(raw: object, key: str, default: int | None = None) -> int:
    """配置值 → 端口整数（``1..65535``）；失败抛 ``ValueError``，错误消息点名配置键 ``key``。

    ``None`` / ``""``（配置留空）在给了 ``default`` 时回落该值——「空值回落」语义只在
    :mod:`utils.ports` 一处实现，``server.port`` / ``adapter.port`` 不再各写一份。只接受 ``int``
    与**ASCII 十进制**字符串（YAML 里带引号的端口）；``bool`` / 浮点 / 其它类型 / 带空白 / 下划线 /
    全角数字等 ``int()`` 会“宽容解析”的字符串 / 越界（含 ``0``）一律拒绝。
    """
    if raw is None or raw == "":
        if default is None:
            raise ValueError(f"{key} 必须是整数（当前 {raw!r}）")
        return default
    if isinstance(raw, bool) or not isinstance(raw, (int, str)):
        raise ValueError(f"{key} 必须是整数（当前 {raw!r}）")
    if isinstance(raw, str) and not (raw.isascii() and raw.isdecimal()):
        # 挡住 int() 的“宽容解析”：``" 8000 "`` / ``"8_000"`` / 全角 ``"８０００"`` / ``"+8000"``
        raise ValueError(f"{key} 必须是十进制整数（当前 {raw!r}）")
    port = int(raw)
    if not 1 <= port <= 65535:
        raise ValueError(f"{key} 必须在 1..65535（当前 {raw!r}）")
    return port


def http_url(host: str, port: int) -> str:
    """``host:port`` → ``http://host:port``；IPv6 字面量（含 ``:``）必须加方括号。

    ``http://::1:8090`` 不是合法 URL authority（会解析失败 / httpx 抛错），必须写成
    ``http://[::1]:8090``；已带方括号的 host 不重复加。
    """
    if ":" in host and not host.startswith("["):
        host = f"[{host}]"
    return f"http://{host}:{port}"


__all__ = ["coerce_host", "coerce_port", "coerce_section", "http_url"]
