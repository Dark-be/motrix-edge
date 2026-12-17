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

"""Discover assembled robots and route component commands through HTTP.

The active discovery path is ``POST /v2/discover``. Robot models and device-specific
operations live in robot-pipeline; Edge only needs the returned component names.
"""

from importlib.metadata import entry_points

import httpx

from motrix_edge.utils.data_handler import debug_print
from motrix_edge.utils.ports import coerce_host, coerce_port, coerce_section, http_url

from .base import (
    CAMERA_PREFIX,
    KEY_ACTION,
    KEY_QPOS,
    Action,
    CaptureStatus,
    DiscoveredRobot,
    HealthStatus,
    RobotAdapter,
)

# entry point group：外部包在此组下注册适配器（名 = 适配器类型）
ADAPTER_EP_GROUP = "motrix_edge.adapters"

# adapter 段缺省（固定端口；机器人进程监听此端口响应 discover）
DEFAULT_DISCOVER_HOST = "127.0.0.1"
DEFAULT_DISCOVER_PORT = 8090


def _adapter_section(cfg: dict | None) -> dict:
    """``adapter`` 段（唯一取法）：缺失 / 留空（``None``）→ ``{}``；非映射 → ``ValueError``。"""
    return coerce_section(coerce_section(cfg, "config").get("adapter"), "adapter")


def resolve_discover_host(cfg: dict | None = None) -> str:
    """``adapter.host`` → 探测主机：**唯一推导点**（端口非法时回退只丢端口、保留这里算出的 host）。

    键缺失 / 空串回落 ``DEFAULT_DISCOVER_HOST``；其它类型（``0`` / ``false`` / 数字）抛
    ``ValueError``——不当成「未配置」静默换成缺省目标。
    """
    return coerce_host(_adapter_section(cfg).get("host"), DEFAULT_DISCOVER_HOST, "adapter.host")


def resolve_discover_target(cfg: dict | None = None) -> tuple[str, int]:
    """``adapter`` 段 → 探测目标 ``(host, port)``：**唯一推导点**（node 探测 / IDLE 日志 /
    ``__main__`` 启动概览共用，缺省值不另写一遍）。

    键缺失 / ``null`` / 空串回落 ``DEFAULT_DISCOVER_*``。端口必须落在 ``1..65535``：这里是
    **HTTP 客户端**的目标端口（拼成 ``http://host:port`` 请求机器人进程的 ``/v1/discover``），
    没有「内核分配」语义，``0`` 只会连 TCP 0 → 永远探测不到。

    非法值一律 ``ValueError``：段不是映射、host 不是字符串（``0`` / ``false`` / 数字）、端口
    浮点 / 布尔 / 越界 / 0 / 非数字——调用方决定是干净退出（启动期）还是回落缺省（周期探测）。

    """
    section = _adapter_section(cfg)
    host = coerce_host(section.get("host"), DEFAULT_DISCOVER_HOST, "adapter.host")
    return host, coerce_port(section.get("port"), "adapter.port", default=DEFAULT_DISCOVER_PORT)


def discover_adapter(
    host: str = DEFAULT_DISCOVER_HOST,
    port: int = DEFAULT_DISCOVER_PORT,
) -> RobotAdapter | None:
    """Discover the assembled robot at the configured endpoint."""
    assembly = _discover_assembly(http_url(host, port))
    return assembly


def _discover_assembly(endpoint: str):
    from motrix_edge.adapter.assembly_client import AssemblyAdapter
    from motrix_edge.adapter.assembly_contract import PATH_ASSEMBLY_DISCOVER

    try:
        with httpx.Client(base_url=endpoint, timeout=1.0) as client:
            response = client.post(PATH_ASSEMBLY_DISCOVER)
            response.raise_for_status()
            manifest = response.json()
        if not isinstance(manifest, dict) or not isinstance(manifest.get("components"), dict):
            return None
        return AssemblyAdapter(endpoint, manifest)
    except Exception:  # noqa: BLE001 探测失败按未上线处理
        return None


def _entry_points() -> dict:
    """读取所有已注册的适配器 entry point：{类型名: EntryPoint}。"""
    return {ep.name: ep for ep in entry_points(group=ADAPTER_EP_GROUP)}


def get_adapter(
    discovered: DiscoveredRobot,
) -> RobotAdapter:
    """工厂：按机器人进程身份的 ``type`` 懒加载并实例化 adapter（**只做实例化**）。

    **发现与实例化分离**：discover 由调用方完成（``discover_adapter`` 发 ``POST
    /v1/discover`` 返回 ``DiscoveredRobot``，含身份与进程自报连接参数）；此处按
    ``discovered.type`` （entry point 名）``load()`` 实例化，并把 discover 解析出的
    ``name`` / ``endpoint`` / ``shm_name`` 传入构造函数——``type`` 由 adapter 类常量
    ``ADAPTER_TYPE`` 确定（实例化类名 = entry point 名），不随 discover 传入；能力由
    adapter **内部类常量**定义，**不接收 Edge 配置**。
    - 仅在被选中时才 import 对应类（连带其硬件 SDK），避免导入 motrix_edge 时因缺少
      未选中适配器的 SDK 而报 ModuleNotFoundError。

    会话根据所需的采集或向量 rollout 接口判断是否可用。
    """
    eps = _entry_points()
    if discovered.type not in eps:
        available = sorted(eps)
        raise ValueError(f"Can't find adapter type '{discovered.type}'. Available types are: {available}")

    adapter_cls = eps[discovered.type].load()  # 此刻才 import，加载该适配器及其 SDK
    # 连接参数取进程自报值（None → 子类类常量回退）：discover 可达即指令可达
    adapter = adapter_cls(
        name=discovered.name,
        endpoint=discovered.endpoint,
        shm_name=discovered.shm_name,
    )
    return adapter


def robot_adapters() -> list:
    """列出已注册的机器人适配器。

    列出全部（**不触发类加载**，供 adapters list / health）。

    返回 [(type, class_name, module), ...]，保持注册顺序。
    """
    return [(ep.name, ep.attr, ep.module) for ep in entry_points(group=ADAPTER_EP_GROUP)]


def adapter_classes():
    """遍历**已注册且可导入**的 adapter 类（不实例化：无副作用、不触 SDK / 共享内存）。"""
    for ep in entry_points(group=ADAPTER_EP_GROUP):
        try:
            yield ep.load()  # 只取类：不实例化
        except Exception:  # noqa: BLE001 缺失 SDK / 导入失败 → 跳过，不中断
            continue


__all__ = [
    "ADAPTER_EP_GROUP",
    "CAMERA_PREFIX",
    "KEY_ACTION",
    "KEY_QPOS",
    "Action",
    "CaptureStatus",
    "DiscoveredRobot",
    "HealthStatus",
    "RobotAdapter",
    "adapter_classes",
    "discover_adapter",
    "get_adapter",
    "resolve_discover_host",
    "resolve_discover_target",
    "robot_adapters",
]
