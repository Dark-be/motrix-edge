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

"""命令参数解析（CLI 文本与 HTTP 原生值都接受）。

每个解析函数只做**形状与类型**归一，缺失 / 非法一律抛 ``ValueError``（命令处理器回执
``rejected``，不崩溃）；HTTP 侧 ``params`` 是原生 JSON 值（``parse_bool`` 收 ``False`` /
``parse_meta`` 收 dict），CLI 侧是文本 —— 两端共用同一实现。
"""

import json
import math
import re

from motrix_edge.adapter.http_contract import TELEOP_MODES

from .core import SOURCE_HTTP

_CLI_LIST_SEPARATORS = (",", "，", ";", "；", "、", "|")


def parse_action(raw) -> list[float]:
    """解析 ``robot execute`` 的 action 位置参数：数字列表 → ``list[float]``。

    HTTP 原生值必须是扁平数字数组；CLI 文本兼容一层方 / 圆括号、空白、**中英文逗号**、
    分号、顿号分隔（如 ``[0, 0, 0]``、``0,0,0``、``1，1，1``（全角逗号，中文输入法）、
    ``0 0 0``、``0;0;0``）。缺失 / 非法 → ``ValueError``（命令处理器回执 rejected，不崩溃）。
    """
    if isinstance(raw, list):
        if not raw:
            raise ValueError("robot execute requires a nonempty action")
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) for value in raw):
            raise ValueError("action must be a flat list of numbers")
        try:
            action = [float(value) for value in raw]
        except OverflowError:
            raise ValueError("action values must be finite numbers") from None
        if not all(math.isfinite(value) for value in action):
            raise ValueError("action values must be finite numbers")
        return action
    if not isinstance(raw, str):
        raise ValueError("action must be a flat list of numbers or CLI numeric text")

    text = raw.strip()
    if not text:
        raise ValueError("robot execute requires a nonempty action")
    if text[0] in "[(":
        closing = "]" if text[0] == "[" else ")"
        if not text.endswith(closing):
            raise ValueError(f"invalid action: {raw!r}")
        text = text[1:-1].strip()
        if not text:
            raise ValueError("robot execute requires a nonempty action")
    # 统一分隔符：全角逗号 / 分号 / 顿号 / 竖线 → 空格（容忍中文输入法）
    for sep in _CLI_LIST_SEPARATORS:
        text = text.replace(sep, " ")
    tokens = text.split()
    if not tokens:
        raise ValueError("robot execute requires a nonempty action")
    try:
        action = [float(tok) for tok in tokens]
    except (OverflowError, ValueError):
        raise ValueError(f"invalid action: {raw!r}") from None
    if not all(math.isfinite(value) for value in action):
        raise ValueError("action values must be finite numbers")
    return action


def reject_legacy_qpos(params) -> None:
    """显式拒绝已改名的 ``qpos``，避免非 joint 动作被误解。"""
    if params and "qpos" in params:
        raise ValueError("qpos is renamed to action")


def parse_layout(raw) -> str:
    """解析显式 ``robot execute`` 布局字符串。"""
    if not isinstance(raw, str):
        raise ValueError(f"invalid layout: {raw!r} (expect a string)")
    text = raw.strip().lower()
    if not text:
        raise ValueError("invalid layout: empty value (omit layout to use the adapter default)")
    segments = text.split("+")
    if any(re.fullmatch(r"[a-z][a-z0-9_]*", segment) is None for segment in segments):
        raise ValueError(f"invalid layout: {raw!r} (expect segments joined by '+')")
    if len(set(segments)) != len(segments):
        raise ValueError(f"invalid layout: {raw!r} (duplicate segment)")
    return text


def reject_legacy_action_space(params) -> None:
    """显式拒绝旧 ``action_space`` 键，避免同维布局静默错配。"""
    if params and "action_space" in params:
        raise ValueError("action_space is renamed to layout")


def parse_arms(raw) -> list[str]:
    """解析显式臂作用域；接受 JSON 数组、原生数组或逗号分隔字符串。"""
    if raw is None:
        raise ValueError("arms must be a nonempty list (omit arms to use the adapter default)")
    values = raw
    if isinstance(raw, str):
        text = raw.strip()
        if text.startswith("["):
            try:
                values = json.loads(text)
            except json.JSONDecodeError:
                raise ValueError(f"invalid arms: {raw!r}") from None
        else:
            for sep in _CLI_LIST_SEPARATORS:
                text = text.replace(sep, ",")
            values = [part.strip() for part in text.split(",")]
    if not isinstance(values, list) or not values:
        raise ValueError("arms must be a nonempty list")
    if any(not isinstance(arm, str) or not arm.strip() for arm in values):
        raise ValueError("arms must contain nonempty string names")
    arms = [arm.strip() for arm in values]
    if len(set(arms)) != len(arms):
        raise ValueError("arms must contain unique names")
    return arms


def parse_execute_params(
    params: dict, *, source: str | None = None
) -> tuple[list[float], str | None, list[str] | None]:
    """解析 ``robot execute`` 参数，并按命令来源约束传输形状。"""
    reject_legacy_qpos(params)
    reject_legacy_action_space(params)

    raw_action = params.get("action")
    if source == SOURCE_HTTP and not isinstance(raw_action, list):
        raise ValueError("HTTP action must be a nonempty flat list of numbers")
    action = parse_action(raw_action)

    layout = parse_layout(params["layout"]) if "layout" in params else None

    arms = None
    if "arms" in params:
        raw_arms = params["arms"]
        if source == SOURCE_HTTP and not isinstance(raw_arms, list):
            raise ValueError("HTTP arms must be a nonempty list of unique names")
        arms = parse_arms(raw_arms)
    return action, layout, arms


def parse_bool(raw) -> bool:
    """解析布尔参数（``true/false``、``1/0``、``yes/no``、``on/off``）→ ``bool``。

    缺失 / 非法 → ``ValueError``（命令处理器回执 rejected，不崩溃）。

    ``raw`` 为真正的 ``bool`` / 数字（``POST /v1/commands`` 的 ``params`` 是 JSON 值，
    如 ``{"enabled": false}``）时直接取其真值：**``False`` / ``0`` 是合法取值**，
    不能按 falsy 当成缺失（否则「能开不能关」）。
    """
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, (int, float)) and raw in (0, 1):
        return bool(raw)
    text = str("" if raw is None else raw).strip().lower()
    if text in ("true", "1", "yes", "on"):
        return True
    if text in ("false", "0", "no", "off"):
        return False
    raise ValueError(f"invalid boolean: {raw!r}")


def parse_teleop_mode(raw) -> str | None:
    """解析 ``robot teleop`` 的可选模式参数 → ``absolute`` / ``delta`` / ``None``。

    - 缺失 / 空 → ``None``：不指定模式（进程侧缺省 ``absolute``，与旧调用方等价）；
    - ``absolute`` → 主臂绝对位姿直连从臂 target（示教采集）；
    - ``delta`` → **人工接管**：以接管瞬间的主 / 从位姿为锚点、只叠加主臂增量（从臂不突变）；
    - 非法 → ``ValueError``（命令处理器回执 rejected，不崩溃）。

    取值单点定义在 ``motrix_edge.adapter.http_contract``（``TELEOP_MODES``，与 /v1/teleop 契约同源）。
    """
    if raw is None or (isinstance(raw, str) and not raw.strip()):
        return None
    text = str(raw).strip().lower()
    if text not in TELEOP_MODES:
        raise ValueError(f"invalid teleop mode: {raw!r} (expect {'|'.join(TELEOP_MODES)})")
    return text


def parse_teleop_follow(raw_space, raw_axes) -> tuple[str | None, list[str] | None]:
    """解析可选 Pose 遥操作空间与轴白名单。"""
    from motrix_edge.adapter.http_contract import TELEOP_FOLLOW_SPACES, TELEOP_POSE_AXES

    space = None if raw_space is None or not str(raw_space).strip() else str(raw_space).strip().lower()
    if space is not None and space not in TELEOP_FOLLOW_SPACES:
        raise ValueError(f"invalid teleop follow_space: {raw_space!r} (expect {'|'.join(TELEOP_FOLLOW_SPACES)})")
    if raw_axes is None:
        return space, None
    if space != "pose":
        raise ValueError("follow_axes is only valid when follow_space='pose'")
    if not isinstance(raw_axes, list):
        raise ValueError("follow_axes must be a nonempty list")
    axes = [str(axis).strip().lower() for axis in raw_axes]
    if not axes or any(axis not in TELEOP_POSE_AXES for axis in axes) or len(set(axes)) != len(axes):
        raise ValueError(f"follow_axes must be a nonempty unique subset of {list(TELEOP_POSE_AXES)}")
    return space, axes


ROLLOUT_MODE_SINGLE = "single"  # 单步推理（infer rollout）
ROLLOUT_MODE_CHUNK = "chunk"  # 执行一个 RTC execution 段后自动回 READY
ROLLOUT_MODE_CONTINUOUS = "continuous"  # 持续推理（直到 infer rollout stop / session quit / estop）


def parse_rollout_mode(raw) -> str:
    """解析 ``infer rollout`` 参数 → 模式（``single`` 单步 / ``continuous`` 持续）。

    - 空 / ``"1"`` → ``single``：单步推理（一次 观测 → 推理 → 动作 闭环）；
    - ``"continuous"`` → ``continuous``：持续推理（启动即回执，直到 ``infer rollout
      stop`` / session quit / estop）；
    - 数字 ``>1`` → ``ValueError``（**多步推理已取消**：改用单步 / 持续 + ``capture
      episode start/end`` 录制 rollout 回合，见 wiki/design/motrix_edge_session.md）；
    - ``"drain"`` → ``ValueError``（**缓存推理已取消**：动作块只作策略内部缓存，
      不再提供「只消费缓存块」的命令模式）。
    非法 → ``ValueError``（命令处理器回执 rejected，不崩溃）。
    """
    text = str("" if raw is None else raw).strip().lower()
    if text in ("", "1"):
        return ROLLOUT_MODE_SINGLE
    if text in (ROLLOUT_MODE_CHUNK, ROLLOUT_MODE_CONTINUOUS):
        return text
    if text == "drain":
        raise ValueError("rollout drain mode removed: use capture episode start/end to record a rollout")
    if text.isdigit():
        count = int(text)
        if count > 1:
            raise ValueError(f"multi-step rollout removed: use single-step or continuous (got {raw!r})")
        raise ValueError(f"invalid rollout: {raw!r}")
    raise ValueError(f"invalid rollout: {raw!r}")


def parse_meta(raw, what: str = "capture sync") -> dict:
    """解析 JSON 对象参数（``capture sync --meta`` / ``infer rtc set`` / ``infer config set``）。

    ``raw`` 已经是 ``dict`` 时原样返回 —— HTTP 端点直接提交 JSON 对象（``POST /v1/infers/rtc``
    的 body、``POST /v1/commands`` 的 ``params``），与 ``parse_bool`` 同理：**同一条命令在
    CLI（文本）与 HTTP（原生值）下都可用**，路由层不必再做 ``json.dumps``。为字符串时按
    JSON 对象解析。``what`` 仅用于错误信息（默认 ``capture sync``）。
    缺失 / 非法 / 非对象 JSON → ``ValueError``（命令处理器回执 rejected，不崩溃）。
    """
    if isinstance(raw, dict):
        return raw
    text = str(raw or "").strip()
    if not text:
        raise ValueError(f"{what} requires a JSON object")
    try:
        meta = json.loads(text)
    except (TypeError, ValueError):
        raise ValueError(f"invalid meta json: {raw!r}") from None
    if not isinstance(meta, dict):
        raise ValueError(f"meta must be a JSON object: {raw!r}")
    return meta
