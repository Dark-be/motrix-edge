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

"""采样时间元数据：Unix 整数纳秒，随数据传递至采集器。"""

from collections.abc import Mapping
from numbers import Integral

KEY_TIMESTAMP_NS = "timestamp_ns"  # sensor frame 的主流（彩色）Unix 时间
# sensor frame 以 SDK 流名索引（color/depth）；recorder event 以契约话题名索引。
KEY_TIMESTAMPS_NS = "timestamps_ns"
KEY_TIMESTAMP_METADATA = "timestamp_metadata"  # 与 timestamps_ns 使用相同层级的键
STATE_QPOS_TOPIC = "observations/qpos"
STATE_ACTION_TOPIC = "action"
STATE_TIMESTAMP_TOPICS = (STATE_QPOS_TOPIC, STATE_ACTION_TOPIC)

# Live recorder queueing is bounded to seconds. One day leaves ample operational tolerance while
# rejecting seconds-as-nanoseconds and device-relative clocks before they distort episode time.
MAX_TIMESTAMP_SKEW_NS = 24 * 60 * 60 * 1_000_000_000


def validate_unix_timestamp_ns(value, topic: str, reference_ns: int) -> int:
    """校验显式话题时间，并规范化为 Python ``int``。"""
    if isinstance(value, bool) or not isinstance(value, Integral) or not 0 <= value < 2**64:
        raise ValueError(f"invalid timestamp_ns for {topic}: {value!r}")
    timestamp_ns = int(value)
    if abs(timestamp_ns - reference_ns) > MAX_TIMESTAMP_SKEW_NS:
        raise ValueError(f"implausible Unix timestamp_ns for {topic}: {value!r}")
    return timestamp_ns


def validate_capture_start_ns(value, topic: str) -> int:
    """校验进程内主机采样参考，并规范化为 Python ``int``。"""
    if isinstance(value, bool) or not isinstance(value, Integral) or not 0 <= value < 2**64:
        raise ValueError(f"invalid capture_start_ns for {topic}")
    return int(value)


def resolve_topic_timestamp_ns(value, topic: str, metadata, reference_ns: int) -> int:
    """使用可选采样参考校验并返回一个话题的显式源时间。"""
    capture_start = metadata.get("capture_start_ns", reference_ns) if metadata is not None else reference_ns
    capture_start_ns = validate_capture_start_ns(capture_start, topic)
    return validate_unix_timestamp_ns(value, topic, capture_start_ns)


def timestamp_metadata_for_topic(metadata: Mapping, topic: str) -> Mapping | None:
    """返回单话题采样参考；缺失可回退，显式畸形值必须拒绝。"""
    if topic not in metadata:
        return None
    topic_metadata = metadata[topic]
    if not isinstance(topic_metadata, Mapping):
        raise ValueError(f"timestamp_metadata for {topic} must be a mapping")
    return topic_metadata


def validate_image_timestamp_ns(timestamp_ns: int, topic: str) -> int:
    """校验图片时间可由 ROS2 ``builtin_interfaces/Time`` 表示。"""
    if timestamp_ns // 1_000_000_000 >= 2**31:
        raise ValueError(f"image timestamp exceeds header.stamp range for {topic}")
    return timestamp_ns


def resolve_state_timestamp_ns(
    timestamps: Mapping,
    metadata: Mapping,
    reference_ns: int,
    *,
    required: bool,
) -> int | None:
    """校验 qpos/action 时间必须一起提供且在同一状态事件内相等。"""
    topics = STATE_TIMESTAMP_TOPICS
    explicit_topics = tuple(topic for topic in topics if topic in timestamps)
    if (required and not explicit_topics) or (explicit_topics and len(explicit_topics) != len(topics)):
        raise ValueError("qpos and action timestamps_ns must be provided together")
    if not explicit_topics:
        return None
    resolved = tuple(
        resolve_topic_timestamp_ns(
            timestamps[topic],
            topic,
            timestamp_metadata_for_topic(metadata, topic),
            reference_ns,
        )
        for topic in topics
    )
    if resolved[0] != resolved[1]:
        raise ValueError("qpos and action timestamps_ns must match within one state event")
    return resolved[0]
