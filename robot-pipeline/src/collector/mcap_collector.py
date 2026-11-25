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

"""MCAP-format collector（Foxglove，**ROS2 官方消息格式**）。

接收 ``standard_obs`` dict（来自 ``Robot.get_standard_obs()``），把每一条 episode
写成一个 MCAP 文件，文件名用 **UUID**（全局唯一，无编号扫描/冲突）：::

    {uuid4().hex}.mcap

按 ROS2 官方消息格式、每个信号一个 topic（CDR 编码，mcap_ros2）：:

    topic                        schema                               内容
    ---------------------------  -----------------------------------  --------------------------
    observations/qpos            std_msgs/msg/Float64MultiArray       状态向量（每臂「值 + 夹爪」）
    action                       std_msgs/msg/Float64MultiArray       同维同布局的实际执行向量
    observations/images/<cam>    sensor_msgs/msg/CompressedImage      JPEG（format='jpeg'）

> 数采请留意：``observations/qpos`` / ``action`` **同维同布局**（每臂「值 + 夹爪」交错，双臂 7 + 7）；
> 值段当前是关节角、夹爪是每臂块末位——**逐维含义写在同名 JSON 元信息的 ``vector_layout`` 里**。
> 位姿**不入 mcap**（见 wiki/design/robot_pipeline_action_spaces.md）。

时间契约见 ``wiki/design/robot_pipeline_runtime.md`` 的「录制队列与落盘边界」。

**单线程脚本直接写入**：``start()`` 打开文件 → 每次 ``collect()`` 写入完整观测帧
（不缓冲整段 episode）→ ``finish()`` 写入 footer 并返回文件路径：:

    c = ActMcapCollector({"save_dir": "./data"})
    c.start()                 # 生成 UUID 文件名打开 .mcap（唯一，无编号冲突）
    c.collect(standard_obs)   # 每帧直接落盘
    c.finish()                # -> 已写入的 .mcap 文件 Path（并写同名 .json 元信息）

多流运行时由 recorder 分别调用 ``collect_state()`` / ``collect_images()``，逐流写入同一文件。

qpos/action 是同一 state 事件中的两条 MCAP 消息；任一条写失败时，本轮 episode 不再接受
后续消息，``finish()`` 会删除本轮 MCAP/JSON 并返回 ``None``。

结束一轮时写与 mcap 同名的 JSON 元信息文件（``{uuid}.json``），描述该 mcap（见
``_write_meta_json``）：含逐执行臂的**控制配置**（``control``，其中 ``mode`` 为 ``mit`` /
``mit+gravity`` / ``joint``；主手不记录），下游据此判断这段数据是否带重力前馈。
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import time
import uuid
from collections.abc import Mapping
from datetime import datetime
from numbers import Real
from pathlib import Path

import numpy as np
from utils.data_handler import debug_print
from utils.observation_time import (
    KEY_TIMESTAMP_METADATA,
    KEY_TIMESTAMPS_NS,
    STATE_ACTION_TOPIC,
    STATE_QPOS_TOPIC,
    resolve_state_timestamp_ns,
    resolve_topic_timestamp_ns,
    timestamp_metadata_for_topic,
    validate_image_timestamp_ns,
)
from utils.recording_contract import (
    MOTOR_TELEMETRY_KEYS,
    recording_real_array,
)

# standard_obs keys (see Robot.get_standard_obs())
KEY_QPOS = STATE_QPOS_TOPIC  # 状态向量（每臂「值 + 夹爪」交错）
KEY_ACTION = STATE_ACTION_TOPIC  # 同维同布局的实际执行向量
CAMERA_PREFIX = "observations/images/"
KEY_TIMESTAMP = "timestamp"  # obs 内观测拍时刻（秒，float；观测线程 build_observation() 打点）

# ROS2 官方消息定义（.msg 展开文本，register_msgdef 使用）
MSG_FLOAT64_MULTI_ARRAY = """\
std_msgs/MultiArrayLayout layout
float64[] data
================================================================================
MSG: std_msgs/MultiArrayLayout
MultiArrayDimension[] dim
uint32 data_offset
================================================================================
MSG: std_msgs/MultiArrayDimension
string label
uint32 size
uint32 stride
"""

MSG_COMPRESSED_IMAGE = """\
std_msgs/Header header
string format
uint8[] data
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
"""

# ROS2 datatype 名
#: MCAP 落盘的图像编码（**恒为** JPEG）：`collector.image_format` 只是输入侧的兼容字段，不控制输出。
OUTPUT_IMAGE_FORMAT = "jpeg"
#: `collector.save_dir` 缺省落盘目录（**单点定义**：启动清单、采集器与 `BaseEnv` 的默认值都引用它）。
DEFAULT_SAVE_DIR = "./data"

TYPE_FLOAT64_MULTI_ARRAY = "std_msgs/msg/Float64MultiArray"
TYPE_COMPRESSED_IMAGE = "sensor_msgs/msg/CompressedImage"

# topic 名（每信号一个）
TOPIC_QPOS = KEY_QPOS
TOPIC_ACTION = KEY_ACTION
TOPIC_IMAGE_PREFIX = "observations/images/"


def resolve_save_dir(collector_config: dict | None) -> Path:
    """``collector.save_dir`` 的落盘目录：缺键 / ``null`` / 空串（含全空白）→ ``./data``，其余类型报错。

    启动清单（``robot_server._collector_note``）与 :class:`ActMcapCollector` 都走这一个函数，同一份
    ``collector`` 段两侧结论一致。只把**明确的空值**当「没配」：``false`` / ``0`` / ``[]`` 之类是写错的
    配置，静默回落到 ``./data`` 会让采到的数据落到意料之外的地方——宁可启动时就报一个带键名的错。

    与 ``BaseEnv`` 补齐采集配置的方式（按**键**补缺省，见 ``_COLLECTOR_DEFAULTS``）有一处**有意**差异：
    falsy 非 ``None`` 的段那边会被当成「没配」照常跑，这里直接报错。清单先于 ``get_env`` 执行，所以
    这批形态在启动阶段就被拒，走不到采集器。
    """
    if collector_config is None:
        return Path(DEFAULT_SAVE_DIR)
    if not isinstance(collector_config, dict):
        # 非 mapping（yml 把 collector 写成列表 / 标量 / ``false``）不能直接 ``.get``：那样只会抛
        # ``AttributeError: 'list' object has no attribute 'get'``，丢掉键名上下文
        raise ValueError(f"collector 段必须是映射（键 / 值对），实际是 {type(collector_config).__name__}")
    raw = collector_config.get("save_dir", DEFAULT_SAVE_DIR)
    if raw is None:
        return Path(DEFAULT_SAVE_DIR)
    if not isinstance(raw, str):
        raise ValueError(f"collector.save_dir 必须是路径字符串：{raw!r}")
    return Path(raw) if raw.strip() else Path(DEFAULT_SAVE_DIR)  # 全空白也算没配（否则会建空名字目录）


class ActMcapCollector:
    # Capture sync may update business fields (operator/task_name/description and custom keys).
    # System keys are produced by the collector or robot; legacy context keys stay reserved.
    SYSTEM_META_KEYS = frozenset(
        {
            "relative_path",
            "robot_name",
            "robot_type",
            "state_layout",
            "state_dims",
            "action_layout",
            "action_dims",
            "signal_layouts",
            "control",
            "frames",
            "size_bytes",
            "duration",
            "sha256",
            "created_at",
            "recording",
            "schema_version",
            "robot",
            "task",
            "duration_s",
            "vector_layout",
            "action_semantics",
            "dropped",
            "runtime_context",
            "operator_identity",
            "capture_context",
            "meta_schema_version",
        }
    )

    @classmethod
    def validate_sync_meta(cls, meta: dict) -> None:
        conflicts = cls.SYSTEM_META_KEYS.intersection(meta)
        if conflicts:
            raise ValueError(f"capture sync cannot set system metadata: {', '.join(sorted(conflicts))}")
        json.dumps(meta, allow_nan=False)

    @classmethod
    def normalize_sync_meta(cls, meta: dict) -> dict:
        normalized = dict(meta or {})
        if "operator" in normalized:
            normalized["operator"] = cls._normalize_operator(normalized["operator"])
        return normalized

    def __init__(self, collector_config: dict):
        self.name = "ActMcapCollector"
        self._save_dir = resolve_save_dir(collector_config)
        self._save_dir.mkdir(parents=True, exist_ok=True)
        # 输入侧兼容 image_format；MCAP 输出恒为 JPEG（CompressedImage format='jpeg'）
        self._image_format = collector_config.get("image_format", "jpeg")
        # OpenCV's historical implicit default is 95. Keep that behavior when the key is absent;
        # deployments that prefer 90 configure it explicitly.
        self._jpeg_quality = collector_config.get("jpeg_quality", 95)
        if (
            not isinstance(self._jpeg_quality, int)
            or isinstance(self._jpeg_quality, bool)
            or not 1 <= self._jpeg_quality <= 100
        ):
            raise ValueError("collector.jpeg_quality must be an integer from 1 to 100")
        # 流式状态：start() 打开 writer，collect() 直接落盘，finish() 关闭
        self._writer = None  # 当前 episode 的 mcap writer
        self._fp = None  # 对应文件句柄
        self._schema_qpos = None  # Float64MultiArray schema
        self._schema_img = None  # CompressedImage schema
        self._path: Path | None = None  # 当前 episode 文件路径
        self._step_count = 0  # 当前 episode 成功完整写入的 qpos/action state 事件数
        self._message_seq = 0  # MCAP 消息序号（状态与图像共用）
        self._episode_write_error: str | None = None  # state 消息写失败后整轮不可再提交
        # ---- 元信息（finish 时写与 mcap 同名 JSON，描述该 mcap）----
        # 跨 episode 保留的字段；写出时读取当前值：
        self._identity: dict = {}  # 机器人身份（robot_name / robot_type），set_robot_meta() 设置
        self._pending: dict = {}  # 同步字段（operator / task_name / description ...），set_meta() 设置
        self._state_layout: dict = {}  # 在线向量及仅录制信号的逐维含义，set_state_layout() 设置
        self._control_layout: dict = {}  # 各执行控制器的控制配置，set_control_layout() 设置

        # 当前 episode 的创建时间；身份与同步字段在写出时取最新值。
        self._meta: dict = {}
        self._first_ts_ns: int | None = None  # 已写话题的最早源头采样时间
        self._last_ts_ns: int | None = None  # 已写话题的最晚源头采样时间
        debug_print(
            self.name,
            f"Initialized with save_dir={self._save_dir}, image_format={self._image_format}, "
            f"jpeg_quality={self._jpeg_quality}",
            "INFO",
        )

    # -- public API ---------------------------------------------------------
    def set_save_dir(self, path):
        self._save_dir = Path(path)

    @property
    def save_dir(self) -> Path:
        """当前数据保存目录（供 server 上报 capture status）。"""
        return self._save_dir

    def set_robot_meta(self, robot_name: str = "", robot_type: str = "") -> None:
        """设置机器人身份（env 注入）：episode JSON 写入 ``robot.name`` / ``robot.type``。

        ``identity`` 跨 episode 保留，写出时读取当前值。
        """
        self._identity["robot_name"] = robot_name or ""
        self._identity["robot_type"] = robot_type or ""

    def set_state_layout(self, layout: dict | None) -> None:
        """设置在线向量及仅录制信号的逐维含义（机器人侧 ``recording_layout()``，env 注入）。"""
        self._state_layout = dict(layout or {})

    def set_control_layout(self, layout: dict | None) -> None:
        """设置各执行控制器的**控制配置**（机器人侧 ``control_layout()``，env 注入）。

        写进每轮 mcap 的同名 JSON 元信息（``control`` = 逐控制器明细
        ``{mode, ctrl_mode, role, gravity, mit_profile, mit_params}``）——下游据此
        判断这段数据是否带重力前馈（``mit+gravity``）或走的是 ``joint`` 通路（不下发 ``t_ff``）。
        主手（leader）不记录，故明细里只有执行控制器。
        """
        self._control_layout = dict(layout or {})

    def _image_to_jpeg(self, val) -> bytes:
        """把单帧图像统一成 JPEG bytes（CompressedImage format='jpeg'）。

        obs 中已是 JPEG bytes（uint8 一维）时直接使用；raw RGB 帧按 ACT/HDF5 约定
        （RGB → BGR）编码为 JPEG。
        """
        import cv2

        is_jpeg = isinstance(val, np.ndarray) and val.ndim == 1 and val.dtype == np.uint8
        if is_jpeg:
            return val.tobytes()
        ok, buf = cv2.imencode(
            ".jpg",
            cv2.cvtColor(np.asarray(val), cv2.COLOR_RGB2BGR),
            [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality],
        )
        if not ok:
            raise ValueError("Failed to encode image as JPEG")
        return buf.tobytes()

    def start(self):
        """开启新一轮 episode 的 mcap 文件（流式：collect 直接落盘）。

        文件名用 UUID（``{uuid4().hex}.mcap``，全局唯一，无编号扫描/冲突）。
        若上一轮未 finish，先防御性关闭并删除其产物，再开新文件。
        """
        try:
            unfinished_path = self._close_writer()
        except Exception as exc:
            self._discard_after_close_failure(exc)
            raise
        if unfinished_path is not None:
            try:
                self._discard_episode_files(unfinished_path)
            except Exception:
                # Keep defensive cleanup retryable for the same reason as cancel(): closing the
                # previous writer clears _path before unlinking its artifacts.
                self._path = unfinished_path
                raise
            self._reset_discarded_episode_metadata()
        self._episode_write_error = None
        # 在创建 MCAP 前确认所有持久化元信息都可写入 episode JSON。
        json.dumps((self._identity, self._state_layout, self._control_layout, self._pending), allow_nan=False)
        from mcap_ros2.writer import Writer

        self._path = self._save_dir / f"{uuid.uuid4().hex}.mcap"
        self._fp = open(self._path, "wb")
        self._writer = Writer(self._fp)
        self._schema_qpos = self._writer.register_msgdef(TYPE_FLOAT64_MULTI_ARRAY, MSG_FLOAT64_MULTI_ARRAY)
        self._schema_img = self._writer.register_msgdef(TYPE_COMPRESSED_IMAGE, MSG_COMPRESSED_IMAGE)
        self._step_count = 0
        self._message_seq = 0
        # ``recording`` is an episode-owned summary. It must not leak through the persistent
        # capture-sync metadata into the next episode.
        self._pending.pop("recording", None)
        # created_at 固定为本轮开始时间；身份与同步字段在写出时读取。
        self._meta = {"created_at": datetime.now().isoformat(timespec="seconds")}
        self._first_ts_ns = None
        self._last_ts_ns = None
        debug_print(
            self.name,
            f"Collector start: {self._path.name}",
            "INFO",
        )

    def collect(self, standard_obs: dict):
        """单线程脚本的整帧写入入口（**直接落盘**）。多流运行时使用 collect_state / collect_images。"""
        self._ensure_writable()

        # The direct aggregate entry represents one complete frame. Preserve its single fallback
        # time when no frame timestamp was supplied, while explicit per-topic timestamps still win.
        if standard_obs.get(KEY_TIMESTAMP) is None:
            standard_obs = {**standard_obs, KEY_TIMESTAMP: time.time()}
        sequence = self._message_seq
        images = self._images_from(standard_obs)
        # The aggregate entry is one frame: validate every timestamp field before
        # the first state message so malformed image timing cannot leave a partial frame on disk.
        reference_ns = time.time_ns()
        state_time = self._state_timestamp(standard_obs, reference_ns)
        image_times = self._topic_times(standard_obs, [key for key, _ in images], reference_ns)
        self._collect_state(standard_obs, sequence, state_time)
        if images:
            self._collect_images(images, sequence, image_times)

    @staticmethod
    def _fallback_time(standard_obs: dict, topic: str) -> int:
        """旧观测回退帧级秒时间，再回退当前墙钟。"""
        seconds = standard_obs.get(KEY_TIMESTAMP)
        try:
            seconds = time.time() if seconds is None else seconds
            if isinstance(seconds, bool) or not isinstance(seconds, Real):
                raise ValueError("timestamp must be numeric seconds")
            seconds = float(seconds)
            if not math.isfinite(seconds):
                raise ValueError("timestamp must be finite")
            timestamp_ns = int(seconds * 1_000_000_000)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"invalid fallback timestamp for {topic}") from exc
        if not 0 <= timestamp_ns < 2**64:
            raise ValueError(f"invalid fallback timestamp for {topic}")
        return timestamp_ns

    def _track_time(self, timestamp_ns: int) -> None:
        self._first_ts_ns = timestamp_ns if self._first_ts_ns is None else min(self._first_ts_ns, timestamp_ns)
        self._last_ts_ns = timestamp_ns if self._last_ts_ns is None else max(self._last_ts_ns, timestamp_ns)

    def _topic_times(self, standard_obs: dict, topics: list[str], reference_ns: int) -> dict[str, int]:
        """解析一组话题时间；缺失的兼容话题共享本事件的单个回退时间。"""
        timestamps = standard_obs.get(KEY_TIMESTAMPS_NS, {})
        if not isinstance(timestamps, Mapping):
            raise ValueError("timestamps_ns must map topic names to integer Unix nanoseconds")
        metadata = self._timestamp_metadata(standard_obs)
        fallback_timestamp_ns = None
        resolved = {}
        for topic in topics:
            if topic in timestamps:
                resolved[topic] = resolve_topic_timestamp_ns(
                    timestamps[topic],
                    topic,
                    timestamp_metadata_for_topic(metadata, topic),
                    reference_ns,
                )
                continue
            if fallback_timestamp_ns is None:
                fallback_timestamp_ns = self._fallback_time(standard_obs, topic)
            resolved[topic] = fallback_timestamp_ns
        for topic, timestamp_ns in resolved.items():
            if topic.startswith(CAMERA_PREFIX):
                validate_image_timestamp_ns(timestamp_ns, topic)
        return resolved

    @staticmethod
    def _timestamp_metadata(standard_obs: dict) -> Mapping:
        timestamp_metadata = standard_obs.get(KEY_TIMESTAMP_METADATA, {})
        if not isinstance(timestamp_metadata, Mapping):
            raise ValueError("timestamp_metadata must map topic names to capture references")
        return timestamp_metadata

    def _record_message_written(self, sequence: int, timestamp_ns: int) -> None:
        """每条消息成功写入后推进序号并扩展 episode 时间边界。"""
        self._message_seq = max(self._message_seq, sequence + 1)
        self._track_time(timestamp_ns)

    def _ensure_writable(self) -> None:
        """拒绝未启动或已因 state 部分写入而失效的 episode。"""
        if self._writer is None:
            raise RuntimeError("ActMcapCollector not started; call start() first")
        if self._episode_write_error is not None:
            raise RuntimeError(
                f"ActMcapCollector episode is unusable after a state write failure: {self._episode_write_error}"
            )

    def collect_state(self, standard_obs: dict):
        """写入同拍 qpos/action 与可选电机遥测；任一消息写失败会使本轮 episode 作废。"""
        self._ensure_writable()
        seq = self._message_seq
        self._collect_state(standard_obs, seq, self._state_timestamp(standard_obs, time.time_ns()))

    def _collect_state(self, standard_obs: dict, sequence: int, timestamp_ns: int) -> None:
        qpos = np.asarray(standard_obs[KEY_QPOS], dtype=np.float64).tolist()
        action = np.asarray(standard_obs[KEY_ACTION], dtype=np.float64).tolist()
        values = [(TOPIC_QPOS, qpos), (TOPIC_ACTION, action)]
        telemetry_keys = {key for key in MOTOR_TELEMETRY_KEYS if key in standard_obs}
        if telemetry_keys and len(telemetry_keys) != len(MOTOR_TELEMETRY_KEYS):
            missing = [key for key in MOTOR_TELEMETRY_KEYS if key not in telemetry_keys]
            raise ValueError(f"motor telemetry must provide all three signals; missing {', '.join(missing)}")
        joint_count = None
        for key in MOTOR_TELEMETRY_KEYS:
            if key not in standard_obs:
                continue
            raw_signal = recording_real_array(standard_obs[key])
            signal = np.asarray(raw_signal, dtype=np.float64)
            signal_layout = self._state_layout.get("signal_layouts", {}).get(key, {})
            dims = signal_layout.get("dims", [])
            if not isinstance(dims, list) or any(
                not isinstance(dim, dict) or type(dim.get("index")) is not int or dim["index"] != index
                for index, dim in enumerate(dims)
            ):
                raise ValueError(f"{key} dims must be an ordered list of indexed dimension objects")
            expected = len(dims)
            if expected == 0:
                raise ValueError(f"{key} requires a non-empty declared layout")
            if joint_count is not None and expected != joint_count:
                raise ValueError("motor telemetry layouts must declare the same joint count")
            joint_count = expected
            if signal.ndim != 1:
                raise ValueError(f"{key} must be a one-dimensional vector")
            if signal.shape != (expected,):
                raise ValueError(f"{key} dim {signal.size} != declared {expected}")
            if not np.all(np.isfinite(signal)):
                raise ValueError(f"{key} contains non-finite values")
            values.append((key, signal.tolist()))
        try:
            for topic, data in values:
                self._writer.write_message(
                    topic=topic,
                    schema=self._schema_qpos,
                    message={"layout": {"dim": [], "data_offset": 0}, "data": data},
                    log_time=timestamp_ns,
                    publish_time=timestamp_ns,
                    sequence=sequence,
                )
                self._record_message_written(sequence, timestamp_ns)
        except Exception as exc:
            self._episode_write_error = f"{type(exc).__name__}: {exc}"
            raise
        self._step_count += 1

    def _state_timestamp(self, standard_obs: dict, reference_ns: int) -> int:
        """完整校验一个 state 事件并返回 qpos/action 的共同时间。"""
        timestamps = standard_obs.get(KEY_TIMESTAMPS_NS, {})
        if not isinstance(timestamps, Mapping):
            raise ValueError("timestamps_ns must map topic names to integer Unix nanoseconds")
        timestamp_ns = resolve_state_timestamp_ns(
            timestamps,
            self._timestamp_metadata(standard_obs),
            reference_ns,
            required=False,
        )
        return timestamp_ns if timestamp_ns is not None else self._fallback_time(standard_obs, "state")

    def collect_images(self, standard_obs: dict):
        """写入一拍相机图像；无图像键时安全 no-op。"""
        self._ensure_writable()
        images = self._images_from(standard_obs)
        if not images:
            return
        seq = self._message_seq
        topic_times = self._topic_times(standard_obs, [key for key, _ in images], time.time_ns())
        self._collect_images(images, seq, topic_times)

    @staticmethod
    def _images_from(standard_obs: dict) -> list[tuple[str, object]]:
        return [
            (key, value) for key, value in standard_obs.items() if key.startswith(CAMERA_PREFIX) and value is not None
        ]

    def _collect_images(
        self,
        images: list[tuple[str, object]],
        sequence: int,
        topic_times: dict[str, int],
    ) -> None:
        for key, val in images:
            ts_ns = topic_times[key]
            sec, nanosec = divmod(ts_ns, 1_000_000_000)
            cam_name = key[len(CAMERA_PREFIX) :]
            data = self._image_to_jpeg(val)
            self._writer.write_message(
                topic=f"{TOPIC_IMAGE_PREFIX}{cam_name}",
                schema=self._schema_img,
                message={
                    "header": {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": ""},
                    "format": OUTPUT_IMAGE_FORMAT,
                    "data": data,
                },
                log_time=ts_ns,
                publish_time=ts_ns,
                sequence=sequence,
            )
            self._record_message_written(sequence, ts_ns)

    def finish(self) -> Path | None:
        """结束当前 episode：写入 MCAP footer、写同名 JSON 元信息，返回 mcap 文件路径。

        未 start 过返回 None；任一状态消息（含电机遥测）曾写失败时删除整轮产物并返回 None。
        JSON 元信息文件与 mcap 同名（``{uuid}.json``），按 schema v1 记录机器人、任务、
        向量布局、控制快照、丢帧与校验信息。
        """
        episode_state = (self._writer, self._fp, self._path, self._schema_qpos, self._schema_img)
        if any(value is not None for value in episode_state) and not all(value is not None for value in episode_state):
            self.cancel()
            return None
        if self._episode_write_error is not None:
            try:
                self.cancel()
            except Exception:
                # The original state write already made this episode unusable. If cancel removed
                # every artifact but closing the damaged writer also failed, there is no result or
                # cleanup obligation left to surface. An unlink failure restores _path and must
                # still propagate so callers can retry cancel().
                if self._path is not None:
                    raise
            return None
        try:
            path = self._close_writer()
        except Exception as exc:
            self._discard_after_close_failure(exc)
            raise
        if path is not None:
            try:
                self._write_meta_json(path)
            except Exception as exc:
                # MCAP + JSON form one episode artifact. A footer-only MCAP is not a successful
                # episode and must not be left for upload/scanning as an ambiguous partial result.
                try:
                    self._discard_episode_files(path)
                except Exception as cleanup_exc:
                    # Keep the path reachable so recorder.cancel() can retry cleanup, and retain
                    # both causes in the surfaced error instead of hiding the write failure.
                    self._path = path
                    raise RuntimeError(
                        f"{type(exc).__name__}: {exc}; cleanup failed: {type(cleanup_exc).__name__}: {cleanup_exc}"
                    ) from exc
                self._reset_discarded_episode_metadata()
                raise
            debug_print(
                self.name,
                f"Collector finish: episode finished, {self._step_count} steps -> {path}",
                "INFO",
            )
        return path

    def cancel(self) -> Path | None:
        """关闭 writer 并删除本轮 MCAP/JSON；未开始或重复取消时幂等。"""
        try:
            path = self._close_writer()
        except Exception as exc:
            self._discard_after_close_failure(exc)
            raise
        if path is None:
            self._episode_write_error = None
            return None
        try:
            self._discard_episode_files(path)
        except Exception:
            # Keep cleanup retryable. _close_writer() clears _path after closing the file, so a
            # transient unlink failure must restore it for recorder.cancel()'s best-effort retry.
            self._path = path
            raise
        self._episode_write_error = None
        self._reset_discarded_episode_metadata()
        debug_print(self.name, f"Collector cancel: episode discarded -> {path}", "INFO")
        return path

    def _discard_after_close_failure(self, close_error: Exception) -> None:
        """回滚关闭失败留下的 episode；清理也失败时保留路径供后续重试。"""
        path = self._path
        if path is None:
            self._episode_write_error = None
            return
        try:
            self._discard_episode_files(path)
        except Exception as cleanup_exc:
            raise RuntimeError(
                f"{type(close_error).__name__}: {close_error}; "
                f"cleanup failed: {type(cleanup_exc).__name__}: {cleanup_exc}"
            ) from close_error
        self._path = None
        self._schema_qpos = None
        self._schema_img = None
        self._episode_write_error = None
        self._reset_discarded_episode_metadata()

    def _reset_discarded_episode_metadata(self) -> None:
        """清空已删除 episode 的计数与时间边界，保留跨 episode 的 identity/pending。"""
        self._step_count = 0
        self._message_seq = 0
        self._meta = {}
        self._first_ts_ns = None
        self._last_ts_ns = None

    # ---- 采集元信息（meta）：写入接口统一为 set_*_meta，读取用 meta property ----
    def set_meta(self, meta: dict) -> None:
        """设置同步/附加元信息字段（由 adapter ``capture sync`` 同步：operator / task_name 等）。

        ``pending`` 跨 episode 保留，finish() 写 JSON 时读取当前值。
        ``meta`` 为 None 或空 dict 时安全 no-op；含系统字段时整体拒绝。
        """
        meta = self.normalize_sync_meta(meta)
        self.validate_sync_meta(meta)
        self._pending.update(meta)
        debug_print(self.name, f"set meta: {meta}", "INFO")

    def set_recording_summary(self, summary: dict) -> None:
        """Set the recorder-owned summary for the episode being finalized."""
        self._pending["recording"] = summary

    @property
    def meta(self) -> dict:
        """当前 episode 的元信息（含同步字段；finish 前为部分填充，供 /v1/capture/status 上报）。"""
        meta = {
            "relative_path": self._path.name if self._path else None,
            "robot_name": self._identity.get("robot_name", ""),
            "robot_type": self._identity.get("robot_type", ""),
            "state_layout": self._state_layout.get("state_layout"),
            "state_dims": self._state_layout.get("state_dims") or [],
            "action_layout": self._state_layout.get("action_layout"),
            "action_dims": self._state_layout.get("action_dims") or [],
            "control": self._control_layout.get("arms") or {},
            "operator": self._pending.get("operator"),
            "task_name": self._pending.get("task_name"),
            "frames": self._step_count,
            "size_bytes": self._path.stat().st_size if self._path and self._path.exists() else None,
            "duration": self._duration_seconds(),
            "sha256": None,  # finish 关闭文件后才计算
            "created_at": self._meta.get("created_at"),
        }
        for key, value in self._pending.items():
            if key not in meta:
                meta[key] = value
        return meta

    def _duration_seconds(self) -> float:
        """本轮采集时长（秒）：已写话题采样时间的跨度；无样本时为零。"""
        if self._first_ts_ns is not None and self._last_ts_ns is not None:
            return (self._last_ts_ns - self._first_ts_ns) / 1_000_000_000
        return 0.0

    def _write_meta_json(self, path: Path) -> Path:
        """写与 mcap 同名的精简 JSON 元信息文件。"""
        task = {}
        operator = self._normalize_operator(self._pending.get("operator"))
        if operator:
            task["operator"] = operator
        task_name = self._clean_text(self._pending.get("task_name"))
        if task_name:
            task["task_name"] = task_name
        system_keys = {
            "operator",
            "task_name",
            "recording",
        }
        for key, value in self._pending.items():
            if key not in system_keys and value not in (None, "", [], {}):
                task[key] = value
        recording = self._pending.get("recording")
        dropped = {}
        if isinstance(recording, dict) and isinstance(recording.get("dropped"), dict):
            dropped = {
                str(key): int(value)
                for key, value in recording["dropped"].items()
                if key != "meta" and isinstance(value, int) and not isinstance(value, bool) and value > 0
            }
        public_layout = self._state_layout.get("state_layout")
        vector_space = public_layout.split("+", 1)[0] if isinstance(public_layout, str) else None
        meta = {
            "schema_version": 1,
            "robot": {"name": self._identity.get("robot_name", ""), "type": self._identity.get("robot_type", "")},
            "task": task,
            "created_at": self._meta.get("created_at"),
            "duration_s": self._duration_seconds(),
            "vector_layout": {"space": vector_space, "dims": self._state_layout.get("state_dims") or []},
            "signal_layouts": self._state_layout.get("signal_layouts") or {},
            "control": self._control_layout.get("arms") or {},
            "action_semantics": "submitted_command",
            "dropped": dropped,
            "sha256": self._sha256(path),
        }
        json_path = path.with_suffix(".json")
        temp_path = json_path.with_suffix(f"{json_path.suffix}.tmp")
        write_error = None
        try:
            with open(temp_path, "w", encoding="utf-8") as f:
                json.dump(meta, f, ensure_ascii=False, indent=2, allow_nan=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(temp_path, json_path)
        except Exception as exc:
            write_error = exc
            raise
        finally:
            try:
                temp_path.unlink(missing_ok=True)
            except Exception as cleanup_exc:
                if write_error is not None:
                    raise RuntimeError(
                        f"{type(write_error).__name__}: {write_error}; "
                        f"cleanup failed: {type(cleanup_exc).__name__}: {cleanup_exc}"
                    ) from write_error
                raise
        debug_print(self.name, f"Meta written -> {json_path}", "INFO")
        return json_path

    @staticmethod
    def _clean_text(value) -> str | None:
        if not isinstance(value, str):
            return None
        value = value.strip()
        return value or None

    @classmethod
    def _normalize_operator(cls, value) -> str | None:
        value = cls._clean_text(value)
        if value is None:
            return None
        names = [name.strip() for name in value.replace("，", ",").split(",") if name.strip()]
        return ",".join(names) or None

    @staticmethod
    def _discard_episode_files(path: Path) -> None:
        """删除一轮 episode 的完整/临时产物；供 cancel 与失败回滚共用。"""
        path.unlink(missing_ok=True)
        json_path = path.with_suffix(".json")
        json_path.unlink(missing_ok=True)
        json_path.with_suffix(f"{json_path.suffix}.tmp").unlink(missing_ok=True)

    @staticmethod
    def _sha256(path: Path) -> str:
        """mcap 文件 SHA-256 十六进制摘要（流式分块，避免整文件读入内存）。"""
        digest = hashlib.sha256()
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                digest.update(chunk)
        return digest.hexdigest()

    def _close_writer(self) -> Path | None:
        """关闭当前/部分初始化的 writer，返回其路径；无 episode 状态时返回 None。"""
        if self._writer is None and self._fp is None and self._path is None:
            return None
        path = self._path
        writer_error = None
        try:
            try:
                if self._writer is not None:
                    self._writer.finish()
            except Exception as exc:
                writer_error = exc
        finally:
            self._writer = None
            close_error = None
            try:
                if self._fp is not None:
                    self._fp.close()
            except Exception as exc:
                close_error = exc
            finally:
                self._fp = None
            if close_error is not None:
                if writer_error is not None:
                    raise RuntimeError(
                        f"{type(writer_error).__name__}: {writer_error}; "
                        f"file close failed: {type(close_error).__name__}: {close_error}"
                    ) from writer_error
                raise close_error
        if writer_error is not None:
            raise writer_error
        self._path = None
        self._schema_qpos = None
        self._schema_img = None
        return path
