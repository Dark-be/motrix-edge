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

"""BaseEnv —— 机器人运行环境（server 进程内，多频采集与异步录制；只控制 robot）。

职责（不处理 HTTP / 共享内存；可引用 Edge 共享契约常量，请求解析与响应映射归
robot server / contract_server）：
- **控制线程**（``HZ``）：按 ``leader_read_hz`` 刷新主臂目标，逐拍
  ``robot.step()`` 限速接近缓存目标，并在同一线程按 ``STATE_HZ`` 紧接着采样从臂 qpos 与本拍
  action。两者作为一个 state 事件发布，不存在跨线程错拍。
- **逐相机线程**（每路 ``read_hz``）：各自读取 raw RGB、更新最新帧缓存，并把录制帧
  送入该相机的独立有界队列。
- **观测线程**（``OBS_HZ``）：消费采集命令，把最新完整状态与各路最新帧拼装为预览观测，再经
  ``on_frame`` 发布共享内存；不直接执行磁盘写入。
- **录制 writer 线程**：独占 episode 数据写入，排空 state 与逐相机队列；JPEG 编码和 MCAP/JSON
  落盘都在本线程完成。writer 不存活时的 metadata / cleanup 由 recorder 通过同一后端锁串行化。
  因此相机或磁盘抖动不会占住控制线程。
- **命令队列**：HTTP 线程（server handler）调用 ``robot_execute`` / ``robot_rollout`` 时把运动
  指令入队并等待控制线程回执（超时由 ``MOTION_REPLY_TIMEOUT`` 定义）；``robot_reset`` / ``robot_safe_stop`` /
  ``robot_set_teleop`` 只把运动指令入队，由控制线程每拍取出执行；``robot_capture_*`` **只把
  采集指令入队**，由观测线程取出执行。机器人控制器只有控制线程一个写者；collector 的 episode
  数据只有 recorder writer 一个写者，writer 不存活时的 metadata / cleanup 也只能经 recorder 的
  后端锁进入；HTTP 与传感器线程都不直接写 collector。

  ⚠️ **跨队列顺序不保证**（有意）：FIFO 只在各自队列内成立；采集指令 ≤ 1/``OBS_HZ`` 在
  观测拍生效、运动指令 ≤ 1/``HZ`` 在控制拍生效——``capture start`` 可能晚于同批 ``execute``。
  **当前范围只支持外部驱动采集**（人在 console / HTTP 点击），env 不在控制流程内自行启动采集；
  后续若要支持「在控制流程中启动采集」，必须先解决这个同步点（见
  ``wiki/design/robot_pipeline_runtime.md``「跨队列顺序（有意弱化）」）。

  **遥操作（人工接管）期间推理让位**：``robot_rollout`` 在 HTTP 线程同步抛
  ``TakeoverActiveError``（server → 409），控制线程执行时 ``BaseRobot.rollout()`` 再判一次
  （判据都是 ``robot.teleop_enabled``，**不分遥操作模式**）；``execute`` / ``reset`` / ``safe_stop``
  不受影响（程控 / 安全优先，执行即结束遥操作）。

层次：server (HTTP + 共享内存) → env (控制状态拍 / 相机 / 观测线程 + recorder) → robot

env 收到采集开关的请求启动采集开关，从收到采集开始，到收到采集结束，会保存其中的一段episode（mcap）
env 收到启动遥操作请求后，robot就会进入遥操作模式，robot会自行开始跟随遥操作。
"""

import queue
import threading
import time
from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass, field
from math import ceil, isfinite

import numpy as np
from collector import get_collector
from collector.mcap_collector import DEFAULT_SAVE_DIR
from robot.base_robot import BaseRobot
from streams import MultiStreamRecorder
from utils.data_handler import debug_print

from motrix_edge.adapter.http_contract import MOTION_REPLY_TIMEOUT


class TakeoverActiveError(RuntimeError):
    """遥操作（人工接管）进行中：推理下发（``rollout``）被拒（server 映射为 409）。"""


class CommandDeadlineExceeded(TimeoutError):
    """同步调用方已超时放弃：控制线程必须在真机副作用前丢弃命令。"""


class CommandReplyTimeout(TimeoutError):
    """同步调用方在等待控制线程回执时超时。"""


class CommandExecutionError(RuntimeError):
    """控制线程在目标提交后失败；HTTP server 映射为 500。"""


class CommandGuardReuseError(RuntimeError):
    """机器人动作在提交进行中或成功后重复调用同步 commit guard。"""


class CommandGuardInactiveError(RuntimeError):
    """机器人动作在窗口外或非所属控制线程调用 commit guard。"""


@dataclass
class _MotionReceipt:
    """同步运动命令的线程安全回执。"""

    event: threading.Event = field(default_factory=threading.Event)
    error: BaseException | None = None
    deadline: float = 0.0
    lock: threading.RLock = field(default_factory=threading.RLock)
    cancelled: bool = False


#: 采集器配置的**逐键默认值**（`collector` 段缺失 / 只写了部分键时补齐）。落盘目录引用 collector 侧的
#: `DEFAULT_SAVE_DIR`：清单与实际落盘若各写一份 `./data`，改一处就会出现「清单报的目录不是数据去向」。
_COLLECTOR_DEFAULTS = {"type": "act_mcap", "save_dir": DEFAULT_SAVE_DIR, "image_format": "jpeg"}


class BaseEnv:
    HZ = 30.0  # 运动控制频率（Hz，可修改；改小/大即调整限速节奏）
    STATE_HZ = 30.0  # 状态与 action 成对采样频率；多频配置可独立覆盖
    LEADER_HZ = 30.0  # 遥操作主臂目标读取频率；控制拍之间对最近目标做限速推进
    OBS_HZ = 10.0  # 预览观测频率；相机取帧与录制频率由每路 read_hz 决定
    OBS_SLOW_FRAME_S = 0.5  # 观测慢帧告警阈值（秒）：单拍 step_observe() 超时即告警
    # 连续 step 失败达到该次数 → 上报 loop_error；单帧偶发失败只计数，
    # 持续失败（硬件 / 控制器已读不出来）必须降级，否则 Edge 看到 ok 会继续下发指令。
    STEP_ERROR_LIMIT = 10
    RECORDER_STOP_TIMEOUT_S = 6.0
    HEAD_SKIP_DEFAULTS = {"enabled": True, "joint_eps": 0.05, "gripper_eps": 0.05}
    _HEAD_SKIP_KEYS = set(HEAD_SKIP_DEFAULTS)

    _STREAM_KEYS = {
        "enabled",
        "control_hz",
        "follower_state_hz",
        "leader_read_hz",
        "observation_hz",
        "recording",
        "motor",
        "cameras",
    }
    _CAMERA_KEYS = {"profiles"}
    _PROFILE_KEYS = {"width", "height", "stream_fps", "read_hz"}
    _RECORDING_KEYS = {"buffer_seconds"}
    _MOTOR_KEYS = {"enabled"}

    def __init__(self, robot, capture_config: dict | None = None, stream_config: dict | None = None):
        self.robot = robot
        if stream_config is None:
            stream_config = {}
        stream_config = self._mapping(stream_config, "streams")
        cameras = stream_config.get("cameras", {})
        if isinstance(cameras, Mapping) and not cameras:
            stream_config["cameras"] = {"profiles": self._default_camera_profiles(robot)}
        self.stream_config = self.validate_stream_config(stream_config)
        self._camera_profiles = dict(self.stream_config.get("cameras", {}).get("profiles", {}))
        self.HZ = self.stream_config["control_hz"]
        self.STATE_HZ = self.stream_config["follower_state_hz"]
        self.LEADER_HZ = self.stream_config["leader_read_hz"]
        if set(self._camera_profiles) != set(self.robot.IMAGE_NAMES):
            raise ValueError("streams.cameras.profiles must match robot IMAGE_NAMES")
        if self.robot.IMAGE_NAMES and not getattr(self.robot, "INDEPENDENT_CAMERA_READS", False):
            raise ValueError(f"{type(self.robot).__name__} does not support independent camera reads")
        for name, profile in self._camera_profiles.items():
            expected_size = (getattr(self.robot, "IMAGES", {}) or {}).get(name)
            configured_size = (profile["width"], profile["height"])
            if expected_size is not None and tuple(expected_size) != configured_size:
                raise ValueError(
                    f"streams.cameras.profiles.{name} size {configured_size} "
                    f"must match robot IMAGES {tuple(expected_size)}"
                )
        self.OBS_HZ = self.stream_config["observation_hz"]
        configure_control_hz = getattr(self.robot, "configure_control_hz", None)
        if callable(configure_control_hz):
            configure_control_hz(self.HZ)
        configure_cameras = getattr(self.robot, "configure_camera_profiles", None)
        if callable(configure_cameras):
            configure_cameras(self._camera_profiles)
        motor_config = self.stream_config.get("motor", {})
        configure_motor = getattr(self.robot, "configure_motor_telemetry", None)
        if callable(configure_motor):
            configure_motor(motor_config.get("enabled", False))
        self._running = False
        self._stop_incomplete = False
        self._control_thread: threading.Thread | None = None
        self._observe_thread: threading.Thread | None = None
        self._camera_threads: dict[str, threading.Thread] = {}
        self._camera_lock = threading.Lock()
        self._metrics_lock = threading.Lock()
        # Direct step_control() callers and the runtime share one hardware boundary. Control and
        # state sampling both run on the control worker under this lock.
        self._robot_io_lock = threading.Lock()
        self._state_phase = 0.0
        self._leader_phase = 0.0
        self._camera_frames: dict[str, dict] = {}
        self._camera_errors: dict[str, str] = {}
        self._camera_periods: dict[str, deque[float]] = {name: deque(maxlen=30) for name in self.robot.IMAGE_NAMES}
        self._camera_prev_t: dict[str, float] = {name: 0.0 for name in self.robot.IMAGE_NAMES}
        self.loop_alive = False  # 控制线程是否存活（供 health 的 ready 组合）
        self.observe_alive = False  # 观测线程是否存活（供 health 的 ready 组合）
        self.state_alive = False
        self.state_error: str | None = None
        self.last_error = None  # 最近一次命令 / 控制拍异常（health 上报；**sticky**，需重启清除）
        self.loop_error = None  # 控制线程持续失败（连续 step 异常超阈值；恢复后自动清除）
        self._step_error_streak = 0  # step 连续失败计数（任一帧成功即清零）
        self.on_frame = None  # 每帧回调（server 设置：读取观测并发布共享内存）
        self.observation = {}  # 观测线程保留的最新原始观测副本（其他消费方只读）
        # 命令队列：HTTP 线程入队，各自由唯一消费者线程取出执行（组件单写者）。
        # ⚠️ FIFO 只保证队列内顺序：两条队列生效时机不同（≤1/HZ vs ≤1/OBS_HZ），跨队列顺序不保证。
        self.commands: queue.Queue = queue.Queue()  # 运动指令（控制线程消费，≤1/HZ 生效）
        self.capture_commands: queue.Queue = queue.Queue()  # 采集指令（观测线程消费，≤1/OBS_HZ 生效）

        # 采集：观测线程管理 episode 生命周期；传感器生产者只向 recorder 发布事件。
        # collector 类型由 capture_config 里的 `type` 决定（当前支持 act_mcap，默认 mcap）
        # 默认值按**键**补，不能整段 `or`：机器档案只写 `collector.save_dir` 时（内容契约允许），
        # 合并出来的段没有 `type`，整段替换会把它当成「没配」丢掉用户写的 save_dir、或让
        # get_collector 报 `Unknown collector type 'None'`。
        self._head_skip_cfg = self._validate_head_skip_config((capture_config or {}).get("skip_until_motion"))
        self._head_skip_lock = threading.Lock()
        self._head_skip: dict | None = None
        self.capturing = False
        self._collector = get_collector({**_COLLECTOR_DEFAULTS, **(capture_config or {})})
        recording_config = self.stream_config.get("recording", {})
        buffer_seconds = self._positive_number(recording_config.get("buffer_seconds", 1.0), "recording.buffer_seconds")
        capacities = {"state": ceil(self.STATE_HZ * buffer_seconds)}
        capacities.update(
            {
                f"image:{name}": ceil(
                    self._positive_number(profile.get("read_hz"), f"cameras.profiles.{name}.read_hz") * buffer_seconds
                )
                for name, profile in self._camera_profiles.items()
            }
        )
        # 注入机器人身份：collector 写 episode JSON 的 robot.name / robot.type。
        set_robot_meta = getattr(self._collector, "set_robot_meta", None)
        if set_robot_meta is not None:
            set_robot_meta(
                robot_name=str(self.robot.name),
                robot_type=str(getattr(self.robot, "ADAPTER_TYPE", "")),
            )
        set_state_layout = getattr(self._collector, "set_state_layout", None)
        if set_state_layout is not None:
            set_state_layout(self.robot.recording_layout())
        self._recorder = MultiStreamRecorder(self._collector, capacities=capacities)
        # 控制配置只能在硬件连接后解析；start() 会把实际生效状态同步到 recorder 与 collector。
        self._episode_open = False  # 当前是否有未关闭的 episode
        self._episode_finalizing = False  # 已封闭 admission，writer 正在异步排空 / 收尾
        self._deferred_capture_meta: dict = {}  # 收尾期间收到的 sync，留给下一 episode
        self._recorder_error_seen: str | None = None

        # 控制/状态/观测线程的最近周期窗口（帧间隔秒）。HTTP health 与生产者线程
        # 共享时由 _metrics_lock 快照，避免迭代 deque 期间并发追加导致诊断请求偶发失败。
        self._control_periods: deque[float] = deque(maxlen=30)
        self._control_prev_t = 0.0
        self._state_periods: deque[float] = deque(maxlen=30)
        self._state_prev_t = 0.0
        self._observe_periods: deque[float] = deque(maxlen=30)
        self._observe_prev_t = 0.0
        self._slow_observe_warn_t = 0.0  # 观测慢帧告警上次输出时刻（限流，秒）

    @staticmethod
    def _positive_number(value, name: str) -> float:
        if isinstance(value, bool):
            raise ValueError(f"streams.{name} must be a positive number")
        try:
            value = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"streams.{name} must be a positive number") from exc
        if not isfinite(value) or value <= 0:
            raise ValueError(f"streams.{name} must be a positive number")
        return value

    @staticmethod
    def _positive_integer(value, name: str) -> int:
        if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
            raise ValueError(f"streams.{name} must be a positive integer")
        return value

    @classmethod
    def _validate_head_skip_config(cls, raw) -> dict:
        """校验 ``collector.skip_until_motion``，避免录制开始后才暴露配置错误。"""
        if raw is None:
            raw = {}
        if not isinstance(raw, Mapping):
            raise ValueError("collector.skip_until_motion must be a mapping")
        cls._reject_unknown_keys(raw, cls._HEAD_SKIP_KEYS, "collector.skip_until_motion")
        config = {**cls.HEAD_SKIP_DEFAULTS, **raw}
        if not isinstance(config["enabled"], bool):
            raise ValueError("collector.skip_until_motion.enabled must be a boolean")
        for key in ("joint_eps", "gripper_eps"):
            value = config[key]
            if isinstance(value, bool):
                raise ValueError(f"collector.skip_until_motion.{key} must be a positive number")
            try:
                value = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"collector.skip_until_motion.{key} must be a positive number") from exc
            if not isfinite(value) or value <= 0:
                raise ValueError(f"collector.skip_until_motion.{key} must be a positive number")
            config[key] = value
        return config

    @staticmethod
    def _mapping(value, name: str) -> dict:
        if not isinstance(value, Mapping):
            raise ValueError(f"{name} must be a mapping")
        return dict(value)

    @staticmethod
    def _default_camera_profiles(robot) -> dict:
        """Build default camera profiles when a caller omits them."""
        profiles = {}
        image_sizes = getattr(robot, "IMAGES", {}) or {}
        for name in robot.IMAGE_NAMES:
            try:
                width, height = image_sizes[name]
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"robot IMAGES must define width and height for camera {name!r}") from exc
            profiles[name] = {
                "width": width,
                "height": height,
                "stream_fps": 30,
                "read_hz": 30,
            }
        return profiles

    @staticmethod
    def _reject_unknown_keys(value: dict, allowed: set[str], name: str) -> None:
        unknown = sorted(set(value) - allowed, key=str)
        if unknown:
            raise ValueError(f"{name} contains unknown keys: {unknown}")

    @classmethod
    def validate_stream_config(cls, stream_config) -> dict:
        """Validate ``streams`` and return one normalized config with effective schedule rates."""
        if stream_config is None:
            raise ValueError("streams must be a mapping")
        config = cls._mapping(stream_config, "streams")
        cls._reject_unknown_keys(config, cls._STREAM_KEYS, "streams")

        enabled = config.get("enabled", True)
        if not isinstance(enabled, bool):
            raise ValueError("streams.enabled must be a bool")
        if not enabled:
            raise ValueError("streams.enabled must be true; the compatibility runtime has been removed")

        for key in ("control_hz", "follower_state_hz", "leader_read_hz", "observation_hz"):
            if key in config:
                cls._positive_number(config[key], key)

        recording = cls._mapping(config["recording"], "streams.recording") if "recording" in config else {}
        cls._reject_unknown_keys(recording, cls._RECORDING_KEYS, "streams.recording")
        if "buffer_seconds" in recording:
            cls._positive_number(recording["buffer_seconds"], "recording.buffer_seconds")

        motor = cls._mapping(config["motor"], "streams.motor") if "motor" in config else {}
        cls._reject_unknown_keys(motor, cls._MOTOR_KEYS, "streams.motor")
        if "enabled" in motor and not isinstance(motor["enabled"], bool):
            raise ValueError("streams.motor.enabled must be a bool")

        cameras = cls._mapping(config["cameras"], "streams.cameras") if "cameras" in config else {}
        cls._reject_unknown_keys(cameras, cls._CAMERA_KEYS, "streams.cameras")
        profiles = cls._mapping(cameras["profiles"], "streams.cameras.profiles") if "profiles" in cameras else {}
        normalized_profiles = {}
        for name, raw_profile in profiles.items():
            if not isinstance(name, str) or not name:
                raise ValueError("streams.cameras.profiles keys must be non-empty strings")
            path = f"streams.cameras.profiles.{name}"
            profile = cls._mapping(raw_profile, path)
            cls._reject_unknown_keys(profile, cls._PROFILE_KEYS, path)
            missing = sorted(cls._PROFILE_KEYS - set(profile))
            if missing:
                raise ValueError(f"{path} missing required keys: {missing}")
            cls._positive_integer(profile["width"], f"cameras.profiles.{name}.width")
            cls._positive_integer(profile["height"], f"cameras.profiles.{name}.height")
            cls._positive_integer(profile["stream_fps"], f"cameras.profiles.{name}.stream_fps")
            cls._positive_number(profile["read_hz"], f"cameras.profiles.{name}.read_hz")
            normalized_profiles[name] = profile

        normalized = dict(config)
        normalized["enabled"] = enabled
        if "recording" in config:
            normalized["recording"] = recording
        if "motor" in config:
            normalized["motor"] = motor
        if "cameras" in config:
            normalized["cameras"] = dict(cameras)
            if "profiles" in cameras:
                normalized["cameras"]["profiles"] = normalized_profiles
        control_hz = cls._positive_number(config.get("control_hz", cls.HZ), "control_hz")
        state_hz = cls._positive_number(
            config.get("follower_state_hz", min(cls.STATE_HZ, control_hz)), "follower_state_hz"
        )
        leader_hz = cls._positive_number(config.get("leader_read_hz", min(cls.LEADER_HZ, control_hz)), "leader_read_hz")
        if state_hz > control_hz:
            raise ValueError("streams.follower_state_hz must not exceed streams.control_hz")
        if leader_hz > control_hz:
            raise ValueError("streams.leader_read_hz must not exceed streams.control_hz")
        camera_rates = [float(profile["read_hz"]) for profile in normalized_profiles.values()]
        observation_hz = cls._positive_number(
            config.get("observation_hz", max(camera_rates, default=cls.OBS_HZ)), "observation_hz"
        )
        normalized.update(
            control_hz=control_hz,
            follower_state_hz=state_hz,
            leader_read_hz=leader_hz,
            observation_hz=observation_hz,
        )
        return normalized

    # ---- 控制方法（HTTP 线程调用：运动命令可等待回执；不直接碰 robot / collector）---------
    def robot_reset(self):
        """程序复位到 home（非阻塞）：入队，由控制线程执行。"""
        debug_print(self.robot.name, "HTTP 收到命令: reset（复位到 home）", "INFO")
        self.commands.put(("reset", None))

    def _check_payload(self, action, *, layout=None, arms=None) -> None:
        """同步校验一条下发（HTTP 线程即时反馈，**不触碰 robot 状态**）。

        无论省略还是显式传入 layout / arms，都交给 ``BaseRobot.plan_layout`` 统一校验维度、
        有限性、段名与作用域；非法 → ``ValueError``（server 映射 422）。
        """
        self.robot.plan_layout(action, layout, arms)

    def _queue_motion(self, command: str, payload, *, timeout: float = MOTION_REPLY_TIMEOUT) -> None:
        """运动命令入队；HTTP 契约可等待控制线程完成规划并取得真实错误。

        同步命令携带单调时钟 deadline；调用方等待超时后，控制线程必须丢弃仍在队列里的命令，
        不能在已经返回 504 后再驱动真机。
        """
        receipt = _MotionReceipt(deadline=time.monotonic() + timeout)
        self.commands.put((command, payload, receipt))
        receipt.event.wait(timeout)
        with receipt.lock:
            if not receipt.event.is_set():
                receipt.cancelled = True
                raise CommandReplyTimeout(f"command {command!r} was not consumed within {timeout:.1f}s")
            error = receipt.error
        if error is not None:
            if isinstance(error, Exception):
                raise error
            raise RuntimeError(f"command {command!r} failed in the control worker") from error

    @staticmethod
    def _complete_receipt(receipt: _MotionReceipt | None, error: BaseException | None = None) -> None:
        """发布运动命令结果。提交 guard 是同步的，因此没有 deferred 状态。"""
        if receipt is None:
            return
        with receipt.lock:
            if error is not None:
                receipt.error = error
            receipt.event.set()

    @staticmethod
    def _require_active_receipt(receipt, command: str) -> None:
        """在真机目标提交前确认同步调用方仍在等待。"""
        if receipt is not None and (receipt.cancelled or time.monotonic() >= receipt.deadline):
            raise CommandDeadlineExceeded(f"command {command!r} expired before execution")

    def _invoke_motion_action(self, command: str, payload, *, commit_guard):
        """解析兼容载荷并调用对应机器人动作方法。"""
        if isinstance(payload, dict):
            action = payload["action"]
            layout = payload.get("layout")
            arms = payload.get("arms")
        else:
            # 布局契约前直接写控制队列的裸向量；仅作为内部兼容入口保留。
            action, layout, arms = payload, None, None
        options = {"commit_guard": commit_guard}
        if layout is not None:
            options["layout"] = layout
        if arms is not None:
            options["arms"] = arms
        return getattr(self.robot, command)(action, **options)

    def robot_execute(self, flat_action, *, layout=None, arms=None):
        """直接下发动作指令并等待控制线程回执（同步校验维度 / 段名 / 作用域）。

        ``layout`` / ``arms`` 见 ``BaseRobot.execute``（layout 缺省 = ``joint+gripper``，
        arms 缺省 = 全部臂）；``layout="pose"`` / ``"pose_delta"`` 由 robot 在控制线程解算，
        失败只影响该条命令且不改既有目标。
        """
        self._check_payload(flat_action, layout=layout, arms=arms)
        debug_print(self.robot.name, f"HTTP 收到命令: execute dim={len(flat_action)} layout={layout}", "INFO")
        self._queue_motion("execute", {"action": flat_action, "layout": layout, "arms": arms})

    def robot_rollout(self, flat_action, *, layout=None, arms=None):
        """推理闭环：入队并等待控制线程执行（同步校验 + **遥操作中同步拒绝**）。

        **遥操作（人工接管，不分模式）进行中** → 抛 ``TakeoverActiveError``（server 映射 HTTP 409）：
        从臂 target 由人工决定，推理下发必须让位；控制线程执行时 ``BaseRobot.rollout()``
        **再判一次**（权威）——两次判定之间遥操作状态可能变化，以控制线程为准。
        ``layout`` / ``arms`` 语义同 ``robot_execute``。
        """
        self._check_payload(flat_action, layout=layout, arms=arms)
        if self.robot.teleop_enabled:
            raise TakeoverActiveError("teleop (human takeover) active: rollout refused")
        debug_print(self.robot.name, f"HTTP 收到命令: rollout dim={len(flat_action)} layout={layout}", "INFO")
        self._queue_motion("rollout", {"action": flat_action, "layout": layout, "arms": arms})

    def robot_safe_stop(self):
        """安全停止（软停：停发指令并保持位姿、不断电；幂等、失败安全）：入队，由控制线程执行。"""
        debug_print(self.robot.name, "HTTP 收到命令: safe_stop（急停）", "INFO")
        self.commands.put(("safe_stop", None))

    def robot_set_teleop(self, enabled: bool, mode: str | None = None):
        """设置遥操作（``enabled``：True=遥操作 / False=程控；``mode``：映射模式）：入队，控制线程执行。

        ``mode`` 为 ``absolute``（缺省，主臂绝对位姿直连）或 ``delta``（**人工接管**：以接管
        瞬间的主 / 从位姿为锚点，只叠加主臂增量）——具体语义与锚点采样见 ``BaseRobot``。
        """
        debug_print(self.robot.name, f"HTTP 收到命令: teleop enabled={bool(enabled)} mode={mode}", "INFO")
        self.commands.put(("teleop", (bool(enabled), mode)))

    def robot_capture_start(self):
        """开始一轮采集（episode 开始）：入队，由观测线程置 capturing=True。

        ≤ 1/``OBS_HZ`` 生效；与运动指令**无跨队列顺序保证**（见模块 docstring）。
        """
        debug_print(self.robot.name, "HTTP 收到命令: capture/start（开始采集）", "INFO")
        self.capture_commands.put(("capture_start", None))

    def robot_capture_end(self):
        """结束一轮采集（episode 结束）：入队，由观测线程置 capturing=False 并保存。

        ≤ 1/``OBS_HZ`` 生效；与运动指令**无跨队列顺序保证**（见模块 docstring）。
        """
        debug_print(self.robot.name, "HTTP 收到命令: capture/end（结束采集）", "INFO")
        self.capture_commands.put(("capture_end", None))

    def robot_capture_cancel(self):
        """取消尚未封闭的当前采集：入队，由观测线程停止录制并丢弃本轮文件。"""
        debug_print(self.robot.name, "收到命令: capture/cancel（取消并丢弃本轮）", "INFO")
        self.capture_commands.put(("capture_cancel", None))

    def robot_capture_sync(self, meta: dict):
        """同步采集元信息（operator / task_name / description 等）到 collector：入队。

        元信息由 adapter 的 ``capture sync``（POST /v1/capture/sync）从 console / web
        同步进来；collector 在结束一轮采集写同名 JSON 元信息时附加。
        含系统字段的请求在入队前抛出 ValueError，不部分应用。
        """
        self._recorder.validate_meta(meta)
        debug_print(self.robot.name, f"HTTP 收到命令: capture/sync meta={meta}", "INFO")
        self.capture_commands.put(("capture_sync", dict(meta or {})))

    def health(self) -> dict:
        """健康检查：就绪（硬件 + 必需 worker 存活 + 无错误）+ 最近错误 + 控制频率。

        ``control_hz`` = 名义控制频率（控制线程 ``HZ``）；``measured_hz`` = 控制线程最近
        窗口实测帧率（含 step 耗时与 sleep 抖动，更能反映真实控制节奏）。相机 / 落盘
        卡顿分别影响相机 / writer 线程，不体现在 ``measured_hz``。

        ``loop_error`` 覆盖「控制线程在转、但硬件已持续读不出来」的降级态（连续 step
        失败超阈值）：否则这种情况只有日志，Edge 会看到 ok 并继续下发 execute / rollout。

        ``ready`` 已含控制/观测线程、多频状态采样路径和相机首帧就绪；这些内部状态不另设
        同义 health 顶层字段。``streams`` 同时提供机械臂状态与逐相机的目标/实测采样频率；
        这是源头运行诊断，不代替 MCAP 的落盘时间戳。
        """
        with self._metrics_lock:
            metrics_now = time.perf_counter()
            measured_state_hz = self._measured_hz_or_none(self._state_periods)
            measured_observation_hz = self._measured_hz_or_none(self._observe_periods)
            state_last_sample_age_s = round(metrics_now - self._state_prev_t, 3) if self._state_prev_t else None
            observation_last_sample_age_s = (
                round(metrics_now - self._observe_prev_t, 3) if self._observe_prev_t else None
            )
        with self._camera_lock:
            camera_now = time.perf_counter()
            camera_errors = dict(self._camera_errors)
            camera_ready = set(self._camera_frames) == set(self.robot.IMAGE_NAMES)
            cameras = {}
            for name in self.robot.IMAGE_NAMES:
                profile = self._camera_profiles[name]
                last_sample = self._camera_prev_t.get(name, 0.0)
                cameras[name] = {
                    "stream_hz": float(profile["stream_fps"]),
                    "read_hz": float(profile["read_hz"]),
                    "measured_hz": self._measured_hz_or_none(self._camera_periods.get(name, ())),
                    "last_sample_age_s": round(camera_now - last_sample, 3) if last_sample else None,
                    "error": camera_errors.get(name),
                }
        camera_error = next(iter(camera_errors.values()), None)
        err = self.last_error or self.loop_error or self.state_error or camera_error or self.robot.last_error
        return {
            "ready": (
                self.robot.ready
                and self.loop_alive
                and self.observe_alive
                and self.state_alive
                and camera_ready
                and err is None
            ),
            "last_error": err,
            "control_hz": self.control_hz,
            "measured_hz": self.measured_hz,
            "teleop_enabled": bool(self.robot.teleop_enabled),
            "teleop_mode": self.robot.teleop_mode if self.robot.teleop_enabled else None,
            "streams": {
                "enabled": True,
                "state_hz": self.STATE_HZ,
                "measured_state_hz": measured_state_hz,
                "state_last_sample_age_s": state_last_sample_age_s,
                "leader_read_hz": self.LEADER_HZ,
                "observation_hz": self.OBS_HZ,
                "measured_observation_hz": measured_observation_hz,
                "observation_last_sample_age_s": observation_last_sample_age_s,
                "cameras": cameras,
                "camera_errors": camera_errors,
            },
        }

    @property
    def control_hz(self) -> float:
        """名义控制频率（控制线程 ``HZ``，sleep 补偿逼近）。"""
        return float(self.HZ)

    @property
    def measured_hz(self) -> float:
        """控制线程实测帧率（最近窗口平均周期倒推）；无样本时回退名义 HZ。"""
        with self._metrics_lock:
            return self._measured_hz(self._control_periods, self.HZ)

    @property
    def measured_observe_hz(self) -> float:
        """预览组装线程实测帧率；无样本时回退名义 OBS_HZ。"""
        with self._metrics_lock:
            return self._measured_hz(self._observe_periods, self.OBS_HZ)

    @staticmethod
    def _measured_hz(periods: deque[float], nominal_hz: float) -> float:
        """由周期窗口平均值倒推实测频率（无样本时回退名义频率）。"""
        if not periods:
            return float(nominal_hz)
        return 1.0 / (sum(periods) / len(periods))

    @staticmethod
    def _measured_hz_or_none(periods) -> float | None:
        """Return an observed rate only after at least one complete sample interval."""
        if not periods:
            return None
        return 1.0 / (sum(periods) / len(periods))

    def capture_status(self) -> dict:
        """当前采集状态与 recorder 诊断。

        元信息包含 collector identity/layout 与 ``capture sync`` 同步字段（如 ``operator`` /
        ``task_name``——**不另设同义顶层字段**，消费方直接读 ``meta``）。上一轮的
        ``meta.recording`` 摘要从 meta 视图过滤，当前 writer 诊断单独以顶层 ``recording`` 上报，
        避免上一 episode 摘要与当前运行态混淆。本端点同时**合并**原 ``data_status`` 的数据目录。
        仅录制的 ``signal_layouts`` 留在 episode JSON，不向在线状态透传。
        """
        meta = self._recorder.meta or {}
        # The previous-episode summary remains in the recorder's meta view. The HTTP status uses
        # recorder.status() below for the current writer and filters the stale summary from meta.
        meta.pop("recording", None)
        meta.pop("signal_layouts", None)
        with self._head_skip_lock:
            head_skip = None if self._head_skip is None else {"skipped": self._head_skip["skipped"]}
        return {
            "running": self.capturing,
            "meta": meta,
            "data_dir": str(self._recorder.save_dir.resolve()),
            "recording": self._recorder.status(),
            "head_skip": head_skip,
        }

    def observe(self) -> dict:
        """最新原始观测副本（观测线程每拍保留；只读，不推进）。

        共享内存发布等其它消费方一律读本副本。运行时组合状态/相机缓存，不重复触发硬件取数。
        """
        return self.observation

    # ---- 生命周期 ----------------------------------------------------------------------
    def _inject_control_layout(self) -> None:
        """把各执行控制器的控制配置注入 collector（采集 JSON 的 ``control``）。

        **必须在 ``robot.connect()`` 之后调用**：重力前馈在 ``connect()`` 里才装载，角色
        （leader / follower）同样在此时定型；构造期注入会把未连接的缺省值误当成实际配置。
        """
        robot_control = getattr(self.robot, "control_layout", None)
        if callable(robot_control):
            self._recorder.set_control_layout(robot_control())

    def start(self):
        """启动：连接机器人并事务式拉起控制、相机与观测线程。"""
        if self._running:
            return
        if self._stop_incomplete:
            raise RuntimeError("Previous stop did not complete; retry stop() before start()")
        self.robot.invalidate_motion_state()
        self.observation = {}
        self.robot.connect()
        self._inject_control_layout()  # 控制配置在 connect() 后才定型（重力前馈此时装载）
        with self._camera_lock:
            self._camera_frames.clear()
            self._camera_errors.clear()
            for periods in self._camera_periods.values():
                periods.clear()
            self._camera_prev_t = {name: 0.0 for name in self.robot.IMAGE_NAMES}
        with self._metrics_lock:
            self._control_periods.clear()
            self._control_prev_t = 0.0
            self._state_periods.clear()
            self._state_prev_t = 0.0
            self._observe_periods.clear()
            self._observe_prev_t = 0.0
        self._state_phase = self.HZ - self.STATE_HZ
        self._leader_phase = self.HZ - self.LEADER_HZ
        self._running = True
        started = []
        try:
            self._control_thread = threading.Thread(
                target=self._control_loop, daemon=True, name=f"{self.robot.name}-control"
            )
            self._observe_thread = threading.Thread(
                target=self._observe_loop, daemon=True, name=f"{self.robot.name}-observe"
            )
            self._camera_threads = {
                name: threading.Thread(
                    target=self._camera_loop,
                    args=(name, profile),
                    daemon=True,
                    name=f"{self.robot.name}-camera-{name}",
                )
                for name, profile in self._camera_profiles.items()
            }
            workers = [("control", self._control_thread, 2.0)]
            workers.extend((f"camera:{name}", thread, 6.0) for name, thread in self._camera_threads.items())
            workers.append(("observe", self._observe_thread, 6.0))
            for worker in workers:
                worker[1].start()
                started.append(worker)
        except BaseException as start_error:  # noqa: BLE001 thread startup can fail after earlier workers started
            self._running = False
            alive = []
            for name, thread, timeout in reversed(started):
                thread.join(timeout=timeout)
                if thread.is_alive():
                    alive.append((name, thread))
            if alive:
                self._stop_incomplete = True
                self._control_thread = next((thread for name, thread in alive if name == "control"), None)
                self._observe_thread = next((thread for name, thread in alive if name == "observe"), None)
                self._camera_threads = {
                    name.removeprefix("camera:"): thread for name, thread in alive if name.startswith("camera:")
                }
                raise RuntimeError(
                    "Worker startup failed and cleanup timed out; refusing to disconnect hardware: "
                    + ", ".join(name for name, _thread in alive)
                ) from start_error
            self._control_thread = None
            self._observe_thread = None
            self._camera_threads = {}
            try:
                self.robot.disconnect()
            except Exception as disconnect_error:
                self._stop_incomplete = True
                raise RuntimeError("Worker startup failed and hardware disconnect also failed") from disconnect_error
            raise

    def stop(self):
        """停止：排空已打开的 episode，退出各线程并断开机器人。

        观测或相机线程可能正阻塞在取帧，故给其更长的 join 超时。任何仍可能访问硬件的
        worker 超时都拒绝断开硬件，调用方可稍后重试 stop，避免后台线程访问已释放的 SDK。
        观测线程正常退出后，本线程先消费已接受的采集命令，再决定 finish / cancel。
        """
        self._running = False
        alive = []
        if self._control_thread is not None:
            self._control_thread.join(timeout=2.0)
            if self._control_thread.is_alive():
                alive.append("control")
            else:
                self._control_thread = None
        remaining_cameras = {}
        for name, thread in self._camera_threads.items():
            thread.join(timeout=6.0)
            if thread.is_alive():
                alive.append(f"camera:{name}")
                remaining_cameras[name] = thread
        self._camera_threads = remaining_cameras
        if self._observe_thread is not None:
            self._observe_thread.join(timeout=6.0)
            if self._observe_thread.is_alive():
                alive.append("observe")
            else:
                self._observe_thread = None
        # Once the observe worker has stopped, this thread becomes the sole capture-command
        # consumer. Honour commands already accepted before shutdown (especially cancel and
        # metadata sync) before choosing the episode's terminal operation.
        if self._observe_thread is None:
            self._drain_capture_commands()
            self.capturing = False
            self._finish_head_skip()
            if self._episode_open:
                self._episode_open = False
                self._episode_finalizing = True
            if self._episode_finalizing:
                try:
                    self._recorder.finish(timeout=self.RECORDER_STOP_TIMEOUT_S)
                except TimeoutError:
                    alive.append("recorder")
                else:
                    try:
                        self._flush_deferred_capture_meta()
                    except Exception:
                        self._stop_incomplete = True
                        raise
                    else:
                        self._episode_finalizing = False
                self._record_recorder_error()
        if alive:
            self._stop_incomplete = True
            raise TimeoutError(f"Shutdown did not complete; refusing to disconnect hardware: {', '.join(alive)}")
        try:
            self.robot.disconnect()
        except Exception:
            self._stop_incomplete = True
            raise
        else:
            self._stop_incomplete = False

    def _control_loop(self):
        """控制线程：以 HZ 推进 action，并在同一拍末尾按 STATE_HZ 采样 qpos/action。

        本线程是机械臂控制回路的唯一执行者（不碰相机 / 采集）；相机读取与落盘
        分别由相机线程和 writer 线程处理，机械臂仍按 HZ 稳定步进。
        """
        interval = 1.0 / self.HZ
        self.loop_alive = True
        self.state_alive = False
        debug_print(self.robot.name, f"env control loop started @ {self.HZ:.1f}Hz", "INFO")
        self._control_prev_t = time.perf_counter()
        try:
            while self._running:
                t0 = time.perf_counter()
                state_due = self._rate_due("_state_phase", self.STATE_HZ)
                state_gate = self._head_skip if state_due else None
                state_admission = self._recorder.admission() if state_due else None
                leader_due = self._rate_due("_leader_phase", self.LEADER_HZ)
                step_error = None
                state_error = None
                state = None
                # Keep the successful action write and its follower feedback read inside one
                # controller critical section. They are sequential SDK operations, but no other
                # env caller can insert a control access between them.
                with self._robot_io_lock:
                    try:
                        self._step_robot_locked(refresh_teleop=leader_due)
                    except Exception as exc:  # noqa: BLE001 单帧异常不拖垮循环
                        step_error = exc
                    else:
                        if state_due:
                            try:
                                state = self.robot.sample_state_event()
                                BaseRobot.validate_state_event(state)
                            except Exception as exc:  # noqa: BLE001 下一次状态拍重试
                                self.robot.invalidate_motion_state()
                                state_error = exc
                if step_error is None:
                    self._step_ok()
                else:
                    self._step_failed(step_error)
                if state_due:
                    if step_error is not None:
                        self._record_head_skip_source_drop("state", sampled_gate=state_gate, admission=state_admission)
                    elif state_error is not None:
                        self.state_error = f"state sample failed: {state_error}"
                        self._record_head_skip_source_drop("state", sampled_gate=state_gate, admission=state_admission)
                    else:
                        self.state_error = None
                        self.state_alive = True
                        state_now = time.perf_counter()
                        with self._metrics_lock:
                            if self._state_prev_t:
                                self._state_periods.append(state_now - self._state_prev_t)
                            self._state_prev_t = state_now
                        if not self._buffer_head_skip_event("state", state, sampled_gate=state_gate):
                            admission = state_admission or (state_gate or {}).get("released_admission")
                            if admission is not None:
                                try:
                                    self._recorder.publish_state(state, admission=admission)
                                except Exception as exc:  # noqa: BLE001 recorder failure must not stop control
                                    self.last_error = f"recording state publish failed: {type(exc).__name__}: {exc}"
                now = time.perf_counter()
                # 帧间隔（含 step + sleep 补偿，首帧仅 step 无 sleep，窗口平均可忽略）
                with self._metrics_lock:
                    self._control_periods.append(now - self._control_prev_t)
                    self._control_prev_t = now
                sleep = interval - (now - t0)
                if sleep > 0:
                    time.sleep(sleep)

        finally:
            self.loop_alive = False
            self.state_alive = False

    def _rate_due(self, phase_name: str, rate: float) -> bool:
        """把低频任务确定性映射到控制拍；不补发错过的控制拍。"""
        phase = getattr(self, phase_name) + rate
        if phase + 1e-12 < self.HZ:
            setattr(self, phase_name, phase)
            return False
        setattr(self, phase_name, phase - self.HZ)
        return True

    def _camera_loop(self, name: str, profile: dict):
        """每个 worker 独占一台相机，按 read_hz 更新最新帧并独立送入 recorder。"""
        interval = 1.0 / self._positive_number(profile.get("read_hz"), f"cameras.profiles.{name}.read_hz")
        deadline = time.monotonic()
        while self._running:
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            if not self._running:
                break
            sampled_gate = self._head_skip
            admission = self._recorder.admission()
            try:
                frame = self.robot.get_observation_frame(name)
                if frame["color"] is None:
                    raise ValueError(f"camera frame {name!r} has no color payload")
                sample_now = time.perf_counter()
            except Exception as exc:  # noqa: BLE001 单路失败不得拖垮其它相机/控制流
                with self._camera_lock:
                    self._camera_errors[name] = f"{type(exc).__name__}: {exc}"
                self._record_head_skip_source_drop(f"image:{name}", sampled_gate=sampled_gate, admission=admission)
            else:
                # Validate the producer contract even while idle. Otherwise a custom camera that
                # omits its capture timestamp can make health.ready true, then fail only after an
                # episode has already admitted state/other-camera events.
                try:
                    event = self.robot.frames_observation({name: frame})
                    BaseRobot.validate_camera_event(event, name)
                except Exception as exc:  # noqa: BLE001 failed event construction is a source loss
                    camera_error = f"camera event assembly failed for {name}: {type(exc).__name__}: {exc}"
                    with self._camera_lock:
                        self._camera_errors[name] = camera_error
                    self._record_head_skip_source_drop(f"image:{name}", sampled_gate=sampled_gate, admission=admission)
                else:
                    with self._camera_lock:
                        self._camera_frames[name] = {"color": frame["color"]}
                        previous = self._camera_prev_t[name]
                        if previous:
                            self._camera_periods[name].append(sample_now - previous)
                        self._camera_prev_t[name] = sample_now
                        self._camera_errors.pop(name, None)
                    if not self._buffer_head_skip_event(f"image:{name}", event, sampled_gate=sampled_gate):
                        current_admission = admission or (sampled_gate or {}).get("released_admission")
                        if current_admission is not None:
                            try:
                                self._recorder.publish_image(event, name=name, admission=current_admission)
                            except Exception as exc:  # noqa: BLE001 recorder failure must not masquerade as camera failure
                                self.last_error = (
                                    f"recording image publish failed for {name}: {type(exc).__name__}: {exc}"
                                )
            deadline += interval
            late = time.monotonic() - deadline
            if late > 0:
                deadline += (int(late / interval) + 1) * interval

    def _step_ok(self):
        """step 成功：清零连续失败计数；已上报的 loop_error 随之清除（health 复位）。"""
        if self._step_error_streak == 0:
            return
        self._step_error_streak = 0
        if self.loop_error is not None:
            self.loop_error = None
            debug_print(self.robot.name, "env step recovered（health 恢复正常）", "INFO")

    def _step_failed(self, exc: Exception):
        """step 失败：计数 + 打日志（只在首次与达阈值时各一次，不刷屏）。

        达 ``STEP_ERROR_LIMIT`` 后置 ``loop_error``，由 ``/v1/health`` 上报为不健康；
        一旦有一帧成功就清零并清除，不需要人工重启。
        """
        self._step_error_streak += 1
        if self._step_error_streak in (1, self.STEP_ERROR_LIMIT):
            debug_print(self.robot.name, f"env step error ({self._step_error_streak}): {exc}", "ERROR")
        if self._step_error_streak >= self.STEP_ERROR_LIMIT:
            self.loop_error = f"env step failed {self._step_error_streak}x consecutively: {exc}"

    def _observe_loop(self):
        """观测线程：以 OBS_HZ 驱动预览组合/发布并管理 episode 生命周期。

        相机读取和磁盘写入不在本线程。
        """
        interval = 1.0 / self.OBS_HZ
        self.observe_alive = True
        debug_print(self.robot.name, f"env observe loop started @ {self.OBS_HZ:.1f}Hz", "INFO")
        with self._metrics_lock:
            self._observe_prev_t = 0.0
        try:
            while self._running:
                t0 = time.perf_counter()
                try:
                    self.step_observe()
                except Exception as exc:  # noqa: BLE001 预览或采集命令异常不拖垮循环
                    debug_print(self.robot.name, f"env observe step error: {exc}", "ERROR")
                now = time.perf_counter()
                self._warn_slow_observe(now - t0)
                sleep = interval - (now - t0)
                if sleep > 0:
                    time.sleep(sleep)

        finally:
            self.observe_alive = False

    def _warn_slow_observe(self, elapsed: float):
        """预览观测慢帧告警：超过阈值告警，最多每秒一条。"""
        if elapsed < self.OBS_SLOW_FRAME_S:
            return
        now = time.perf_counter()
        if now - self._slow_observe_warn_t < 1.0:
            return
        self._slow_observe_warn_t = now
        with self._metrics_lock:
            last_sample_at = self._observe_prev_t
            has_successful_interval = bool(self._observe_periods)
        if has_successful_interval and last_sample_at:
            sample_context = (
                f"recent successful cadence {self.measured_observe_hz:.1f}Hz, "
                f"last sample {now - last_sample_at:.2f}s ago"
            )
        else:
            sample_context = "no successful observation samples"
        debug_print(
            self.robot.name,
            f"observe frame took {elapsed:.2f}s ({sample_context})",
            "WARNING",
        )

    def _drain_commands(self):
        """取出本拍运动指令；execute/rollout 的回执在控制线程同步完成。"""
        while True:
            try:
                item = self.commands.get_nowait()
            except queue.Empty:
                break
            cmd, payload, *rest = item
            receipt = rest[0] if rest else None
            state = {
                "committed": False,
                "committing": False,
                "commit_error": None,
                "precommit_error": None,
                "open": True,
                "owner_thread": threading.get_ident(),
                "lock": threading.RLock(),
                "receipt_lock_held": False,
            }
            completion_error = None

            def commit_guard(commit, *, _state=state, _cmd=cmd, _receipt=receipt):
                if threading.get_ident() != _state["owner_thread"]:
                    raise CommandGuardInactiveError(f"command {_cmd!r} commit guard must run on the control thread")
                with _state["lock"]:
                    if not _state["open"]:
                        raise CommandGuardInactiveError(f"command {_cmd!r} commit guard is no longer active")
                    if _state["committed"] or _state["committing"]:
                        raise CommandGuardReuseError(f"command {_cmd!r} commit guard may only successfully commit once")
                    if _receipt is None:
                        _state["committing"] = True
                        try:
                            commit()
                        except BaseException as exc:
                            _state["commit_error"] = exc
                            _state["committing"] = False
                            raise
                        _state["committing"] = False
                        _state["committed"] = True
                    else:
                        if not _state["receipt_lock_held"]:
                            _receipt.lock.acquire()
                        try:
                            self._require_active_receipt(_receipt, _cmd)
                            _state["precommit_error"] = None
                            _state["committing"] = True
                            # Once commit starts, keep the caller behind this lock until the final receipt.
                            _state["receipt_lock_held"] = True
                            commit()
                            _state["committing"] = False
                            _state["committed"] = True
                        except BaseException as exc:
                            if _state["committing"]:
                                _state["commit_error"] = exc
                            elif _state["commit_error"] is None:
                                _state["precommit_error"] = exc
                            _state["committing"] = False
                            if not _state["receipt_lock_held"]:
                                _receipt.lock.release()
                            raise

            def complete(error=None, *, _state=state, _receipt=receipt):
                with _state["lock"]:
                    _state["open"] = False
                if _receipt is None:
                    return
                try:
                    self._complete_receipt(_receipt, error)
                finally:
                    if _state["receipt_lock_held"]:
                        _state["receipt_lock_held"] = False
                        _receipt.lock.release()

            def execution_error(error):
                worker_error = CommandExecutionError(str(error))
                worker_error.__cause__ = error
                return worker_error

            try:
                if receipt is not None:
                    with receipt.lock:
                        self._require_active_receipt(receipt, cmd)
                if cmd == "reset":
                    self.robot.reset()
                elif cmd in ("execute", "rollout"):
                    result = self._invoke_motion_action(cmd, payload, commit_guard=commit_guard)
                    with state["lock"]:
                        state["open"] = False
                        committed = state["committed"]
                        commit_error = state["commit_error"]
                        precommit_error = state["precommit_error"]
                    if receipt is not None and not committed:
                        if commit_error is not None:
                            raise execution_error(commit_error)
                        if precommit_error is not None:
                            raise precommit_error
                    if cmd == "execute":
                        if receipt is not None and not committed:
                            raise TypeError("execute did not invoke commit_guard")
                    elif not result:
                        if committed:
                            raise TypeError("rollout returned False after commit_guard was invoked")
                        completion_error = TakeoverActiveError("teleop (human takeover) active: rollout refused")
                        debug_print(self.robot.name, "rollout ignored: teleop (human takeover) active.", "WARNING")
                    elif receipt is not None and not committed:
                        raise TypeError("rollout did not invoke commit_guard")
                elif cmd == "safe_stop":
                    self.robot.safe_stop()
                elif cmd == "teleop":
                    enabled, mode = payload
                    if not enabled:
                        self.robot.disable_teleop()
                    elif mode:
                        self.robot.enable_teleop(mode)
                    else:
                        self.robot.enable_teleop()
                else:
                    debug_print(self.robot.name, f"unknown command '{cmd}' ignored", "WARNING")
            except CommandDeadlineExceeded as exc:
                with state["lock"]:
                    committed = state["committed"]
                    commit_error = state["commit_error"]
                if committed or commit_error is not None:
                    failure = exc if committed else commit_error
                    self.last_error = f"command '{cmd}' failed: {failure}"
                    debug_print(self.robot.name, f"command '{cmd}' failed: {failure}", "ERROR")
                    complete(execution_error(failure))
                else:
                    debug_print(self.robot.name, f"command '{cmd}' dropped: caller deadline exceeded", "WARNING")
                    complete(exc)
            except ValueError as exc:
                with state["lock"]:
                    committed = state["committed"]
                    commit_error = state["commit_error"]
                if receipt is not None and not committed and commit_error is None:
                    debug_print(self.robot.name, f"command '{cmd}' rejected: {exc} (target unchanged)", "WARNING")
                    complete(exc)
                else:
                    failure = commit_error if not committed and commit_error is not None else exc
                    self.last_error = f"command '{cmd}' failed: {failure}"
                    debug_print(self.robot.name, f"command '{cmd}' failed: {failure}", "ERROR")
                    complete(execution_error(failure))
            except Exception as exc:  # noqa: BLE001
                with state["lock"]:
                    commit_error = state["commit_error"]
                failure = execution_error(exc) if commit_error is exc else exc
                self.last_error = f"command '{cmd}' failed: {exc}"
                debug_print(self.robot.name, f"command '{cmd}' failed: {exc}", "ERROR")
                complete(failure)
            except BaseException as exc:  # noqa: BLE001
                self.last_error = f"command '{cmd}' failed: {exc}"
                complete(exc)
                raise
            else:
                complete(completion_error)
            finally:
                with state["lock"]:
                    state["open"] = False

    def _drain_capture_commands(self):
        """取出本拍全部采集指令；数据写入委托 writer，metadata / cleanup 委托 recorder。"""
        while True:
            try:
                cmd, payload = self.capture_commands.get_nowait()
            except queue.Empty:
                break
            try:
                if cmd == "capture_start":
                    if not self.capturing:
                        self._finish_capture_if_needed()
                        self.capturing = True
                        if not self._episode_open:
                            self._arm_head_skip()
                elif cmd == "capture_end":
                    self.capturing = False
                    self._finish_head_skip()
                elif cmd == "capture_cancel":
                    self.capturing = False
                    self._finish_head_skip(cancelled=True)
                    self._cancel_capture()
                elif cmd == "capture_sync":
                    if (
                        self._episode_finalizing
                        or (not self.capturing and self._episode_open)
                        or not self._recorder.try_set_meta(payload)
                    ):
                        self._deferred_capture_meta.update(payload)
                else:
                    debug_print(self.robot.name, f"unknown capture command '{cmd}' ignored", "WARNING")
            except Exception as exc:  # noqa: BLE001 单条命令失败不阻断其余
                self.last_error = f"capture command '{cmd}' failed: {exc}"
                debug_print(self.robot.name, f"capture command '{cmd}' failed: {exc}", "ERROR")

    def _step_robot_locked(self, *, refresh_teleop: bool) -> None:
        """在已持有控制器锁时执行一拍，并按指定拍决定是否读取主臂目标。"""
        try:
            self._drain_commands()
            self.robot.step(refresh_teleop=refresh_teleop)
            if self._head_skip is not None:
                with self._head_skip_lock:
                    if self._head_skip is not None:
                        self._head_skip_motion_seen(self._head_skip)
        except Exception:
            self.robot.invalidate_motion_state()
            raise

    def step_control(self):
        """直接执行一个控制/状态拍；常驻运行时由控制 worker 调度。"""
        with self._robot_io_lock:
            self._step_robot_locked(refresh_teleop=True)
            self.robot.sample_state_event()

    def step_observe(self):
        """观测拍：组装最新状态/帧 → 更新预览副本 → 帧回调，并管理 episode 生命周期。

        组装公开预览；帧回调读 ``self.observation`` 副本，不重复触发取数。首个状态快照尚未产生或共享缓存已失效时，
        本拍无观测；正常控制更新期间继续使用上一份完整快照。组装时若状态缓存因并发失败而
        处于失效状态，本拍观测会被丢弃；当前不检测无异常的控制停滞。

        观测帧的 ``timestamp`` 由机器人观测组装（本线程）在打帧时写入，故帧时刻反映
        观测节奏（``OBS_HZ``），不是控制拍的机械臂采样时刻。
        """
        self._drain_capture_commands()
        # episode 收尾不依赖本拍机械臂状态或相机取帧成功。
        self._finish_capture_if_needed()
        self._reconcile_recorder_finalization()
        # writer 可能在上一拍之后异步失败；错误收敛不能依赖本拍仍能取得状态/相机。
        if self._stop_failed_capture_if_needed():
            return
        # 逐流 producer 只依赖 recorder admission，不依赖预览是否已凑齐全部相机首帧。
        self._start_capture_if_needed()
        with self._camera_lock:
            if set(self._camera_frames) != set(self.robot.IMAGE_NAMES):
                return
            frames = dict(self._camera_frames)
        observation = self.robot.build_observation(frames)
        if observation is None:
            return  # 当前无有效状态快照：本拍不出观测，下一拍重试
        self.observation = observation  # 保留最新完整观测副本
        observation_now = time.perf_counter()
        with self._metrics_lock:
            if self._observe_prev_t:
                self._observe_periods.append(observation_now - self._observe_prev_t)
            self._observe_prev_t = observation_now
        if self.on_frame is not None:
            self.on_frame(self.observation)

    def _start_capture_if_needed(self) -> None:
        """Start admission once per requested episode, independently of preview readiness."""
        if not self.capturing or self._episode_open or self._episode_finalizing:
            return
        if not self._head_skip_release():
            self._head_skip["skipped"] += 1
            return
        self._flush_deferred_capture_meta()
        try:
            self._recorder.start()
        except Exception as exc:
            # start() has reclaimed its writer. Close the request to avoid retrying every observe
            # tick, and keep the failure sticky for health/capture status. A timed-out writer may
            # still be cleaning up; reuse the finalization state so capture_sync stays non-blocking.
            self.capturing = False
            self._episode_finalizing = self._recorder.settling
            self._recorder_error_seen = getattr(self._recorder, "error", None)
            self.last_error = f"recording failed to start: {exc}"
            with self._head_skip_lock:
                self._head_skip = None
            raise
        self._episode_open = True
        try:
            with self._head_skip_lock:
                if self._head_skip is not None:
                    admission = self._recorder.admission()
                    for stream, count in self._head_skip["dropped"].items():
                        for _ in range(count):
                            self._recorder.record_source_drop(stream, admission=admission)
                    for event in self._head_skip["pending"]["state"]:
                        self._recorder.publish_state(event, admission=admission)
                    for name in self.robot.IMAGE_NAMES:
                        for event in self._head_skip["pending"][f"image:{name}"]:
                            self._recorder.publish_image(event, name=name, admission=admission)
                    self._head_skip["released_admission"] = admission
                    self._head_skip = None
        except Exception as exc:
            with self._head_skip_lock:
                self._head_skip = None
            self.capturing = False
            self.last_error = f"recording head skip replay failed: {type(exc).__name__}: {exc}"
            self._cancel_capture()
            raise
        self._recorder_error_seen = None

    def _arm_head_skip(self) -> None:
        """采集开始时，以最近一次有效主手读数武装遥操作首段静止帧闸门。"""
        with self._head_skip_lock:
            self._head_skip = None
        if not self._head_skip_cfg["enabled"]:
            return
        sample = self.robot.teleop_master_sample()
        if sample is None:
            return
        joints, gripper = sample
        with self._head_skip_lock:
            self._head_skip = {
                "ref_joints": np.asarray(joints, dtype=np.float64).copy(),
                "ref_gripper": np.asarray(gripper, dtype=np.float64).copy(),
                "skipped": 0,
                "motion_seen": False,
                "dropped": {stream: 0 for stream in self._recorder.capacities},
                "pending": {
                    "state": [],
                    **{f"image:{name}": [] for name in self.robot.IMAGE_NAMES},
                },
            }
        debug_print(
            self.robot.name,
            "capture head skip armed; waiting for master motion "
            f"(joint_eps={self._head_skip_cfg['joint_eps']}, gripper_eps={self._head_skip_cfg['gripper_eps']})",
            "INFO",
        )

    def _head_skip_release(self) -> bool:
        """主手发生有效移动或遥操作关闭时释放闸门。"""
        state = self._head_skip
        if state is None:
            return True
        if not self.robot.teleop_enabled:
            self._release_head_skip(state, "teleop disabled")
            return True
        if state["motion_seen"]:
            self._release_head_skip(state, "master motion")
            return True
        sample = self.robot.teleop_master_sample()
        if sample is None:
            return False
        joint_delta, gripper_delta = self._head_skip_delta(state, sample)
        if joint_delta <= self._head_skip_cfg["joint_eps"] and gripper_delta <= self._head_skip_cfg["gripper_eps"]:
            return False
        self._release_head_skip(state, f"motion joint={joint_delta:.3f}, gripper={gripper_delta:.3f}")
        return True

    @staticmethod
    def _head_skip_delta(state: dict, sample: tuple) -> tuple[float, float]:
        joints, gripper = sample
        joint_delta = float(np.max(np.abs(np.asarray(joints, dtype=np.float64) - state["ref_joints"])))
        gripper_delta = float(np.max(np.abs(np.asarray(gripper, dtype=np.float64) - state["ref_gripper"])))
        return joint_delta, gripper_delta

    def _head_skip_motion_seen(self, gate: dict) -> bool:
        if gate["motion_seen"] or not self.robot.teleop_enabled:
            gate["motion_seen"] = True
            return True
        sample = self.robot.teleop_master_sample()
        if sample is None:
            return False
        joint_delta, gripper_delta = self._head_skip_delta(gate, sample)
        gate["motion_seen"] = (
            joint_delta > self._head_skip_cfg["joint_eps"] or gripper_delta > self._head_skip_cfg["gripper_eps"]
        )
        return gate["motion_seen"]

    def _buffer_head_skip_event(self, stream: str, event: dict, *, sampled_gate: dict | None) -> bool:
        """Preserve events from first detected motion until recorder admission opens."""
        with self._head_skip_lock:
            gate = self._head_skip
            if gate is None:
                return False
            if gate is not sampled_gate:
                return True  # The event was sampled before this gate was armed.
            if not gate["motion_seen"]:
                if stream != "state" and self.robot.teleop_enabled:
                    return True
                if not self._head_skip_motion_seen(gate):
                    return True
            pending = gate["pending"][stream]
            capacity = self._recorder.capacities[stream]
            if len(pending) >= capacity:
                gate["dropped"][stream] += 1
                if capacity == 1:
                    return True
                del pending[1]  # Keep the first motion event and the most recent events.
            pending.append(event)
            return True

    def _record_head_skip_source_drop(self, stream: str, *, sampled_gate: dict | None, admission) -> None:
        """Attribute losses after first motion to the same episode as buffered events."""
        with self._head_skip_lock:
            if sampled_gate is not None and self._head_skip is sampled_gate:
                if not sampled_gate["motion_seen"]:
                    self._head_skip_motion_seen(sampled_gate)
                if sampled_gate["motion_seen"]:
                    sampled_gate["dropped"][stream] += 1
                return
        current_admission = admission or (sampled_gate or {}).get("released_admission")
        self._recorder.record_source_drop(stream, admission=current_admission)

    def _release_head_skip(self, state: dict, reason: str) -> None:
        with self._head_skip_lock:
            state["motion_seen"] = True
        debug_print(
            self.robot.name,
            f"capture head skip released ({reason}); skipped {state['skipped']} observation ticks",
            "INFO",
        )

    def _finish_head_skip(self, *, cancelled: bool = False) -> None:
        """结束等待中的空轮次；未打开 recorder，因此不会产生 episode 文件。"""
        with self._head_skip_lock:
            state = self._head_skip
            self._head_skip = None
        if state is None:
            return
        action = "cancelled" if cancelled else "ended"
        timing = "after the head skip trigger" if state["motion_seen"] else "before master motion"
        debug_print(
            self.robot.name,
            f"capture {action} {timing}; skipped {state['skipped']} observation ticks and wrote no episode",
            "INFO" if cancelled else "WARNING",
        )

    def _finish_capture_if_needed(self) -> None:
        """封闭已打开 episode 的 admission；writer 在后台排空，不阻塞预览。"""
        if not self.capturing and self._episode_open:
            self._episode_open = False
            self._episode_finalizing = True
            self._recorder.finish(wait=False)

    def _reconcile_recorder_finalization(self) -> None:
        """writer 收尾完成后收敛错误；收尾期间预览和采集命令继续运行。"""
        if not self._episode_finalizing or self._recorder.settling:
            return
        self._record_recorder_error()
        # Do not retry backend deletion on the observation thread: an unhealthy filesystem can
        # block unlink indefinitely and stop preview/capture-command progress. Keep the sticky
        # error and residual artifact for the next writer's defensive cleanup or operator action.
        self._flush_deferred_capture_meta()
        self._episode_finalizing = False

    def _flush_deferred_capture_meta(self) -> None:
        """Apply metadata received while the previous writer was sealing to the next episode."""
        if not self._deferred_capture_meta:
            return
        payload = dict(self._deferred_capture_meta)
        self._recorder.set_meta(payload)
        self._deferred_capture_meta.clear()

    def _stop_failed_capture_if_needed(self) -> bool:
        """收敛异步 writer 失败，包括 seal 超时后才产生的终态错误。"""
        error = getattr(self._recorder, "error", None)
        if error is None or error == self._recorder_error_seen:
            return False
        self.capturing = False
        self._finish_head_skip(cancelled=True)
        if self._episode_open:
            self._episode_open = False
            self._episode_finalizing = True
            self._recorder.finish(wait=False)
        self._record_recorder_error()
        return True

    def _record_recorder_error(self) -> None:
        """把 recorder 终态错误提升为 env sticky error，供 health/status 明确上报。"""
        error = getattr(self._recorder, "error", None)
        if error is not None:
            self._recorder_error_seen = error
            self.last_error = f"recording failed: {error}"

    def _cancel_capture(self) -> None:
        """丢弃当前 episode；recorder 清空队列并让 writer 删除本轮文件。"""
        if not self._episode_open:
            return
        self._episode_open = False
        self._episode_finalizing = True
        self._recorder.cancel(wait=False)
