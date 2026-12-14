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

"""HttpShmAdapter —— HTTP + 共享内存中间件 adapter 的共享基类。

面向「受控子进程」机器人：硬件初始化与连接由独立 SDK 进程自维护，Edge 侧 adapter 只做
**薄客户端**，经两条通道通信：

- **HTTP 指令下行**：``execute`` / ``rollout`` / ``safe_stop`` / ``reset`` /
  ``set_teleop`` / 采集回合控制；
- **共享内存观测上行**：读取状态向量（``observations/qpos``，每臂「值 + 夹爪」）/ 实际执行向量
  （``action``，同维同布局）/ 可选实测与目标位姿（``observations/pose`` /
  ``observations/pose_target``）及 raw RGB 相机帧，
  编码为 Edge 契约的 JPEG；
- **状态查询**：``health`` 实时查询进程，``capture_status`` 按 HTTP 契约查询采集状态。

**子类只需声明类常量**（身份 / 能力 / 连接参数 / 臂布局 / 相机布局），本基类提供全部
通用实现（``__init__`` + 指令 / 观测 / 状态方法）。身份与连接参数由 discover 解析传入
（``name`` / ``endpoint`` / ``shm_name``，缺省回退类常量）；能力由类级常量定义；运行时可由
Edge 配置（``adapter`` 段）裁剪——``configure()`` 只启用指定臂 / 相机，未启用臂动作用
``HOME[space]`` 填充（同空间，不会拿关节值当位姿发）。

**位姿（末端）约定**：下发的位姿目标与读到的 ``observations/pose`` /
``observations/pose_target`` **必须同坐标系**
（``POSE_FRAME``，如 ``flange`` / ``tcp``）。位姿按 ``xyz(3) + rpy(3)`` 每臂 6 维、单位
**米 / 弧度**；SDK 的整数标度由机器人进程换算。
"""

import threading
from collections.abc import Callable

import cv2
import httpx
import numpy as np

from motrix_edge.adapter.base import (
    CAMERA_PREFIX,
    DEPTH_PREFIX,
    KEY_ACTION,
    KEY_JOINT_TARGET,
    KEY_POSE,
    KEY_POSE_TARGET,
    KEY_QPOS,
    Action,
    CaptureStatus,
    HealthStatus,
    RobotAdapter,
    RobotCapabilities,
    depth_names_of,
)
from motrix_edge.adapter.http_contract import (
    FIELD_ACTION,
    FIELD_ACTIONS,
    FIELD_ARMS,
    FIELD_CAMERAS,
    FIELD_CONTROL_HZ,
    FIELD_DATA_DIR,
    FIELD_DETAIL,
    FIELD_FRAMES,
    FIELD_HEAD_SKIP,
    FIELD_LAYOUT,
    FIELD_MEASURED_HZ,
    FIELD_META,
    FIELD_OK,
    FIELD_RECORDING,
    FIELD_RUNNING,
    FIELD_STREAMS,
    FIELD_TELEOP_ENABLED,
    FIELD_TELEOP_FOLLOW_AXES,
    FIELD_TELEOP_FOLLOW_SPACE,
    FIELD_TELEOP_MODE,
    PATH_CAMERAS,
    PATH_CAPTURE_CANCEL,
    PATH_CAPTURE_END,
    PATH_CAPTURE_START,
    PATH_CAPTURE_STATUS,
    PATH_CAPTURE_SYNC,
    PATH_EXECUTE,
    PATH_HEALTH,
    PATH_RESET,
    PATH_ROLLOUT,
    PATH_SAFE_STOP,
    PATH_SUGGEST_GRASP_POSE,
    PATH_TELEOP,
)
from motrix_edge.adapter.shm_contract import ObsShmReader
from motrix_edge.geometry import FrameSet
from motrix_edge.utils.data_handler import debug_print

# 位姿量纲防护阈值：明显超出范围时视为量纲 / 坐标系错误，不把可疑值喂给策略。
POSE_MAX_ABS_XYZ_M = 10.0
POSE_MAX_ABS_RPY_RAD = 7.0


def _as_opt_float(value) -> float | None:
    """health 频率字段：缺失 / 非数值 → None。"""
    try:
        return None if value is None else float(value)
    except (TypeError, ValueError):
        return None


class HttpShmAdapter(RobotAdapter):
    """HTTP + 共享内存中间件 adapter（子类声明类常量，行为全在此）。"""

    def __init__(
        self,
        name: str = "",
        *,
        endpoint: str | None = None,
        shm_name: str | None = None,
        observation_keys: list[str] | None = None,
        pose_frame: str | None = None,
        tcp_offset: dict[str, list[float]] | None = None,
    ):
        """中间件实例：身份与连接参数由 discover 赋予，缺省回退类常量。

        - ``name``：机器人进程 discover 解析出的名称（展示用；缺省回退类常量）。
        - ``endpoint`` / ``shm_name``：**进程自报**的连接参数（HTTP 指令地址 / 观测共享
          内存名）——discover 成功即可直接指令下发，不必与类常量保持一致；缺省（无
          discover，如进程内测试）回退类常量 ``SDK_URL`` / ``SHM_NAME``。
        - ``type`` 由类常量 ``ADAPTER_TYPE`` 确定（entry point 类型，用于实例化）。
        - ``pose_frame`` / ``tcp_offset``：进程上报的位姿系与 TCP 偏移（读 / 写同系）；
          旧进程未上报 → ``None``，回退类常量 ``POSE_FRAME``（未知时不做腕相机换算）。
        - 能力（动作维度 / 相机布局）由类级常量定义；运行时经 ``configure()`` 应用 Edge
          配置（启用臂 / 相机）。
        """
        super().__init__(name=name, endpoint=endpoint, shm_name=shm_name)
        self.name = name or self.NAME
        # 能力：类级常量（自包含，不随 discover 传输）；基类 __init__ 已初始化
        # enabled_arms / 各空间维度（action_dims）/ _home / images
        self.robot_model_id = self.ROBOT_MODEL_ID
        self.robot_model_version = self.ROBOT_MODEL_VERSION
        self._capabilities = dict(self.CAPABILITIES)
        self._pose_frame = str(pose_frame).strip() if pose_frame else None
        self._tcp_offsets = self._normalize_tcp_offsets(tcp_offset)
        unknown_arms = set(self._tcp_offsets) - set(self.ARM_NAMES)
        if unknown_arms:
            raise ValueError(f"discover tcp_offset has unknown arms {sorted(unknown_arms)}")
        if self._pose_frame == "tcp" and not self._tcp_offsets:
            raise ValueError("discover reported pose_frame='tcp' without a usable tcp_offset")
        if self._tcp_offsets and self._pose_frame != "tcp":
            raise ValueError(f"discover reported tcp_offset under pose_frame={self._pose_frame!r}")
        published_depths = list(self.DEPTH_CAMERAS) if observation_keys is None else depth_names_of(observation_keys)
        unknown_depths = [name for name in published_depths if name not in self.DEPTH_CAMERAS]
        if unknown_depths:
            raise ValueError(f"discover declared unsupported depth cameras: {unknown_depths}")
        published_set = set(published_depths)
        self._published_depth_names = [name for name in self._full_image_names if name in published_set]
        # 老进程不发布 observation_keys：读取仍沿用类级顺序兼容，但不能把未知运行时状态
        # 宣称为能力。新版进程显式上报后，capabilities 才暴露对应深度键。
        self._advertised_depth_names = [] if observation_keys is None else list(self._published_depth_names)
        self._has_joint_target = observation_keys is not None and KEY_JOINT_TARGET in observation_keys

        # 中间件连接参数：进程自报优先，缺省回退类常量
        self.sdk_url = (endpoint or self.SDK_URL).rstrip("/")
        self.shm_name = shm_name or self.SHM_NAME
        self.http_timeout = self.HTTP_TIMEOUT

        # 惰性连接资源：首次指令 / 观测时建立（SDK 自维护硬件与连接）
        self._http: httpx.Client | None = None  # SDK HTTP 客户端（指令下行）
        self._shm: ObsShmReader | None = None  # 共享内存观测读者（观测上行）
        self._running = False  # 机器人进程最近一次确认是否运行（health 实时刷新）
        self._motion_lock = threading.Lock()
        self._motion_revision = 0
        self._motion_caller = threading.local()
        self._frame_dropped = False  # 最近一次 observe() 是否因状态 / 动作校验失败整帧丢弃
        self._state_problem_logged: str | None = None
        self._pose_problem_logged: dict[str, str] = {}
        self._depth_problem_logged: str | None = None
        # 相机静态元数据 + 标定外参：惰性查询一次（成功才缓存；未就绪留给下一次）
        self._camera_meta: dict[str, dict] | None = None
        self._frames: FrameSet | None = None
        self._camera_meta_problem: str | None = None

        # 本地记录（便于调试与无硬件测试）
        self.executed: list[list[float]] = []
        self.rollout_calls = 0
        self.safe_stop_calls = 0
        self.reset_calls = 0
        self.teleop_enabled = False
        self.teleop_mode: str | None = None  # 最近一次 set_teleop 的模式（None = 未指定，进程侧缺省）
        self.teleop_follow_space: str | None = None
        self.teleop_follow_axes: list[str] | None = None
        self.rollout_refused_calls = 0  # 遥操作（人工接管）中 rollout 被 SDK 拒绝（409）次数
        self._rollout_refused_logged = False  # 拒绝日志限流位（仅状态变化时各记一条）

    @property
    def running(self) -> bool:
        """机器人进程最近一次确认是否运行（health 实时刷新）。"""
        return self._running

    @property
    def observation_dropped(self) -> bool:
        """自上次**完整有效帧**以来是否发生过整帧丢弃（丢帧后保持到下一帧有效观测）。

        置 ``True`` 表示当前没有可用的完整观测（本拍因状态 / 动作校验失败被丢弃，或其后
        一直没有新的有效帧）；收到新的完整有效帧才清除。区别于「尚无首帧 / 无新帧」的瞬态
        ``None``——下游预览据此在丢帧后持续隐藏上一帧缓存，直到恢复有效观测。
        """
        return self._frame_dropped

    def _client(self) -> httpx.Client:
        """惰性建立 SDK HTTP 客户端（首次指令 / 查询时）。"""
        if self._http is None:
            self._http = httpx.Client(base_url=self.sdk_url, timeout=self.http_timeout)
        return self._http

    def release(self):
        """释放 Edge 侧本地资源（SDK 连接由进程自维护）。"""
        if self._shm is not None:
            self._shm.close()
            self._shm = None
        if self._http is not None:
            self._http.close()
            self._http = None
        debug_print(self.name, f"{type(self).__name__} released.", "INFO")

    @property
    def pose_frame(self) -> str:
        """位姿读 / 写共用的原点坐标系：机器人 discover 上报优先，旧进程回退类常量。"""
        return self._pose_frame or self.POSE_FRAME

    def tcp_offset_by_arm(self) -> dict[str, np.ndarray]:
        """TCP 在法兰系下的平移（米，逐臂）；非 TCP / 旧进程未上报 → ``{}``。"""
        return {arm: values.copy() for arm, values in self._tcp_offsets.items()}

    @staticmethod
    def _normalize_tcp_offsets(raw: dict[str, list[float]] | None) -> dict[str, np.ndarray]:
        """校验 discover 的 ``tcp_offset``：逐臂 3 个有限数；形状不对直接拒绝（不猜）。"""
        if raw is None:
            return {}
        if not isinstance(raw, dict):
            raise ValueError("discover tcp_offset must be a per-arm mapping")
        offsets = {}
        for arm, value in raw.items():
            array = np.asarray(value, dtype=np.float64).reshape(-1)
            if array.shape != (3,) or not np.all(np.isfinite(array)):
                raise ValueError(f"discover tcp_offset[{arm!r}] must be 3 finite meters")
            offsets[str(arm)] = array
        return offsets

    # ---- capabilities ----------------------------------------------------------
    @property
    def capabilities(self) -> RobotCapabilities:
        # 状态键在前（qpos → action → 位姿），相机键在后。
        obs_keys = [KEY_QPOS, KEY_ACTION]
        if self._has_joint_target:
            obs_keys.append(KEY_JOINT_TARGET)
        if self.effective_pose_dim_per_arm() > 0:
            # 位姿观测与位姿动作能力独立：只要机器人发布 FK 就声明实测位姿。
            obs_keys.append(KEY_POSE)
            if self.HAS_POSE_TARGET:
                obs_keys.append(KEY_POSE_TARGET)
        obs_keys += [f"{CAMERA_PREFIX}{img}" for img in self.images]
        obs_keys += [f"{DEPTH_PREFIX}{name}" for name in self._advertised_depth_names if name in self.images]
        return RobotCapabilities(
            robot_model_id=self.robot_model_id,
            robot_model_version=self.robot_model_version,
            action_dim=self.action_dim,
            action_dims=dict(self.action_dims),
            action_spaces=[space.value for space in self.ACTION_SPACES],
            pose_dim=self.pose_dim,
            pose_frame=self.pose_frame,
            observation_keys=obs_keys,
            capabilities=dict(self._capabilities),
        )

    # ---- health（实时查询 SDK 进程状态）-----------------------------------------
    def health(self) -> HealthStatus:
        """健康检查：实时 ``GET /v1/health``（SDK 自维护硬件；Edge 只查询）。

        附带 robot 名义 / 实测控制频率，并用新版 SDK 上报的遥操状态纠正本地镜像。
        """
        data = {}
        try:
            resp = self._client().get(PATH_HEALTH)
            data = resp.json() if resp.status_code == 200 else {}
            ok = resp.status_code == 200 and bool(data.get(FIELD_OK, False))
            # SDK 是遥操状态的权威源。新版 health 携带实时值，用于在 SDK 重启后
            # 纠正 Edge 的本地镜像；旧 SDK 不带字段时保留镜像，避免破坏向后兼容。
            if resp.status_code == 200 and FIELD_TELEOP_ENABLED in data:
                self.teleop_enabled = bool(data[FIELD_TELEOP_ENABLED])
                self.teleop_mode = data.get(FIELD_TELEOP_MODE) if self.teleop_enabled else None
                self.teleop_follow_space = data.get(FIELD_TELEOP_FOLLOW_SPACE) if self.teleop_enabled else None
                axes = data.get(FIELD_TELEOP_FOLLOW_AXES) if self.teleop_enabled else None
                self.teleop_follow_axes = list(axes) if isinstance(axes, list) else None
        except Exception as exc:  # noqa: BLE001 进程失联
            debug_print(self.name, f"health check failed: {exc}", "WARNING")
            ok = False
        self._running = ok
        streams = data.get(FIELD_STREAMS)
        return HealthStatus(
            ok=ok,
            detail=str(data.get(FIELD_DETAIL) or ""),
            control_hz=_as_opt_float(data.get(FIELD_CONTROL_HZ)),
            measured_hz=_as_opt_float(data.get(FIELD_MEASURED_HZ)),
            streams=dict(streams) if isinstance(streams, dict) else {},
        )

    # ---- 指令（经 HTTP 转发 SDK 进程）-------------------------------------------
    @property
    def motion_revision(self) -> int:
        """本 Edge 实例成功提交的最新运动版本。"""
        with self._motion_lock:
            return self._motion_revision

    def caller_motion_revision(self) -> int | None:
        """当前调用线程最近一次成功提交的版本。"""
        return getattr(self._motion_caller, "revision", None)

    def _submit_motion(self, send: Callable[[], bool | None]) -> bool | None:
        """只串行化提交，不阻塞后续命令等待到位。"""
        with self._motion_lock:
            result = send()
            if result is not False:
                self._motion_revision += 1
                self._motion_caller.revision = self._motion_revision
            return result

    def reset(self) -> None:
        """程序复位到 home（HTTP 200 = 控制线程已应用 home 目标）。"""
        self.reset_calls += 1

        def send():
            response = self._client().post(PATH_RESET)
            response.raise_for_status()

        self._submit_motion(send)

    def execute(
        self,
        action: Action,
        *,
        layout: str | None = None,
        arms: list[str] | None = None,
    ) -> None:
        """直接下发动作指令（raw）：本地记录 + HTTP 转发 SDK 进程。

        经 ``_expand_layout`` 校验（必要时按 HOME 展开未启用臂）后发送；body 带 ``layout``
        （每臂块的段序列）与有臂 adapter 解析后的 ``arms``（同时固定动作块的物理臂顺序；显式
        子集以外的臂由机器人保持）。笛卡尔段（``pose`` / ``pose_delta``）的解算归机器人进程，
        失败回 422。
        """
        target, name, body = self._action_request(action, "execute", layout, arms)

        def send():
            response = self._client().post(PATH_EXECUTE, json=body)
            response.raise_for_status()

        self._submit_motion(send)
        self.executed.append(target.tolist())  # 仅记录 SDK 已接受的动作，失败请求不能伪装成已执行
        debug_print(self.name, f"execute sent: {target.tolist()} layout={name}", "INFO")

    def execute_actions(self, actions) -> None:
        """校验 enabled_arms 后，把整组动作作为一个 HTTP 请求转发。"""
        normalized = self._normalize_action_group(actions, "execute")

        def send():
            response = self._client().post(PATH_EXECUTE, json={FIELD_ACTIONS: normalized})
            response.raise_for_status()

        self._submit_motion(send)

    def set_teleop(
        self,
        enabled: bool,
        mode: str | None = None,
        *,
        follow_space: str | None = None,
        follow_axes: list[str] | None = None,
    ) -> None:
        """设置遥操作（true=遥操作 / false=程控）：本地记录 + HTTP 转发 SDK 进程。

        ``mode``（``absolute`` / ``delta``）: 仅开启时有意义，缺省不发送该字段（进程侧回退
        ``absolute``，与只发 ``enabled`` 的旧调用方等价）。
        """
        next_enabled = bool(enabled)
        next_mode = mode if next_enabled else None
        body: dict = {FIELD_TELEOP_ENABLED: next_enabled}
        if next_mode:
            body[FIELD_TELEOP_MODE] = next_mode
        if next_enabled and follow_space:
            body[FIELD_TELEOP_FOLLOW_SPACE] = follow_space
        if next_enabled and follow_axes is not None:
            body[FIELD_TELEOP_FOLLOW_AXES] = list(follow_axes)

        def send():
            resp = self._client().post(PATH_TELEOP, json=body)
            resp.raise_for_status()

        self._submit_motion(send)
        self.teleop_enabled = next_enabled
        self.teleop_mode = next_mode
        self.teleop_follow_space = follow_space if next_enabled else None
        self.teleop_follow_axes = list(follow_axes) if next_enabled and follow_axes is not None else None
        debug_print(self.name, f"teleop set to {self.teleop_enabled} (mode={self.teleop_mode})", "INFO")

    def rollout(
        self,
        action: Action,
        *,
        layout: str | None = None,
        arms: list[str] | None = None,
    ) -> bool:
        """推理闭环：经 ``_expand_layout`` 校验（必要时展开）后 HTTP 转发（见 ``/v1/rollout``）。

        ``layout`` 缺省沿用 adapter 的兼容布局；``arms`` 给定时声明显式作用域，缺省时按运行时
        启用臂校验并在需要时用 ``HOME`` 展开到全部物理臂；有臂 adapter 始终在请求中携带解析后
        的物理臂顺序。
        遥操作（人工接管）中 SDK 返回 **409**：本拍不下发（返回 False）。
        """
        _target, _name, body = self._action_request(action, "rollout", layout, arms)
        self.rollout_calls += 1
        return bool(self._submit_motion(lambda: self._post_rollout(PATH_ROLLOUT, body)))

    def rollout_actions(self, actions) -> bool:
        """校验 enabled_arms 后，把整组推理动作作为一个 HTTP 请求转发。"""
        normalized = self._normalize_action_group(actions, "rollout")
        self.rollout_calls += 1
        return bool(self._submit_motion(lambda: self._post_rollout(PATH_ROLLOUT, {FIELD_ACTIONS: normalized})))

    def suggest_grasp_pose(self, arm: str, target_base: list[float]) -> dict:
        """Ask the robot's own IK for a position-only radial grasp pose; no motion."""
        response = self._client().post(PATH_SUGGEST_GRASP_POSE, json={"arm": arm, "target": target_base})
        response.raise_for_status()
        return response.json()

    def _action_request(self, action: Action, operation: str, layout, arms) -> tuple[np.ndarray, str, dict]:
        """统一构造 execute / rollout 请求，避免两条入口的布局与作用域字段发生漂移。"""
        segments = self.parse_layout(layout)
        name = self.layout_name(segments)
        target, arms_out = self._expand_layout(action, operation, name, arms)
        body: dict = {FIELD_ACTION: target.tolist(), FIELD_LAYOUT: name}
        if arms_out is not None:
            body[FIELD_ARMS] = arms_out
        return target, name, body

    def _post_rollout(self, path: str, body: dict) -> bool:
        """下发一条推理动作并解释回执：409（遥操作 / 人工接管中）→ ``False``（推理让位）。

        持续推理（30Hz）会反复命中 409，故日志**只在状态变化时**各记一条（进入拒绝 / 恢复下发）。
        """
        resp = self._client().post(path, json=body)
        if resp.status_code == httpx.codes.CONFLICT:  # 遥操作中：推理让位（见 /v1/rollout 契约）
            self.rollout_refused_calls += 1
            if not self._rollout_refused_logged:
                self._rollout_refused_logged = True
                debug_print(self.name, "rollout refused: robot in teleop (human takeover)", "WARNING")
            return False
        # 409 是唯一的预期业务拒绝；其它 4xx / 5xx 表示动作没有成功下发，必须向上抛出，
        # 不能返回 True 让 InferSession 谎报已执行。
        resp.raise_for_status()
        if self._rollout_refused_logged:  # 遥操作结束：恢复下发（状态变化才记日志）
            self._rollout_refused_logged = False
            debug_print(self.name, "rollout resumed (teleop off)", "INFO")
        return True

    def safe_stop(self) -> None:
        """安全停止（幂等、失败安全）：本地记录 + HTTP 转发 SDK 进程。

        语义为**软停**（停发指令、保持位姿、不断电）；断电急停由现场按钮 / 流程负责。
        """
        self.safe_stop_calls += 1
        try:

            def send():
                response = self._client().post(PATH_SAFE_STOP)
                response.raise_for_status()

            self._submit_motion(send)
        except Exception as exc:  # noqa: BLE001 安全停止失败只记录，不覆盖原始故障
            debug_print(self.name, f"safe_stop failed: {exc}", "ERROR")

    # ---- 采集状态（运行位 / 元信息 / 数据落盘）-----------------------------------
    def capture_status(self) -> CaptureStatus | None:
        """按 HTTP 契约查询采集状态。"""
        try:
            resp = self._client().get(PATH_CAPTURE_STATUS)
            resp.raise_for_status()
            body = resp.json()
        except Exception as exc:  # noqa: BLE001
            debug_print(self.name, f"capture status query failed: {exc}", "WARNING")
            return None
        recording = body.get(FIELD_RECORDING)
        return CaptureStatus(
            running=bool(body.get(FIELD_RUNNING, False)),
            meta=dict(body.get(FIELD_META, {}) or {}),
            data_dir=body.get(FIELD_DATA_DIR),
            head_skip=dict(body[FIELD_HEAD_SKIP]) if isinstance(body.get(FIELD_HEAD_SKIP), dict) else None,
            recording=dict(recording) if isinstance(recording, dict) else {},
        )

    def sync_capture_meta(self, meta: dict) -> None:
        """同步采集元信息到 SDK 进程（进程保存一轮数据时附加）。"""
        response = self._client().post(PATH_CAPTURE_SYNC, json={FIELD_META: meta})
        response.raise_for_status()
        debug_print(self.name, f"capture meta sync: {meta}", "INFO")

    def start_capture(self) -> None:
        """开始一轮采集：HTTP 转发 SDK 进程（episode 开始）。"""
        response = self._client().post(PATH_CAPTURE_START)
        response.raise_for_status()
        debug_print(self.name, "capture episode start", "INFO")

    def end_capture(self) -> None:
        """结束一轮采集：HTTP 转发 SDK 进程（episode 结束）。"""
        response = self._client().post(PATH_CAPTURE_END)
        response.raise_for_status()
        debug_print(self.name, "capture episode end", "INFO")

    def cancel_capture(self) -> None:
        """取消尚未封闭的当前采集：HTTP 转发 SDK 进程停止并丢弃本轮文件。"""
        response = self._client().post(PATH_CAPTURE_CANCEL)
        response.raise_for_status()
        debug_print(self.name, "capture episode cancel", "INFO")

    # ---- 相机静态元数据 / 标定外参（深度 + world 坐标查询用）---------------------
    def camera_infos(self) -> dict[str, dict]:
        """相机静态元数据（``GET /v1/cameras``）：尺寸 / 彩色内参 / 深度比例 / 安装方式。

        深度图已对齐到彩色图，故反投影只用这一套内参；查询失败（进程未就绪 / 旧版进程无该
        端点）→ **不缓存**、返回 ``{}``：深度与坐标不可用，图像观测照常。
        """
        self._ensure_camera_meta()
        return self._camera_meta or {}

    def frame_set(self) -> FrameSet | None:
        """统一坐标系外参产物（同一次 ``GET /v1/cameras`` 的 ``frames`` 段）；未标定 → ``None``。"""
        self._ensure_camera_meta()
        return self._frames

    def _ensure_camera_meta(self) -> None:
        if self._camera_meta is not None:
            return
        try:
            response = self._client().get(PATH_CAMERAS)
            response.raise_for_status()
            body = response.json()
        except Exception as exc:  # noqa: BLE001 进程未就绪 / 旧进程无该端点
            problem = str(exc) or exc.__class__.__name__
            if problem != self._camera_meta_problem:
                self._camera_meta_problem = problem
                debug_print(self.name, f"camera metadata unavailable: {problem}", "WARNING")
            return
        infos = {
            str(info.get("name")): dict(info)
            for info in (body.get(FIELD_CAMERAS) or [])
            if isinstance(info, dict) and info.get("name")
        }
        if not infos:
            return
        frames = None
        payload = body.get(FIELD_FRAMES)
        if isinstance(payload, dict):
            try:
                frames = FrameSet.from_payload(payload)
            except Exception as exc:  # noqa: BLE001 产物非法 → 只关坐标功能
                debug_print(self.name, f"calibration frames invalid: {exc}", "WARNING")
        self._camera_meta = infos
        self._frames = frames
        self._camera_meta_problem = None

    # ---- observe（共享内存观测上行）---------------------------------------------
    def observe(self) -> dict | None:
        """读取共享内存最新观测帧（SDK 进程产出），图像编码为 JPEG（Edge 契约）。

        只返回启用臂 / 启用相机的观测（configure 裁剪）；SDK 进程把观测填充到共享内存，
        observe 只读取、不推进 SDK 运行。尚无首帧时返回 ``None``。

        状态**与动作空间无关**：``observations/qpos`` = **状态向量**（每臂「值 + 夹爪」交错）、
        ``action`` = **同维同布局**的本拍实际执行向量；``observations/pose`` /
        ``observations/pose_target`` = 可选实测 / 目标位姿。故数采 / 策略拿到的状态与实际执行向量
        永远是「值 + 夹爪」那一条向量。
        """
        if self._shm is None:
            self._shm = ObsShmReader(self.shm_name)  # 惰性 attach（首次观测时）
        frame = self._shm.read()
        if frame is None:
            return None  # SDK 尚未产出首帧 / 无新帧：瞬态无帧，不清除已置的丢帧标记
        # 状态 / 实际执行向量：每臂「值 + 夹爪」交错，按**启用臂**裁剪（两键同一口径、同维同布局）
        state_per_arm = self.state_dim_per_arm()
        try:
            state = np.asarray(self._select_arm_segments(frame["qpos"], state_per_arm), dtype=np.float32)
            action = np.asarray(self._select_arm_segments(frame["action"], state_per_arm), dtype=np.float32)
        except ValueError as exc:
            self._warn_bad_state(str(exc))
            return None
        expected_state_dim = state_per_arm * max(len(self.enabled_arms), 1)
        if state.shape != (expected_state_dim,) or action.shape != (expected_state_dim,):
            self._warn_bad_state(
                f"state/action dims {state.shape}/{action.shape} != enabled layout ({expected_state_dim},)"
            )
            return None
        if not np.all(np.isfinite(state)) or not np.all(np.isfinite(action)):
            self._warn_bad_state("state/action contains non-finite values")
            return None
        self._state_problem_logged = None
        obs = {
            KEY_QPOS: state,
            # action = 进程侧本拍实际执行动作；与 qpos 分区并使用同一裁剪口径。
            KEY_ACTION: action,
        }
        if self._has_joint_target and frame.get("joint_target") is not None:
            try:
                joint_target = np.asarray(
                    self._select_arm_segments(frame["joint_target"], state_per_arm), dtype=np.float32
                )
            except ValueError as exc:
                self._warn_bad_state(str(exc))
                return None
            if joint_target.shape != (expected_state_dim,) or not np.all(np.isfinite(joint_target)):
                self._warn_bad_state("joint target has invalid dimensions or non-finite values")
                return None
            obs[KEY_JOINT_TARGET] = joint_target
        # 末端位姿（机器人提供时）：按启用臂挑选，与 qpos 同一裁剪口径
        pose_per_arm = self.effective_pose_dim_per_arm()
        pose = frame.get("pose")
        if pose is not None and pose_per_arm > 0:
            problem = self._pose_problem(pose, pose_per_arm)
            if problem is None:
                self._pose_problem_logged.pop(KEY_POSE, None)
                obs[KEY_POSE] = self._select_arm_segments(pose, pose_per_arm)
            else:
                self._warn_bad_pose(KEY_POSE, problem)
        target = frame.get("pose_target")
        if target is not None and pose_per_arm > 0 and self.HAS_POSE_TARGET:
            problem = self._pose_problem(target, pose_per_arm)
            if problem is None:
                self._pose_problem_logged.pop(KEY_POSE_TARGET, None)
                obs[KEY_POSE_TARGET] = self._select_arm_segments(target, pose_per_arm)
            else:
                self._warn_bad_pose(KEY_POSE_TARGET, problem)
        # strict=True：路数由两侧各自声明（SHM header 的 image_count ↔ 类常量 IMAGES），
        # 不一致时显式报错，避免静默少一路相机；只暴露 configure 启用的相机
        for image, name in zip(frame["images"], self._full_image_names, strict=True):
            if name in self.images:
                obs[f"{CAMERA_PREFIX}{name}"] = self._encode_jpeg(image)
        depths = frame.get("depths")
        if depths is not None:
            names = self._published_depth_names
            if len(depths) != len(names):
                problem = f"depth streams {len(depths)} != declared depth cameras {len(names)} {names}"
                if problem != self._depth_problem_logged:
                    self._depth_problem_logged = problem
                    debug_print(self.name, f"depth observation dropped ({problem})", "ERROR")
            else:
                self._depth_problem_logged = None
                for depth, name in zip(depths, names, strict=True):
                    if name in self.images:
                        obs[f"{DEPTH_PREFIX}{name}"] = depth
        self._frame_dropped = False  # 只在完整有效帧构建成功后清除丢帧标记
        return obs

    def _warn_bad_state(self, problem: str) -> None:
        """状态 / 实际执行向量不可用：同原因只记一条 ERROR，本拍整帧丢弃。"""
        self._frame_dropped = True
        if problem == self._state_problem_logged:
            return
        self._state_problem_logged = problem
        debug_print(self.name, f"observation frame dropped ({problem})", "ERROR")

    @staticmethod
    def _encode_jpeg(rgb: np.ndarray) -> bytes:
        """RGB ndarray → JPEG bytes（观测缓存图像编码；SDK 产出原图尺寸）。"""
        ok, buf = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if not ok:
            raise ValueError("Failed to encode image as JPEG")
        return buf.tobytes()

    def _pose_problem(self, pose, per_arm: int) -> str | None:
        """位姿形状、有限性和量纲检查；返回 ``None`` 表示可用。"""
        try:
            values = np.asarray(pose, dtype=np.float64)
        except (OverflowError, TypeError, ValueError) as exc:
            return f"pose is not a numeric vector ({exc})"
        if values.ndim != 1:
            return f"pose shape {values.shape} is not a 1-D vector"
        expected = (len(self.ARM_NAMES) or 1) * int(per_arm)
        if values.shape[0] != expected:
            return f"pose dim {values.shape[0]} != {expected} (arms × {per_arm})"
        blocks = values.reshape(-1, int(per_arm))
        if blocks.shape[1] < 6:
            return f"pose per-arm dim {blocks.shape[1]} < 6 (xyz + rpy)"
        xyz, rpy = blocks[:, :3], blocks[:, 3:6]
        if not np.all(np.isfinite(values)):
            return "pose contains non-finite values"
        if float(np.max(np.abs(xyz))) > POSE_MAX_ABS_XYZ_M:
            return f"|xyz| up to {float(np.max(np.abs(xyz))):.3g} m > {POSE_MAX_ABS_XYZ_M} (unit mismatch?)"
        if float(np.max(np.abs(rpy))) > POSE_MAX_ABS_RPY_RAD:
            return f"|rpy| up to {float(np.max(np.abs(rpy))):.3g} rad > {POSE_MAX_ABS_RPY_RAD} (unit mismatch?)"
        return None

    def _warn_bad_pose(self, key: str, problem: str) -> None:
        """位姿键不可用：连续同类故障只记一条，恢复后允许再次告警。"""
        if problem == self._pose_problem_logged.get(key):
            return
        self._pose_problem_logged[key] = problem
        debug_print(
            self.name,
            f"{key} dropped ({problem}); cartesian primitives / settle will be unavailable",
            "ERROR",
        )
