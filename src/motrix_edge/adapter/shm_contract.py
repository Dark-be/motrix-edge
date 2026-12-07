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

"""shm_contract —— adapter ↔ 机器人 SDK 进程的共享内存观测契约。

观测方向固定：**SDK 进程产出 → adapter 读取**（模拟 / 真实机器人图像 + 关节数据）。
指令方向（action 下发、采集命令）走 HTTP，契约见
[`http_contract`](./http_contract.py)（``robot-pipeline`` 契约服务为服务器 /
``test_adapter`` 客户端），不经过共享内存。

布局（单个共享内存块，版本 **8**）：``header | qpos | action | joint_target | pose | pose_target | images | depths``

- ``header``：固定 numpy dtype（magic / 几何 / 动态状态），记录各数据区偏移。
- ``qpos``：``float64[qpos_dim]`` **状态向量**——每臂「**值 + 夹爪**」交错（双臂 7 + 7 = 14、
  单臂 7）；值段当前是关节角（机器人整体切位姿时只改语义、维度不变，逐维含义见采集 JSON 的
  ``state_layout`` / ``state_dims``）。与动作空间无关（数采 / VLA 要的就是它）。
- ``action``：``float64[action_dim]`` **本拍实际执行动作**（**同维同布局**：每臂「关节指令 +
  夹爪指令」；尚无可信执行值时回退 qpos）——与 qpos 分开传输。
- ``joint_target``：``float64[joint_target_dim]`` 最终关节及夹爪目标，与逐拍 ``action`` 分开。
- ``pose``：``float64[pose_dim]`` **实测末端位姿**（每臂 ``xyz + rpy``，单位米 / 弧度）——由机器人
  用与位姿目标同一套运动学正解得出（``pose_dim = 0`` = 本机不提供位姿，不占位姿区）。
- ``pose_target``：``float64[pose_target_dim]`` **目标位姿** = ``FK(关节段目标)``——底层位姿目标，
  与 ``pose`` 同一套 FK、同一拍；增量动作（``pose_delta``）的解算结果因此对上位可见
  （``settle`` 判到位拿它当参考），「目标 − 实测」即 MIT 稳态误差；该区不存在时维度为 0，
  存在时维度必须与 ``pose_dim`` 相同。
- ``images``：``uint8[N][H][W][3]`` **raw RGB**（N 张相机帧连续排布）。
- ``depths``：``uint16[M][H][W]`` 已对齐同名彩色图的深度图；``0`` 表示无效像素。未开启时
  ``M = 0``，不占共享内存。

一致性：无锁、单写者单读者。写者先写数据区、最后更新 header 动态字段
（``timestamp`` / ``running`` / ``capturing`` / ``frame_seq``）；``frame_seq`` 使用 seqlock 语义
（奇数 = 写入中，偶数 = 稳定帧），读者只接受前后相同的偶数序号，撕裂帧返回 None 丢弃。

> 本模块是 Edge adapter（``ObsShmReader``）与 SDK 进程（``ObsShmWriter``）共享的
> **共享内存布局契约**——SDK 侧可直接复用本模块保证布局与 adapter 读取逻辑统一。
"""

from __future__ import annotations

import time
from multiprocessing import resource_tracker, shared_memory

import numpy as np

# 观测共享内存头：固定布局（小端），几何字段在 create 时写入、之后不变；
# 动态字段（timestamp / running / capturing / frame_seq）由写者每帧更新。
OBS_SHM_HEADER = np.dtype(
    [
        ("magic", "<i8"),
        ("version", "<i8"),
        ("frame_seq", "<i8"),
        ("timestamp", "<f8"),
        ("image_count", "<i8"),
        ("image_height", "<i8"),
        ("image_width", "<i8"),
        ("image_channels", "<i8"),
        ("qpos_dim", "<i8"),
        ("qpos_offset", "<i8"),
        ("action_dim", "<i8"),
        ("action_offset", "<i8"),
        ("joint_target_dim", "<i8"),
        ("joint_target_offset", "<i8"),
        ("pose_dim", "<i8"),
        ("pose_offset", "<i8"),
        ("pose_target_dim", "<i8"),
        ("pose_target_offset", "<i8"),
        ("image_data_offset", "<i8"),
        ("image_data_size", "<i8"),
        ("depth_count", "<i8"),
        ("depth_height", "<i8"),
        ("depth_width", "<i8"),
        ("depth_offset", "<i8"),
        ("depth_data_size", "<i8"),
        ("running", "<i8"),
        ("capturing", "<i8"),
    ]
)

_OBS_SHM_MAGIC = 0x4D4F544F4E474F  # "MOTONGO"
# 8：在 action 后增加最终关节目标；两端须同步升级并重启机器人进程。
_OBS_SHM_VERSION = 8


def _layout(
    image_count: int,
    image_size: tuple[int, int],
    qpos_dim: int,
    action_dim: int,
    pose_dim: int = 0,
    pose_target_dim: int = 0,
    depth_count: int = 0,
    depth_size: tuple[int, int] | None = None,
    joint_target_dim: int = 0,
) -> dict:
    """计算共享内存块布局（各数据区偏移 / 大小 / 总大小）；位姿维数为 0 时不占对应区。

    区域顺序固定：``qpos | action | joint_target | pose | pose_target | images | depths``。
    """
    w, h = image_size
    if image_count < 0 or w <= 0 or h <= 0:
        raise ValueError("image count must be non-negative and image dimensions must be positive")
    if qpos_dim <= 0 or action_dim != qpos_dim:
        raise ValueError("qpos/action dimensions must be positive and equal")
    if joint_target_dim not in (0, qpos_dim):
        raise ValueError("joint target dimension must be zero or equal to qpos dimension")
    if pose_dim < 0 or pose_target_dim not in (0, pose_dim):
        raise ValueError("pose target dimension must be zero or equal to the measured pose dimension")
    depth_size = tuple(image_size if depth_size is None else depth_size)
    dw, dh = depth_size
    if depth_count < 0 or dw <= 0 or dh <= 0:
        raise ValueError("depth count must be non-negative and depth dimensions must be positive")
    channels = 3
    header_size = OBS_SHM_HEADER.itemsize
    qpos_offset = header_size
    qpos_bytes = qpos_dim * np.dtype("<f8").itemsize
    action_offset = qpos_offset + qpos_bytes
    action_bytes = action_dim * np.dtype("<f8").itemsize
    joint_target_offset = action_offset + action_bytes
    joint_target_bytes = joint_target_dim * np.dtype("<f8").itemsize
    pose_offset = joint_target_offset + joint_target_bytes
    pose_bytes = pose_dim * np.dtype("<f8").itemsize
    pose_target_offset = pose_offset + pose_bytes
    pose_target_bytes = pose_target_dim * np.dtype("<f8").itemsize
    image_data_offset = pose_target_offset + pose_target_bytes
    image_data_size = image_count * h * w * channels
    depth_offset = image_data_offset + image_data_size
    depth_data_size = depth_count * dh * dw * np.dtype("<u2").itemsize
    return {
        "header_size": header_size,
        "qpos_offset": qpos_offset,
        "action_offset": action_offset,
        "joint_target_offset": joint_target_offset,
        "pose_offset": pose_offset,
        "pose_target_offset": pose_target_offset,
        "image_data_offset": image_data_offset,
        "image_data_size": image_data_size,
        "depth_offset": depth_offset,
        "depth_data_size": depth_data_size,
        "total_size": depth_offset + depth_data_size,
    }


class ObsShmWriter:
    """共享内存观测写者（SDK 进程侧）：创建共享内存块并持续写入最新观测帧。

    - ``create`` 时初始化 header 几何字段（含版本 = 8）；``write`` 每帧写
      qpos（状态向量）+ action（本拍实际执行向量）+ joint_target（最终目标）+ pose（实测位姿）+
      pose_target（目标位姿）+ raw RGB 图像。
    - ``close()`` 释放本进程句柄；``unlink()`` 删除共享内存（由 SDK 进程退出时调用）。
    """

    def __init__(
        self,
        name: str,
        image_count: int,
        image_size: tuple[int, int],
        qpos_dim: int,
        action_dim: int,
        pose_dim: int = 0,
        pose_target_dim: int = 0,
        depth_count: int = 0,
        depth_size: tuple[int, int] | None = None,
        joint_target_dim: int = 0,
    ):
        """``qpos_dim`` / ``action_dim`` = 状态向量维数（每臂「值 + 夹爪」× 臂数，双臂 14）；
        ``pose_dim`` 为 0 → 不占实测位姿区；``pose_target_dim`` 必须为 0 或等于 ``pose_dim``。"""
        self.name = name
        self.image_count = image_count
        self.image_size = tuple(image_size)  # (width, height)
        self.qpos_dim = qpos_dim
        self.action_dim = action_dim
        self.joint_target_dim = int(joint_target_dim)
        self.pose_dim = int(pose_dim)
        self.pose_target_dim = int(pose_target_dim)
        self.depth_count = int(depth_count)
        self.depth_size = tuple(self.image_size if depth_size is None else depth_size)
        self._layout = _layout(
            image_count,
            self.image_size,
            qpos_dim,
            action_dim,
            self.pose_dim,
            self.pose_target_dim,
            self.depth_count,
            self.depth_size,
            self.joint_target_dim,
        )

        self._shm = shared_memory.SharedMemory(name=name, create=True, size=self._layout["total_size"])
        self._header = np.ndarray((), dtype=OBS_SHM_HEADER, buffer=self._shm.buf)
        h = self._header
        h["magic"] = _OBS_SHM_MAGIC
        h["version"] = _OBS_SHM_VERSION
        h["frame_seq"] = 0
        # 创建时即开始 freshness 计时：首帧前 writer 退出时，seq=0 reader 也能判陈旧并重连。
        h["timestamp"] = time.time()
        h["image_count"] = image_count
        h["image_height"], h["image_width"], h["image_channels"] = self.image_size[1], self.image_size[0], 3
        h["qpos_dim"] = qpos_dim
        h["qpos_offset"] = self._layout["qpos_offset"]
        h["action_dim"] = action_dim
        h["action_offset"] = self._layout["action_offset"]
        h["joint_target_dim"] = self.joint_target_dim
        h["joint_target_offset"] = self._layout["joint_target_offset"]
        h["pose_dim"] = self.pose_dim
        h["pose_offset"] = self._layout["pose_offset"]
        h["pose_target_dim"] = self.pose_target_dim
        h["pose_target_offset"] = self._layout["pose_target_offset"]
        h["image_data_offset"] = self._layout["image_data_offset"]
        h["image_data_size"] = self._layout["image_data_size"]
        h["depth_count"] = self.depth_count
        h["depth_height"], h["depth_width"] = self.depth_size[1], self.depth_size[0]
        h["depth_offset"] = self._layout["depth_offset"]
        h["depth_data_size"] = self._layout["depth_data_size"]
        h["running"] = 0
        h["capturing"] = 0

        self._qpos = np.ndarray((qpos_dim,), dtype="<f8", buffer=self._shm.buf, offset=self._layout["qpos_offset"])
        self._action = np.ndarray(
            (action_dim,), dtype="<f8", buffer=self._shm.buf, offset=self._layout["action_offset"]
        )
        self._joint_target = (
            np.ndarray(
                (self.joint_target_dim,), dtype="<f8", buffer=self._shm.buf, offset=self._layout["joint_target_offset"]
            )
            if self.joint_target_dim > 0
            else None
        )
        self._pose = (
            np.ndarray((self.pose_dim,), dtype="<f8", buffer=self._shm.buf, offset=self._layout["pose_offset"])
            if self.pose_dim > 0
            else None
        )
        self._pose_target = (
            np.ndarray(
                (self.pose_target_dim,), dtype="<f8", buffer=self._shm.buf, offset=self._layout["pose_target_offset"]
            )
            if self.pose_target_dim > 0
            else None
        )
        self._images = np.ndarray(
            (image_count, self.image_size[1], self.image_size[0], 3),
            dtype="<u1",
            buffer=self._shm.buf,
            offset=self._layout["image_data_offset"],
        )
        self._depths = (
            np.ndarray(
                (self.depth_count, self.depth_size[1], self.depth_size[0]),
                dtype="<u2",
                buffer=self._shm.buf,
                offset=self._layout["depth_offset"],
            )
            if self.depth_count > 0
            else None
        )

    def write(
        self,
        qpos: np.ndarray,
        action: np.ndarray,
        images: list[np.ndarray],
        pose: np.ndarray | None = None,
        pose_target: np.ndarray | None = None,
        depths: list[np.ndarray] | None = None,
        joint_target: np.ndarray | None = None,
    ) -> None:
        """写入最新观测帧（qpos / action / pose / pose_target / images），最后更新 header 动态字段。

        ``qpos`` / ``action`` = 状态 / 实际执行向量（每臂「值 + 夹爪」，同维）；
        ``pose`` / ``pose_target`` 仅在构造时对应维数 > 0 时生效；``None`` 写 NaN，明确标记
        本帧位姿无效，禁止静默复用上一帧值。
        """
        qpos_values = np.asarray(qpos, dtype="<f8")
        action_values = np.asarray(action, dtype="<f8")
        if qpos_values.shape != (self.qpos_dim,):
            raise ValueError(f"qpos shape {qpos_values.shape} != ({self.qpos_dim},)")
        if action_values.shape != (self.action_dim,):
            raise ValueError(f"action shape {action_values.shape} != ({self.action_dim},)")
        if not np.all(np.isfinite(qpos_values)):
            raise ValueError("qpos contains non-finite values")
        if not np.all(np.isfinite(action_values)):
            raise ValueError("action contains non-finite values")
        joint_target_values = None if joint_target is None else np.asarray(joint_target, dtype="<f8")
        if joint_target_values is not None and joint_target_values.shape != (self.joint_target_dim,):
            raise ValueError(f"joint target shape {joint_target_values.shape} != ({self.joint_target_dim},)")
        if joint_target_values is not None and not np.all(np.isfinite(joint_target_values)):
            raise ValueError("joint target contains non-finite values")
        pose_values = None if pose is None else np.asarray(pose, dtype="<f8")
        if pose_values is not None and pose_values.shape != (self.pose_dim,):
            raise ValueError(f"pose shape {pose_values.shape} != ({self.pose_dim},)")
        if pose_values is not None and not np.all(np.isfinite(pose_values)):
            raise ValueError("pose contains non-finite values")
        pose_target_values = None if pose_target is None else np.asarray(pose_target, dtype="<f8")
        if pose_target_values is not None and pose_target_values.shape != (self.pose_target_dim,):
            raise ValueError(f"pose target shape {pose_target_values.shape} != ({self.pose_target_dim},)")
        if pose_target_values is not None and not np.all(np.isfinite(pose_target_values)):
            raise ValueError("pose target contains non-finite values")
        if len(images) != self.image_count:
            raise ValueError(f"image count {len(images)} != {self.image_count}")
        expected_image_shape = (self.image_size[1], self.image_size[0], 3)
        image_values = []
        for image in images:
            if not isinstance(image, np.ndarray):
                raise ValueError("images must be numpy arrays")
            if image.dtype != np.uint8:
                raise ValueError(f"image dtype {image.dtype} != uint8")
            if image.shape != expected_image_shape:
                raise ValueError(f"image shape {image.shape} != {expected_image_shape}")
            image_values.append(image)
        if self._depths is not None:
            if depths is None or len(depths) != self.depth_count:
                raise ValueError(f"depth count {0 if depths is None else len(depths)} != {self.depth_count}")
            depth_values = []
            expected_depth_shape = (self.depth_size[1], self.depth_size[0])
            for depth in depths:
                if not isinstance(depth, np.ndarray):
                    raise ValueError("depths must be numpy arrays")
                if depth.dtype != np.uint16:
                    raise ValueError(f"depth dtype {depth.dtype} != uint16")
                if depth.shape != expected_depth_shape:
                    raise ValueError(f"depth shape {depth.shape} != {expected_depth_shape}")
                depth_values.append(depth)
        else:
            if depths is not None and len(depths) > 0:
                raise ValueError("depths provided but depth_count is zero")
            depth_values = []

        # seqlock：奇数 = 写入中，偶数 = 稳定帧。异常写入保持奇数，下一次成功写会恢复。
        previous = int(self._header["frame_seq"])
        stable = previous if previous % 2 == 0 else previous + 1
        self._header["frame_seq"] = stable + 1
        self._qpos[:] = qpos_values
        self._action[:] = action_values
        if self._joint_target is not None:
            self._joint_target[:] = np.nan if joint_target_values is None else joint_target_values
        if self._pose is not None:
            self._pose[:] = np.nan if pose_values is None else pose_values
        if self._pose_target is not None:
            self._pose_target[:] = np.nan if pose_target_values is None else pose_target_values
        for i, values in enumerate(image_values):
            self._images[i] = values
        for i, values in enumerate(depth_values):
            self._depths[i] = values
        self._header["timestamp"] = time.time()
        self._header["frame_seq"] = stable + 2

    def set_flags(self, running: bool | None = None, capturing: bool | None = None) -> None:
        """更新动态状态位（running / capturing），供 adapter 侧只读判断。"""
        if running is not None:
            self._header["running"] = 1 if running else 0
        if capturing is not None:
            self._header["capturing"] = 1 if capturing else 0

    def close(self) -> None:
        """释放本进程的共享内存句柄（不删除）。"""
        self._shm.close()

    def unlink(self) -> None:
        """删除共享内存（由创建者 / SDK 进程退出时调用）。"""
        try:
            self._shm.unlink()
        except FileNotFoundError:  # noqa: PERF203 已被删除（幂等）
            pass


class ObsShmReader:
    """共享内存观测读者（adapter 侧）：attach 已存在的共享内存块并读取最新观测。

    - 几何字段（图像数量 / 尺寸 / qpos 与 action 维度）与各数据区偏移从 header 读。
    - ``read()`` 返回 ``{"qpos", "action", "images"}``（``pose_dim > 0`` 时额外含 ``"pose"``，
      ``pose_target_dim > 0`` 时额外含 ``"pose_target"``）；无帧 / 撕裂帧 / **陈旧帧**返回 None。
    - ``running`` / ``capturing`` 属性：只读 SDK 侧状态位。
    - **陈旧检测**：写者每帧更新 header ``timestamp``；超过 ``STALE_AFTER`` 秒未更新即视为无帧，
      并按该节奏尝试重新 attach 同名新段（写者快速重启后旧段冻结的场景）。
    """

    # 陈旧阈值（秒）：覆盖 ① 机器人进程快速重启（旧段 unlink 后同名重建，本 reader 仍映射
    # 旧段）② 写者存活但观测线程停更。写者按观测频率发布（``OBS_HZ``，默认 10Hz ≈ 10 帧），
    # 取 1s 既能滤掉抖动又能快速暴露。
    STALE_AFTER = 1.0

    def __init__(self, name: str):
        self.name = name
        self._shm: shared_memory.SharedMemory | None = None
        self._header: np.ndarray | None = None
        self._last_reattach = float("-inf")  # 上次重新 attach 尝试（单调时钟）
        self._attach()  # 首次 attach 失败直接报错（调用方据此判定进程未就绪）

    def _attach(self) -> None:
        """attach 共享内存块并解析 header（首次与陈旧后重新 attach 共用）。"""
        try:
            shm = shared_memory.SharedMemory(name=self.name)  # attach，不 create
        except FileNotFoundError as exc:
            raise ValueError(
                f"Observation shared memory '{self.name}' not found (is the robot SDK process running?)"
            ) from exc
        # attach 端不拥有共享内存：解除 resource_tracker 追踪，避免本进程退出时误 unlink
        # （共享内存生命周期归 create 端 / SDK 进程）——同时消除 resource_tracker 泄漏警告。
        try:
            resource_tracker.unregister(shm._name, "shared_memory")
        except (AttributeError, KeyError):  # noqa: PERF203 已移除 / 无追踪（幂等）
            pass
        try:
            header = np.ndarray((), dtype=OBS_SHM_HEADER, buffer=shm.buf)
        except (TypeError, ValueError) as exc:
            shm.close()
            raise ValueError(f"Invalid observation shared memory '{self.name}' (truncated header)") from exc
        if header["magic"] != _OBS_SHM_MAGIC:
            shm.close()
            raise ValueError(f"Invalid observation shared memory '{self.name}' (bad magic)")
        version = int(header["version"])
        if version != _OBS_SHM_VERSION:
            shm.close()
            raise ValueError(
                f"Observation shared memory '{self.name}' version {version} != {_OBS_SHM_VERSION}："
                "机器人进程与 edge adapter 的共享内存布局不一致，需同步升级（重启机器人进程）"
            )
        try:
            image_count = int(header["image_count"])
            image_size = (int(header["image_width"]), int(header["image_height"]))  # (width, height)
            qpos_dim = int(header["qpos_dim"])
            action_dim = int(header["action_dim"])
            joint_target_dim = int(header["joint_target_dim"])
            pose_dim = int(header["pose_dim"])
            pose_target_dim = int(header["pose_target_dim"])
            depth_count = int(header["depth_count"])
            depth_size = (int(header["depth_width"]), int(header["depth_height"]))
            layout = _layout(
                image_count,
                image_size,
                qpos_dim,
                action_dim,
                pose_dim,
                pose_target_dim,
                depth_count,
                depth_size,
                joint_target_dim,
            )
            geometry = {
                "qpos_offset": layout["qpos_offset"],
                "action_offset": layout["action_offset"],
                "joint_target_offset": layout["joint_target_offset"],
                "pose_offset": layout["pose_offset"],
                "pose_target_offset": layout["pose_target_offset"],
                "image_data_offset": layout["image_data_offset"],
                "image_data_size": layout["image_data_size"],
                "depth_offset": layout["depth_offset"],
                "depth_data_size": layout["depth_data_size"],
            }
            if (
                int(header["image_channels"]) != 3
                or any(int(header[field]) != expected for field, expected in geometry.items())
                or layout["total_size"] != shm.size
            ):
                raise ValueError("geometry does not match the fixed v8 layout")
            qpos = np.ndarray((qpos_dim,), dtype="<f8", buffer=shm.buf, offset=int(header["qpos_offset"]))
            action = np.ndarray((action_dim,), dtype="<f8", buffer=shm.buf, offset=int(header["action_offset"]))
            joint_target = (
                np.ndarray((joint_target_dim,), dtype="<f8", buffer=shm.buf, offset=int(header["joint_target_offset"]))
                if joint_target_dim > 0
                else None
            )
            pose = (
                np.ndarray((pose_dim,), dtype="<f8", buffer=shm.buf, offset=int(header["pose_offset"]))
                if pose_dim > 0
                else None
            )
            pose_target = (
                np.ndarray((pose_target_dim,), dtype="<f8", buffer=shm.buf, offset=int(header["pose_target_offset"]))
                if pose_target_dim > 0
                else None
            )
            images = np.ndarray(
                (image_count, image_size[1], image_size[0], 3),
                dtype="<u1",
                buffer=shm.buf,
                offset=int(header["image_data_offset"]),
            )
            depths = (
                np.ndarray(
                    (depth_count, depth_size[1], depth_size[0]),
                    dtype="<u2",
                    buffer=shm.buf,
                    offset=int(header["depth_offset"]),
                )
                if depth_count > 0
                else None
            )
        except (TypeError, ValueError, OverflowError) as exc:
            shm.close()
            raise ValueError(f"Invalid observation shared memory '{self.name}' (bad layout)") from exc

        # 只有 header 与全部数据区视图均有效时，才原子提交 reader 的新映射。
        self._shm = shm
        self._header = header
        self.image_count = image_count
        self.image_size = image_size
        self.qpos_dim = qpos_dim
        self.action_dim = action_dim
        self.joint_target_dim = joint_target_dim
        self.pose_dim = pose_dim
        self.pose_target_dim = pose_target_dim
        self.depth_count = depth_count
        self.depth_size = depth_size
        self._qpos = qpos
        self._action = action
        self._joint_target = joint_target
        self._pose = pose
        self._pose_target = pose_target
        self._images = images
        self._depths = depths

    def _detach(self) -> None:
        """释放当前映射（不 unlink；共享内存归写者所有）；之后 ``read()`` 返回 None。"""
        if self._shm is not None:
            self._shm.close()
        self._shm = None
        self._header = None

    def _reattach(self) -> None:
        """重新 attach（旧段冻结 / 重连未成功）：关闭旧映射后按名重新接。

        节流：两次尝试间隔 ≥ ``STALE_AFTER``（写者存活但停更时不必每帧 attach）；
        失败则保持「无段」状态，下一次 ``read()`` 继续重试（不碰已关闭的旧缓冲区）。
        """
        now = time.monotonic()
        if now - self._last_reattach < self.STALE_AFTER:
            return
        self._last_reattach = now
        self._detach()
        try:
            self._attach()
        except ValueError:
            pass  # 新段尚未就绪：下帧再试

    @property
    def running(self) -> bool:
        """SDK 进程是否在运行（产出数据）。"""
        return bool(self._header["running"]) if self._header is not None else False

    @property
    def capturing(self) -> bool:
        """SDK 侧是否正在采集。"""
        return bool(self._header["capturing"]) if self._header is not None else False

    def read(self) -> dict | None:
        """读取最新观测帧：``{"qpos", "action", "pose", "pose_target", "images"}``；
        无帧 / 撕裂 / 陈旧帧返回 None。

        ``qpos`` = 状态向量（每臂「值 + 夹爪」）、``action`` = 同维同布局的实际执行向量；
        ``pose``（实测位姿）仅在 ``pose_dim > 0`` 时出现；``pose_target``（目标位姿 =
        ``FK(关节段目标)``）仅在 ``pose_target_dim > 0`` 时出现。

        帧一致性用 frame_seq seqlock 校验：奇数表示写入中；读者只接受前后相同的偶数 seq。
        陈旧判定见 ``STALE_AFTER``：写者已停机
        （进程重启后本 reader 仍映射旧段）时返回 None 并尝试重新 attach，**不把冻结帧
        当实时帧喂给上层**。
        """
        if self._shm is None:  # 段已被替换且重连未成功：本帧无观测
            self._reattach()
            return None
        seq0 = int(self._header["frame_seq"])
        if time.time() - float(self._header["timestamp"]) > self.STALE_AFTER:
            self._reattach()  # 旧段冻结：尝试接同名新段，本帧视为无观测
            return None
        if seq0 == 0:
            return None  # 写者尚未产出第一帧
        if seq0 % 2 != 0:
            return None  # 写者正在覆盖数据区；持续为奇数时由上面的陈旧检测触发重连
        qpos = self._qpos.copy()
        action = self._action.copy()
        joint_target = self._joint_target.copy() if self._joint_target is not None else None
        pose = self._pose.copy() if self._pose is not None else None
        pose_target = self._pose_target.copy() if self._pose_target is not None else None
        images = [self._images[i].copy() for i in range(self.image_count)]
        depths = [self._depths[i].copy() for i in range(self.depth_count)] if self._depths is not None else None
        seq1 = int(self._header["frame_seq"])
        if seq1 != seq0 or seq1 % 2 != 0:
            return None  # 撕裂帧（写入中途），丢弃
        frame = {"qpos": qpos, "action": action, "images": images}
        if joint_target is not None:
            frame["joint_target"] = joint_target
        if pose is not None:
            frame["pose"] = pose
        if pose_target is not None:
            frame["pose_target"] = pose_target
        if depths is not None:
            frame["depths"] = depths
        return frame

    def close(self) -> None:
        """释放本进程的共享内存句柄（reader 不 unlink，由 writer / SDK 进程删除）。"""
        self._detach()


__all__ = ["OBS_SHM_HEADER", "ObsShmReader", "ObsShmWriter"]
