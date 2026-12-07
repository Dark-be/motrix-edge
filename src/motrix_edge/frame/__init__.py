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

"""frame 子包 —— Edge 侧观测帧缓存管理（FrameManager）。

单点管理「最新观测帧」（观测图像 jpeg + 状态 / 目标向量 + 位姿 + 深度图，线程安全）：session /
观测循环每帧写入，preview / ``/v1/depth`` / WebRTC 推流读取。观测图像在 Edge 侧降采样为
``DEFAULT_IMAGE_SIZE`` JPEG，方便内网传输；**深度图原样透传**（``uint16`` 不可降采样——一旦缩放
像素与彩色图的对应关系就没了，见 ``/v1/depth`` 的源分辨率语义）。
"""

import threading
import time

import numpy as np

from motrix_edge.adapter.base import CAMERA_PREFIX

# Edge 侧观测缓存图像尺寸 (width, height)：observe 之后降采样保存，方便内网传输 / WebRTC 推流
DEFAULT_IMAGE_SIZE = (320, 240)

# 预览 / 推流缓存 JPEG 质量：预览分辨率低，80 足够且编码显著更快（提升观测源频率）
_PREVIEW_JPEG_QUALITY = 80


def cache_observation(obs: dict, image_size: tuple[int, int] = DEFAULT_IMAGE_SIZE) -> dict:
    """整理 adapter 观测为 Edge 侧缓存帧：摄像头帧降采样为 ``image_size`` JPEG。

    obs 由 ``adapter.observe()`` 返回（图像为 JPEG，如 640x480）；其余值（qpos / qpos_err / action /
    pose / **深度图**）原样透传——深度是 ``uint16`` 数组，不进 JPEG 也不降采样（降采样会
    破坏「像素 ↔ 深度」的对应关系，而去掉像素对应关系的深度图没有用）。
    """
    cached: dict = {}
    for key, value in obs.items():
        if key.startswith(CAMERA_PREFIX) and isinstance(value, (bytes, bytearray)):
            cached[key] = _resize_image_jpeg(bytes(value), image_size)
        else:
            cached[key] = value
    return cached


def _resize_image_jpeg(jpeg_bytes: bytes, size: tuple[int, int], quality: int = _PREVIEW_JPEG_QUALITY) -> bytes:
    """JPEG bytes 缩放到 size 后重新编码为 JPEG（Edge 侧缓存降采样）。

    ``quality`` 控制 imencode 质量（默认 80）：预览 / 推流用，质量低 → 编码更快、
    体积更小（观测源 ``FrameManager.update`` 热路径，提速显著）。
    """
    import cv2

    arr = cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
    if arr is None:
        return jpeg_bytes
    resized = cv2.resize(arr, (size[0], size[1]), interpolation=cv2.INTER_LINEAR)  # (width, height)
    ok, buf = cv2.imencode(".jpg", resized, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return buf.tobytes() if ok else jpeg_bytes


class FrameManager:
    """Edge 侧观测帧缓存管理器（线程安全，单活跃最新帧）。

    - ``update(obs)``：写入最新观测（``adapter.observe()`` 返回；图像降采样为 jpeg）。
    - ``latest()``：读取最新观测帧（供 preview / WebRTC 推流）；无帧返回 None。
    - ``latest_versioned()`` / ``wait_for_update()``：按单调版本等待**新一帧**，供多帧采样使用。
    - ``clear()``：清空缓存（会话结束 / 退出时）。
    """

    def __init__(self, image_size: tuple[int, int] = DEFAULT_IMAGE_SIZE):
        self._image_size = image_size
        self._latest: dict | None = None
        self._lock = threading.Lock()
        self._updated = threading.Condition(self._lock)
        self._revision = 0
        self._updated_at: float | None = None

    @property
    def image_size(self) -> tuple[int, int]:
        """Edge 侧缓存图像尺寸（预览 / WebRTC 推流分辨率）。"""
        return self._image_size

    def update(self, obs: dict) -> None:
        """写入最新观测帧（图像降采样为 Edge 侧尺寸 jpeg）。"""
        cached = cache_observation(obs, self._image_size)
        with self._updated:
            self._latest = cached
            self._updated_at = time.monotonic()
            self._revision += 1
            self._updated.notify_all()

    def latest(self) -> dict | None:
        """读取最新观测帧（线程安全；无帧返回 None）。"""
        with self._lock:
            return self._latest

    def latest_age_s(self) -> float | None:
        """Age of the cached observation, or None before the first update."""
        with self._lock:
            return None if self._updated_at is None else time.monotonic() - self._updated_at

    def latest_versioned(self) -> tuple[int, dict | None]:
        """返回 ``(revision, latest)``；revision 每次更新 / 清空都严格递增。"""
        with self._lock:
            return self._revision, self._latest

    def wait_for_update(self, after_revision: int, timeout: float | None = None) -> tuple[int, dict | None]:
        """等待 revision 大于 ``after_revision``，超时则返回当前版本与帧。

        以通知驱动等待，消费者不会按固定 sleep 猜观测频率，也不会把同一缓存帧重复当成多份样本。
        """
        with self._updated:
            self._updated.wait_for(lambda: self._revision > after_revision, timeout=timeout)
            return self._revision, self._latest

    def clear(self) -> None:
        """清空缓存。"""
        with self._updated:
            self._latest = None
            self._updated_at = None
            self._revision += 1
            self._updated.notify_all()


__all__ = ["DEFAULT_IMAGE_SIZE", "FrameManager", "cache_observation"]
