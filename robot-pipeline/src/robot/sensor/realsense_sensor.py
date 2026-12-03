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

import math
import time

import cv2
import numpy as np
import pyrealsense2 as rs
from utils.data_handler import debug_print
from utils.observation_time import (
    KEY_TIMESTAMP_METADATA,
    KEY_TIMESTAMP_NS,
    KEY_TIMESTAMPS_NS,
    MAX_TIMESTAMP_SKEW_NS,
)

from .sensor import Sensor


def find_device_by_serial(devices, serial):
    for i, dev in enumerate(devices):
        if dev.get_info(rs.camera_info.serial_number) == serial:
            return i
    return None


class RealsenseSensor(Sensor):
    # 支持的 color 输出格式（connect() 用 pixel_format 选择）
    PIXEL_FORMAT_JPG = "jpg"  # color 返回 JPEG 编码 bytes（1 维 ndarray，调用方 imdecode）
    PIXEL_FORMAT_RAW = "raw"  # color 返回原始 RGB ndarray（HxWx3）

    def __init__(self, name):
        super().__init__(name)
        self.enable_depth = False
        self.align_depth = False
        self.pixel_format = self.PIXEL_FORMAT_RAW  # 默认 raw（硬件 color 流恒为 BGR8）
        self.context = None
        self.devices = None
        self.pipeline = None
        self.config = None
        self.align = None
        self.color_size = None
        self.color_intrinsics: dict = {}
        self.depth_scale: float | None = None

    def connect(
        self,
        device,
        pixel_format="raw",
        enable_depth=False,
        align_depth=None,
        color_size=None,
        color_fps=30,
    ):
        """连接 RealSense，选择 color 输出格式（jpg | raw）。

        - ``"jpg"`` / ``"jpeg"`` / ``"mjpeg"`` → ``color`` 返回 JPEG 编码 bytes（1 维 ndarray）；
        - ``"raw"`` → ``color`` 返回原始 RGB ndarray（HxWx3）。
        硬件 color 流恒为 BGR8（rs.pipeline），``pixel_format`` 只决定输出编码。
        """
        pixel_format = str(pixel_format).lower()
        if pixel_format in ("jpg", "jpeg", "mjpeg"):
            self.pixel_format = self.PIXEL_FORMAT_JPG
        elif pixel_format in ("raw", "rgb"):
            self.pixel_format = self.PIXEL_FORMAT_RAW
        else:
            raise ValueError(f"Unsupported pixel_format: {pixel_format!r} (expected 'jpg' or 'raw')")
        if not isinstance(enable_depth, bool):
            raise ValueError("enable_depth must be a boolean")
        if align_depth is None:
            # 旧调用方只传 enable_depth=True 时保持原来的“对齐并返回深度”语义。
            align_depth = enable_depth
        if not isinstance(align_depth, bool):
            raise ValueError("align_depth must be a boolean")
        if align_depth and not enable_depth:
            raise ValueError("align_depth requires enable_depth=True")
        self.enable_depth = enable_depth
        self.align_depth = align_depth
        if color_size is None:
            color_size = (640, 480)
        else:
            try:
                color_size = tuple(color_size)
            except TypeError:
                raise ValueError(f"Invalid color_size: {color_size!r}") from None
        if len(color_size) != 2 or any(
            not isinstance(value, int) or isinstance(value, bool) or value <= 0 for value in color_size
        ):
            raise ValueError(f"Invalid color_size: {color_size!r}")
        if not isinstance(color_fps, int) or isinstance(color_fps, bool) or color_fps <= 0:
            raise ValueError(f"Invalid color_fps: {color_fps!r}")
        color_size = tuple(int(value) for value in color_size)
        color_fps = int(color_fps)

        self.context = rs.context()
        self.devices = list(self.context.query_devices())

        if not self.devices:
            raise RuntimeError("No RealSense devices found")

        serial = device
        device_idx = find_device_by_serial(self.devices, serial)
        if device_idx is None:
            raise RuntimeError(f"Could not find camera with serial number {serial}")

        # 让支持的设备把硬件时钟转换到 Unix 时钟域，便于与关节状态直接比较。
        for sensor in self.devices[device_idx].query_sensors():
            if sensor.supports(rs.option.global_time_enabled):
                sensor.set_option(rs.option.global_time_enabled, 1)
        # Keep enumeration, option configuration and streaming on the same SDK context/device set.
        self.pipeline = rs.pipeline(self.context)
        self.config = rs.config()

        self.config.enable_device(serial)
        # self.config.disable_all_streams()
        # Enable color stream only
        self.config.enable_stream(rs.stream.color, *color_size, rs.format.bgr8, color_fps)
        if enable_depth:
            self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

        try:
            self.pipeline.start(self.config)
            debug_print(self.name, f"Started camera: {self.name} (SN: {serial})", "INFO")
        except RuntimeError as e:
            raise RuntimeError(f"Error starting camera: {str(e)}")
        self.align = rs.align(rs.stream.color) if self.align_depth else None

        self.color_size = tuple(color_size)
        try:
            active = self.pipeline.get_active_profile()
            stream = active.get_stream(rs.stream.color).as_video_stream_profile()
            intr = stream.get_intrinsics()
            self.color_intrinsics = self._intrinsics_payload(intr)
            if self.enable_depth:
                self.depth_scale = float(active.get_device().first_depth_sensor().get_depth_scale())
        except (RuntimeError, AttributeError, TypeError, ValueError) as exc:  # 元数据拿不到 → 深度 / 坐标功能关闭
            debug_print(self.name, f"camera intrinsics unavailable: {exc}", "WARNING")

    @staticmethod
    def _intrinsics_payload(intr) -> dict:
        """RealSense 彩色内参 → Edge 契约键（主点用 ppx/ppy，不是 OpenCV 的 cx/cy）。"""
        return {
            "fx": float(intr.fx),
            "fy": float(intr.fy),
            "cx": float(intr.ppx),
            "cy": float(intr.ppy),
        }

    def camera_information(self) -> dict:
        """相机静态元数据（键名与 edge adapter 契约一致，见 ``http_contract``）。

        ``intrinsics`` = **彩色内参**（深度开启且对齐后，深度图与彩色图共用同一像素网格，
        故它就是反投影用的那套内参）；``depth`` 段（无深度时为 None）含
        ``scale``（原始值 → 米）与 ``aligned_to_color``。
        """
        size = self.color_size or (0, 0)
        info: dict = {
            "name": self.name,
            "width": int(size[0]),
            "height": int(size[1]),
            "intrinsics": dict(self.color_intrinsics or {}),
            "depth": None,
        }
        if self.enable_depth and self.depth_scale is not None:
            info["depth"] = {"scale": float(self.depth_scale), "aligned_to_color": self.align is not None}
        return info

    @staticmethod
    def _frame_time(frame, fallback_ns):
        """返回 Unix ns 与来源；设备相对时钟绝不冒充 Unix 时间。"""
        metadata = {"source": "host_capture_start"}
        try:
            domain = frame.get_frame_timestamp_domain()
            stamp_ms = float(frame.get_timestamp())
            if domain in (rs.timestamp_domain.global_time, rs.timestamp_domain.system_time):
                if math.isfinite(stamp_ms) and stamp_ms > 0:
                    timestamp_ns = round(stamp_ms * 1_000_000)
                    if abs(timestamp_ns - fallback_ns) <= MAX_TIMESTAMP_SKEW_NS:
                        metadata["source"] = (
                            "global_time" if domain == rs.timestamp_domain.global_time else "system_time"
                        )
                        return timestamp_ns, metadata
        except RuntimeError:
            pass
        return fallback_ns, metadata

    def get_information(self):
        """读取完整观测，并保留同一帧组的硬件/主机采样时间。"""
        image = {KEY_TIMESTAMP_NS: time.time_ns()}
        frame = self.pipeline.wait_for_frames()
        if self.align is not None:
            frame = self.align.process(frame)

        times, metadata, source_frames = {}, {}, {}
        # stream_only 的深度帧留在 SDK 帧组中：不访问帧对象、不取时间、不复制像素。
        for stream in ("color", "depth") if self.align_depth else ("color",):
            source_frame = getattr(frame, f"get_{stream}_frame")()
            if not source_frame:
                if stream == "depth":
                    continue
                raise RuntimeError(f"Failed to get {stream} frame.")
            source_frames[stream] = source_frame
            times[stream], metadata[stream] = self._frame_time(source_frame, image[KEY_TIMESTAMP_NS])
        image[KEY_TIMESTAMP_NS] = times["color"]
        image[KEY_TIMESTAMPS_NS] = times
        image[KEY_TIMESTAMP_METADATA] = metadata

        color_frame = source_frames["color"]
        tmp_img = np.asanyarray(color_frame.get_data())
        if self.pixel_format == self.PIXEL_FORMAT_JPG:
            # 不需要转换为 BGR 格式，因为 RealSense 输出的已经是 BGR
            image["color"] = cv2.imencode(".jpg", tmp_img)[1]
        else:
            # BGR → RGB；复制 SDK 帧缓冲，保证相机下一次取帧不会改写已发布图像。
            image["color"] = np.ascontiguousarray(tmp_img[:, :, ::-1])

        if "depth" in source_frames:
            depth_frame = source_frames["depth"]
            image["depth"] = np.asanyarray(depth_frame.get_data()).copy()

        return image

    def disconnect(self):
        try:
            self.pipeline.stop()
        except Exception as e:
            debug_print(self.name, f"Pipeline stop failed: {e}", "ERROR")


if __name__ == "__main__":
    cam = RealsenseSensor("test")
    cam.connect("<RealSense 序列号>")  # 现场填写
    cam_list = []
    for i in range(1000):
        print(i)
        data = cam.get_information()["color"]
        cam_list.append(data)
        time.sleep(0.1)
