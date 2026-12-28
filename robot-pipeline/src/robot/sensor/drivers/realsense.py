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

import copy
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

from robot.sensor.sensor import Sensor


def find_device_by_serial(devices, serial):
    for i, dev in enumerate(devices):
        if dev.get_info(rs.camera_info.serial_number) == serial:
            return i
    return None


def _intrinsics_payload(intrinsics):
    """Serialize the active video stream intrinsics for the public camera observation."""
    model = getattr(intrinsics, "model", None)
    return {
        "width": int(intrinsics.width),
        "height": int(intrinsics.height),
        "fx": float(intrinsics.fx),
        "fy": float(intrinsics.fy),
        "cx": float(intrinsics.ppx),
        "cy": float(intrinsics.ppy),
        "model": getattr(model, "name", str(model)) if model is not None else "",
        "coeffs": [float(value) for value in getattr(intrinsics, "coeffs", ())],
    }


class RealsenseSensor(Sensor):
    # 支持的 color 输出格式（connect() 用 pixel_format 选择）
    PIXEL_FORMAT_JPG = "jpg"  # color 返回 JPEG 编码 bytes（1 维 ndarray，调用方 imdecode）
    PIXEL_FORMAT_RAW = "raw"  # color 返回原始 RGB ndarray（HxWx3）

    def __init__(self, name):
        super().__init__(name)
        self.enable_depth = False
        self.pixel_format = self.PIXEL_FORMAT_RAW  # 默认 raw（硬件 color 流恒为 BGR8）
        self.context = None
        self.devices = None
        self.pipeline = None
        self.config = None
        self._align = None
        self.intrinsics = None

    def connect(
        self,
        device,
        pixel_format="raw",
        enable_depth=False,
        color_size=None,
        color_fps=30,
        depth_size=None,
        depth_fps=30,
        depth_alignment="raw",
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
        self.enable_depth = enable_depth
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
        if depth_size is None:
            depth_size = (640, 480)
        if (
            not isinstance(depth_size, (list, tuple))
            or len(depth_size) != 2
            or any(type(value) is not int or value <= 0 for value in depth_size)
        ):
            raise ValueError(f"Invalid depth_size: {depth_size!r}")
        if type(depth_fps) is not int or depth_fps <= 0:
            raise ValueError(f"Invalid depth_fps: {depth_fps!r}")
        if depth_alignment not in {"raw", "aligned_to_color"}:
            raise ValueError(f"Invalid depth_alignment: {depth_alignment!r}")
        if not enable_depth and depth_alignment != "raw":
            raise ValueError("depth_alignment requires enable_depth")
        self.depth_alignment = depth_alignment
        self._align = rs.align(rs.stream.color) if depth_alignment == "aligned_to_color" else None

        self.context = rs.context()
        self.devices = list(self.context.query_devices())

        if not self.devices:
            raise RuntimeError("No RealSense devices found")

        serial = device
        device_idx = find_device_by_serial(self.devices, serial)
        if device_idx is None:
            raise RuntimeError(f"Could not find camera with serial number {serial}")

        # 让支持的设备把硬件时钟转换到 Unix 时钟域，便于与关节状态直接比较。
        try:
            sensors = self.devices[device_idx].query_sensors()
        except RuntimeError as exc:
            sensors = []
            debug_print(
                self.name,
                f"Global time configuration unavailable; selecting timestamps per frame: {exc}",
                "WARNING",
            )
        for sensor_index, sensor in enumerate(sensors):
            try:
                if sensor.supports(rs.option.global_time_enabled):
                    sensor.set_option(rs.option.global_time_enabled, 1)
            except RuntimeError as exc:
                debug_print(
                    self.name,
                    f"Global time unavailable for sensor {sensor_index}; selecting timestamps per frame: {exc}",
                    "WARNING",
                )
        # Keep enumeration, option configuration and streaming on the same SDK context/device set.
        self.pipeline = rs.pipeline(self.context)
        self.config = rs.config()

        self.config.enable_device(serial)
        # self.config.disable_all_streams()
        # Enable color stream only
        self.config.enable_stream(rs.stream.color, *color_size, rs.format.bgr8, color_fps)
        if enable_depth:
            self.config.enable_stream(rs.stream.depth, *depth_size, rs.format.z16, depth_fps)

        try:
            profile = self.pipeline.start(self.config)
            self.intrinsics = self._read_intrinsics(profile)
            debug_print(self.name, f"Started camera: {self.name} (SN: {serial})", "INFO")
        except RuntimeError as e:
            raise RuntimeError(f"Error starting camera: {str(e)}")

    def _read_intrinsics(self, profile):
        color = _intrinsics_payload(profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics())
        result = {"color": color, "depth_alignment": self.depth_alignment}
        if self.enable_depth:
            scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
            if not math.isfinite(scale) or scale <= 0:
                raise RuntimeError("camera depth scale must be finite and positive")
            result["depth_scale_m"] = scale
            raw_depth = _intrinsics_payload(
                profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
            )
            result["raw_depth"] = raw_depth
            if self.depth_alignment == "aligned_to_color":
                result["depth"] = copy.deepcopy(color)
                result["depth_intrinsics_source"] = "color"
            else:
                result["depth"] = raw_depth
                result["depth_intrinsics_source"] = "depth"
        return result

    def get_intrinsics(self):
        if self.intrinsics is None:
            raise RuntimeError(f"{self.name}: camera intrinsics unavailable before connect")
        return copy.deepcopy(self.intrinsics)

    @staticmethod
    def _frame_time(frame, fallback_ns):
        """返回 Unix ns 与固定主机校验参考；设备相对时钟绝不冒充 Unix 时间。"""
        metadata = {"capture_start_ns": fallback_ns}
        try:
            domain = frame.get_frame_timestamp_domain()
            stamp_ms = float(frame.get_timestamp())
            if domain in (rs.timestamp_domain.global_time, rs.timestamp_domain.system_time):
                if math.isfinite(stamp_ms) and stamp_ms > 0:
                    whole_ms = int(stamp_ms)
                    timestamp_ns = whole_ms * 1_000_000 + round((stamp_ms - whole_ms) * 1_000_000)
                    if abs(timestamp_ns - fallback_ns) <= MAX_TIMESTAMP_SKEW_NS:
                        return timestamp_ns, metadata
        except (RuntimeError, OverflowError, ValueError):
            pass
        return fallback_ns, metadata

    def get_information(self):
        """读取完整观测，并保留同一帧组的硬件/主机采样时间。"""
        image = self._new_frame()
        frame = self.pipeline.wait_for_frames()
        if self._align is not None:
            frame = self._align.process(frame)

        times, metadata, source_frames = {}, {}, {}
        for stream in ("color", "depth") if self.enable_depth else ("color",):
            source_frame = getattr(frame, f"get_{stream}_frame")()
            if not source_frame:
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

        if self.enable_depth:
            depth_frame = source_frames["depth"]
            image["depth"] = np.asanyarray(depth_frame.get_data()).copy()
            image["depth_scale_m"] = self.intrinsics["depth_scale_m"]

        return image

    def disconnect(self):
        try:
            self.pipeline.stop()
        except Exception as e:
            debug_print(self.name, f"Pipeline stop failed: {e}", "ERROR")
        finally:
            self.intrinsics = None


if __name__ == "__main__":
    cam = RealsenseSensor("test")
    cam.connect("<RealSense 序列号>")  # 现场填写
    cam_list = []
    for i in range(1000):
        print(i)
        data = cam.get_information()["color"]
        cam_list.append(data)
        time.sleep(0.1)
