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

"""Configured RealSense camera with binary stream encoding."""

from __future__ import annotations

import threading
from typing import Any

import cv2
import numpy as np

from robot.sensor.sensor import Sensor


def _resolution(value: Any, label: str) -> tuple[int, int]:
    if not isinstance(value, dict) or set(value) != {"width", "height"}:
        raise ValueError(f"{label} requires width and height")
    width, height = value["width"], value["height"]
    if type(width) is not int or type(height) is not int or width <= 0 or height <= 0:
        raise ValueError(f"{label} width and height must be positive integers")
    return width, height


class RealsenseCameraSensor(Sensor):
    KIND = "camera"
    OBSERVATIONS = ("intrinsics",)
    STREAMS = {"frame": ("color",)}

    def __init__(self, name: str, config: dict[str, Any], *, driver: Any = None):
        if not isinstance(config, dict) or set(config) - {"driver", "serial", "stream"}:
            raise ValueError(f"sensor {name!r} has invalid config")
        if config.get("driver", "realsense") != "realsense":
            raise ValueError(f"sensor {name!r} requires driver realsense")
        self.name = name
        self.serial = config.get("serial")
        if not isinstance(self.serial, str) or not self.serial.strip():
            raise ValueError(f"sensor {name!r} requires a nonempty serial")
        stream = config.get("stream")
        if not isinstance(stream, dict) or set(stream) - {"color", "depth"}:
            raise ValueError(f"sensor {name!r} requires color and optional depth stream settings")
        color = stream.get("color")
        if not isinstance(color, dict) or set(color) != {"width", "height", "fps"}:
            raise ValueError(f"sensor {name!r} color requires width, height and fps")
        self.color_size = _resolution({key: color[key] for key in ("width", "height")}, "color")
        self.color_fps = color["fps"]
        if type(self.color_fps) is not int or self.color_fps <= 0:
            raise ValueError("color fps must be a positive integer")
        depth = stream.get("depth")
        self.enable_depth = depth is not None
        self.depth_alignment = "raw"
        self.depth_size = (640, 480)
        self.depth_fps = 30
        if depth is not None:
            if not isinstance(depth, dict) or set(depth) != {"width", "height", "fps", "alignment"}:
                raise ValueError("depth requires width, height, fps and alignment")
            self.depth_size = _resolution({key: depth[key] for key in ("width", "height")}, "depth")
            self.depth_fps = depth["fps"]
            if type(self.depth_fps) is not int or self.depth_fps <= 0:
                raise ValueError("depth fps must be a positive integer")
            self.depth_alignment = depth["alignment"]
            if self.depth_alignment not in {"raw", "aligned_to_color"}:
                raise ValueError("depth alignment must be raw or aligned_to_color")
        self.STREAMS = {"frame": ("color", "depth") if self.enable_depth else ("color",)}
        self.driver = driver
        self._frame_lock = threading.RLock()

    def connect(self) -> None:
        if self.driver is None:
            from robot.sensor.drivers.realsense import RealsenseSensor

            self.driver = RealsenseSensor(self.name)
        self.driver.connect(
            device=self.serial,
            pixel_format="raw",
            color_size=self.color_size,
            color_fps=self.color_fps,
            enable_depth=self.enable_depth,
            depth_size=self.depth_size,
            depth_fps=self.depth_fps,
            depth_alignment=self.depth_alignment,
        )

    def disconnect(self) -> None:
        self.driver.disconnect()

    def read(self, observation: str) -> Any:
        if observation == "intrinsics":
            getter = getattr(self.driver, "get_intrinsics", None)
            if not callable(getter):
                raise RuntimeError(f"{self.name}: camera driver does not expose intrinsics")
            return getter()
        if observation != "frame":
            raise ValueError(f"unknown observation {observation!r}")
        with self._frame_lock:
            return self.driver.get_information()

    def encode_frame(self, frame: dict, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if channel not in self.STREAMS["frame"]:
            raise ValueError(f"unknown camera stream frame/{channel!r}")
        pixels = frame[channel]
        if channel == "color":
            if not isinstance(pixels, np.ndarray) or pixels.ndim != 3 or pixels.shape[2] != 3:
                raise ValueError("camera color frame must be RGB")
            ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR))
            mime = "image/jpeg"
        else:
            if not isinstance(pixels, np.ndarray) or pixels.dtype != np.uint16 or pixels.ndim != 2:
                raise ValueError("camera depth frame must be uint16")
            ok, encoded = cv2.imencode(".png", pixels)
            mime = "image/png"
        if not ok:
            raise RuntimeError(f"camera {channel} encoding failed")
        timestamp = frame.get("timestamps_ns", {}).get(channel, frame.get("timestamp_ns"))
        headers = {"X-Timestamp-Ns": str(timestamp)} if timestamp is not None else {}
        if channel == "depth":
            headers["X-Depth-Alignment"] = self.depth_alignment
            headers["X-Depth-Encoding"] = "16UC1"
            if "depth_scale_m" in frame:
                headers["X-Depth-Scale-M"] = str(frame["depth_scale_m"])
            headers["X-Depth-Invalid-Value"] = "0"
        return encoded.tobytes(), mime, headers

    def read_stream(self, observation: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if observation != "frame" or channel not in self.STREAMS["frame"]:
            raise ValueError(f"unknown camera stream {observation!r}/{channel!r}")
        frame = self.read("frame")
        return self.encode_frame(frame, channel)
