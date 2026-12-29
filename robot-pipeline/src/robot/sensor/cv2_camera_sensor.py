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

"""Configured USB camera with binary stream encoding."""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

from robot.sensor.sensor import Sensor


class Cv2CameraSensor(Sensor):
    KIND = "camera"
    STREAMS = {"frame": ("color",)}

    def __init__(self, name: str, config: dict[str, Any], *, driver: Any = None):
        if not isinstance(config, dict) or set(config) - {"driver", "device", "stream"}:
            raise ValueError(f"sensor {name!r} has invalid USB camera config")
        if config.get("driver", "cv2_camera") != "cv2_camera":
            raise ValueError(f"sensor {name!r} requires driver cv2_camera")
        self.name = name
        self.device = config.get("device")
        if not isinstance(self.device, str) or not self.device.strip():
            raise ValueError(f"sensor {name!r} requires a nonempty device path")
        stream = config.get("stream")
        if not isinstance(stream, dict) or set(stream) != {"width", "height", "fps"}:
            raise ValueError(f"sensor {name!r} stream requires width, height and fps")
        if any(type(stream[key]) is not int or stream[key] <= 0 for key in ("width", "height")):
            raise ValueError("USB camera width and height must be positive integers")
        if type(stream["fps"]) not in (int, float) or not math.isfinite(stream["fps"]) or stream["fps"] <= 0:
            raise ValueError("USB camera fps must be positive and finite")
        self.width, self.height, self.fps = stream["width"], stream["height"], stream["fps"]
        self.driver = driver

    def connect(self) -> None:
        if self.driver is None:
            from robot.sensor.drivers.cv2 import Cv2Sensor

            self.driver = Cv2Sensor(self.name)
        self.driver.connect(device=self.device, pixel_format="raw", width=self.width, height=self.height, fps=self.fps)

    def disconnect(self) -> None:
        self.driver.disconnect()

    def read_stream(self, observation: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if observation != "frame" or channel != "color":
            raise ValueError(f"unknown camera stream {observation!r}/{channel!r}")
        frame = self.driver.get_information()
        pixels = frame.get("color") if frame else None
        if not isinstance(pixels, np.ndarray) or pixels.ndim != 3 or pixels.shape[2] != 3:
            raise ValueError("USB camera frame must be RGB")
        ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR))
        if not ok:
            raise RuntimeError("USB camera JPEG encoding failed")
        timestamp = frame.get("timestamp_ns")
        headers = {"X-Timestamp-Ns": str(timestamp)} if timestamp is not None else {}
        return encoded.tobytes(), "image/jpeg", headers
