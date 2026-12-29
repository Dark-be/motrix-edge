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

"""Offline RGB camera with optional aligned depth stream."""

from __future__ import annotations

from typing import Any

import cv2
import numpy as np

from .sensor import Sensor


class TestVisionSensor(Sensor):
    KIND = "camera"

    def __init__(self, name: str, config: dict[str, Any]):
        super().__init__(name)
        if config.get("driver", "virtual") != "virtual":
            raise ValueError(f"sensor {name!r} requires driver virtual")
        stream = config["stream"]
        self.width = int(stream["width"])
        self.height = int(stream["height"])
        self.fps = float(stream["fps"])
        if self.width <= 0 or self.height <= 0 or self.fps <= 0:
            raise ValueError("camera width, height and fps must be positive")
        self.seed = int(config.get("seed", 0))
        self.enable_depth = bool(stream.get("depth", False))
        self.STREAMS = {"frame": ("color", "depth") if self.enable_depth else ("color",)}
        self._frame = 0
        self._x = np.arange(self.width, dtype=np.uint16)[None, :]
        self._y = np.arange(self.height, dtype=np.uint16)[:, None]

    def connect(self) -> None:
        self._frame = 0

    def disconnect(self) -> None:
        pass

    def read(self, observation: str) -> dict[str, Any]:
        if observation != "frame":
            raise ValueError(f"unknown observation {observation!r}")
        self._frame += 1
        phase = self._frame * 3 + self.seed * 71
        color = np.empty((self.height, self.width, 3), dtype=np.uint8)
        color[:, :, 0] = (self._x + phase) % 256
        color[:, :, 1] = (self._y + self.seed * 53) % 256
        color[:, :, 2] = (self._x // 2 + self._y // 2 + phase) % 256
        frame = self._new_frame()
        frame["color"] = color
        if self.enable_depth:
            frame["depth"] = np.broadcast_to(1000 + self._x, (self.height, self.width)).copy()
        return frame

    def read_stream(self, observation: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if channel not in self.STREAMS.get(observation, ()):
            raise ValueError(f"unknown camera stream {observation!r}/{channel!r}")
        frame = self.read("frame")
        if channel == "color":
            ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(frame["color"], cv2.COLOR_RGB2BGR))
            mime = "image/jpeg"
        else:
            ok, encoded = cv2.imencode(".png", frame["depth"])
            mime = "image/png"
        if not ok:
            raise RuntimeError(f"virtual camera {channel} encoding failed")
        headers = {"X-Timestamp-Ns": str(frame["timestamp_ns"])}
        if channel == "depth":
            headers.update({"X-Depth-Alignment": "aligned_to_color", "X-Depth-Encoding": "16UC1"})
        return encoded.tobytes(), mime, headers
