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

"""MotrixSim RGB camera exposing the existing binary camera contract."""

from __future__ import annotations

from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor
from robot.sensor.sensor import Sensor


class SimCameraSensor(Sensor):
    KIND = "camera"
    OBSERVATIONS = ("intrinsics",)
    # JPEG encoding is exactly the same as hardware cameras.
    encode_frame = RealsenseCameraSensor.encode_frame

    def __init__(self, name, config, *, world):
        super().__init__(name)
        if set(config) - {"driver", "camera", "width", "height", "depth"} or config.get("driver") != "motrixsim_camera":
            raise ValueError("invalid motrixsim_camera config")
        camera = config.get("camera", "wrist")
        if not isinstance(camera, str) or not camera:
            raise ValueError("camera must be a nonempty scene camera prefix")
        width, height = config.get("width", 320), config.get("height", 240)
        if any(type(v) is not int or not 0 < v <= 4096 for v in (width, height)):
            raise ValueError("camera width and height must be integers in [1, 4096]")
        self.world = world
        self.enable_depth = config.get("depth", True)
        if type(self.enable_depth) is not bool:
            raise ValueError("camera depth must be a boolean")
        self.depth_alignment = "aligned_to_color" if self.enable_depth else "raw"
        self.channels = {"color": camera + "_color"}
        self.STREAMS = {"frame": ("color", "depth") if self.enable_depth else ("color",)}
        for channel, camera_name in self.channels.items():
            world.register_camera(camera_name, width, height, depth=self.enable_depth)

    def connect(self):
        self.world.start_renderer()

    def disconnect(self):
        pass  # The assembly owns the renderer and closes it after all devices.

    def read_snapshot(self):
        return self._frame("sparse")

    def read_stream(self, observation, channel):
        if observation != "frame" or channel not in self.STREAMS["frame"]:
            raise ValueError(f"unknown stream {observation!r}/{channel!r}")
        return self.encode_frame(self._frame("full" if channel == "depth" else "none"), channel)

    def read(self, observation):
        if observation == "intrinsics":
            color = self.world.camera_intrinsics(self.channels["color"])
            result = {"color": color, "depth_alignment": self.depth_alignment}
            if self.enable_depth:
                result.update(
                    depth=dict(color), raw_depth=dict(color), depth_intrinsics_source="color", depth_scale_m=0.001
                )
            return result
        if observation != "frame":
            return super().read(observation)
        return self._frame("full")

    def _frame(self, depth_mode):
        capture = self.world.capture(list(self.channels.values()), depth_mode=depth_mode)
        timestamp = capture["timestamp_ns"]
        result = {
            "timestamp_ns": timestamp,
            "timestamps_ns": {k: timestamp for k in self.channels},
            "simulation_time_s": capture["simulation_time_s"],
            **{channel: capture[name] for channel, name in self.channels.items()},
        }
        if self.enable_depth and depth_mode != "none":
            result["depth"] = capture[self.channels["color"] + "_depth"]
            result["depth_scale_m"] = 0.001
            result["timestamps_ns"]["depth"] = timestamp
        return result
