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

"""RM65 arm and WATER mobile base as peer controllers."""

from __future__ import annotations

from typing import Any

from config import resolve_config_file

from robot.base_robot import BaseRobot
from robot.calibration.frames import load_frames
from robot.controller.rm_controller import RmController
from robot.controller.water_base_controller import WaterBaseController
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor
from robot.sensor.scene_sensor import SceneSensor


class SingleRmMobileRobot(BaseRobot):
    def __init__(self, config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0):
        if collector is not None:
            raise ValueError("single RM mobile has no capture mapping")
        devices = config["controllers"]
        arm = RmController("arm", devices["arm"])
        base = WaterBaseController("base", devices["base"])
        cameras = {name: RealsenseCameraSensor(name, settings) for name, settings in config.get("sensors", {}).items()}
        sensors: dict[str, Any] = dict(cameras)

        scene = config.get("scene")
        if scene is not None:
            if not isinstance(scene, dict) or set(scene) - {"camera", "camera_name", "frames"}:
                raise ValueError("robot.scene has invalid config")
            camera_key = scene.get("camera", "camera/wrist")
            camera_name = scene.get("camera_name", "cam_wrist")
            frames_name = scene.get("frames", "calibration/single_rm_mobile_frames.json")
            if not all(isinstance(value, str) and value.strip() for value in (camera_key, camera_name, frames_name)):
                raise ValueError("robot.scene requires nonempty camera, camera_name and frames")
            if camera_key not in cameras:
                raise ValueError(f"scene camera {camera_key!r} is not configured in robot.sensors")
            calibration = load_frames(resolve_config_file(frames_name))
            sensors["scene"] = SceneSensor(
                "scene",
                arm=arm,
                base=base,
                camera=cameras[camera_key],
                calibration=calibration,
                camera_name=camera_name,
            )

        super().__init__(
            config["name"],
            controllers={"arm": arm, "base": base},
            sensors=sensors,
        )
