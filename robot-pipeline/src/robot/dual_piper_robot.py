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

"""Dual Piper model: four arms and three RealSense cameras."""

from __future__ import annotations

from typing import Any

from robot.composition.teleop_capture import TeleopMcapCapture
from robot.controller.piper_controller import PiperController
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor
from robot.teleop_robot import TeleopRobot


class DualPiperRobot(TeleopRobot):
    def __init__(self, config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0):
        controllers = {name: PiperController(name, settings) for name, settings in config["controllers"].items()}
        sensors = {name: RealsenseCameraSensor(name, settings) for name, settings in config.get("sensors", {}).items()}
        super().__init__(config["name"], config["teleop"], controllers=controllers, sensors=sensors)
        self.validate_composition()
        if collector is not None:
            self.capture = TeleopMcapCapture(self, collector, state_hz=control_hz, robot_type="dual_piper")
