# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.
"""Dual Alicia leaders and Piper followers with model-owned camera selection."""

from __future__ import annotations

from typing import Any

from robot.controller.alicia_leader_controller import AliciaLeaderController
from robot.controller.piper_arm_controller import PiperArmController
from robot.dual_arm_teleop import TeleopRobot
from robot.sensor.cv2_camera_sensor import Cv2CameraSensor
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor


class DualAliciaPiperRobot(TeleopRobot):
    def __init__(self, config: dict[str, Any]):
        controllers = {
            name: (AliciaLeaderController if name.startswith("master/") else PiperArmController)(name, settings)
            for name, settings in config["controllers"].items()
        }
        sensors = {
            name: (RealsenseCameraSensor if name == "camera/head" else Cv2CameraSensor)(name, settings)
            for name, settings in config.get("sensors", {}).items()
        }
        super().__init__(config["name"], config["teleop"], controllers=controllers, sensors=sensors)
        self.validate_composition()
