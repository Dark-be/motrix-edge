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

"""Offline dual-arm, three-camera robot using the standard assembly contract."""

from __future__ import annotations

from typing import Any

from robot.base_robot import BaseRobot
from robot.controller.test_arm_controller import TestArmController
from robot.sensor.test_vision_sensor import TestVisionSensor


class TestRobot(BaseRobot):
    def __init__(self, config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0):
        controllers = {name: TestArmController(name, settings) for name, settings in config["controllers"].items()}
        sensors = {name: TestVisionSensor(name, settings) for name, settings in config["sensors"].items()}
        super().__init__(config["name"], controllers=controllers, sensors=sensors)
