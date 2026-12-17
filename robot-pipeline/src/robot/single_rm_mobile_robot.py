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

from robot.base_robot import BaseRobot
from robot.controller.rm_controller import RmController
from robot.controller.water_base_controller import WaterBaseController
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor


class SingleRmMobileRobot(BaseRobot):
    def __init__(self, config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0):
        if collector is not None:
            raise ValueError("single RM mobile has no capture mapping")
        devices = config["controllers"]
        sensors = config.get("sensors", {})
        super().__init__(
            config["name"],
            controllers={
                "arm": RmController("arm", devices["arm"]),
                "base": WaterBaseController("base", devices["base"]),
            },
            sensors={name: RealsenseCameraSensor(name, settings) for name, settings in sensors.items()},
        )
