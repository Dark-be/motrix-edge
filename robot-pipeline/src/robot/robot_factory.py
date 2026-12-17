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

"""Instantiate configured controllers and sensors for a robot class."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Any

from robot.base_robot import BaseRobot

DeviceFactory = Callable[[str, dict[str, Any]], Any]


def build_robot(
    config: Mapping[str, Any],
    *,
    factories: Mapping[str, DeviceFactory] | None = None,
) -> BaseRobot:
    """Instantiate devices by driver name, after machine profile merging."""
    if not isinstance(config, Mapping):
        raise ValueError("robot config must be a mapping")
    allowed = {"name", "type", "controllers", "sensors", "teleop"}
    if set(config) - allowed:
        raise ValueError(f"unknown robot config keys {sorted(set(config) - allowed)}")
    name = config.get("name")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("robot.name must be a nonempty string")
    if factories is None:
        from robot.controller.alicia_leader_controller import AliciaLeaderController
        from robot.controller.piper_arm_controller import PiperArmController
        from robot.controller.water_base_controller import WaterBaseController
        from robot.sensor.cv2_camera_sensor import Cv2CameraSensor
        from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor

        factories = {
            "piper": PiperArmController,
            "alicia_leader": AliciaLeaderController,
            "realsense": RealsenseCameraSensor,
            "cv2_camera": Cv2CameraSensor,
            "water": WaterBaseController,
        }

    robot_type = config.get("type", "robot")
    if robot_type == "dual_arm_teleop":
        from robot.dual_arm_teleop import DualArmTeleopRobot

        robot_class = DualArmTeleopRobot
    elif robot_type == "robot":
        if "teleop" in config:
            raise ValueError("robot.teleop requires a composition implementation")
        robot_class = BaseRobot
    else:
        raise ValueError(f"unknown robot type {robot_type!r}")
    devices = {"controllers": {}, "sensors": {}}
    for section in devices:
        declarations = config.get(section, {})
        if not isinstance(declarations, Mapping):
            raise ValueError(f"robot.{section} must be a mapping")
        for component_name, raw in declarations.items():
            if not isinstance(raw, dict):
                raise ValueError(f"robot.{section}.{component_name} must be a mapping")
            driver = raw.get("driver")
            if not isinstance(driver, str) or driver not in factories:
                raise ValueError(f"robot.{section}.{component_name} has unknown driver {driver!r}")
            device = factories[driver](component_name, raw)
            devices[section][component_name] = device
    if robot_class is BaseRobot:
        robot = robot_class(name, **devices)
    else:
        robot = robot_class(name, config.get("teleop"), **devices)
    validate = getattr(robot, "validate_composition", None)
    if callable(validate):
        validate()
    return robot
