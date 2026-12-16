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

"""Build a robot from the already merged model and machine configuration."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Any

from robot.assembly import Component
from robot.base_robot import BaseRobot

ComponentFactory = Callable[[str, dict[str, Any]], Component]


def build_assembly(
    config: Mapping[str, Any],
    *,
    factories: Mapping[str, ComponentFactory] | None = None,
) -> BaseRobot:
    """Instantiate components by driver name, after machine profile merging."""
    if not isinstance(config, Mapping):
        raise ValueError("robot config must be a mapping")
    allowed = {"name", "type", "controllers", "sensors", "teleop", "recording"}
    if set(config) - allowed:
        raise ValueError(f"unknown robot config keys {sorted(set(config) - allowed)}")
    name = config.get("name")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("robot.name must be a nonempty string")
    if factories is None:
        from robot.alicia_component import AliciaLeaderComponent
        from robot.camera_component import RealsenseCameraComponent
        from robot.cv2_camera_component import Cv2CameraComponent
        from robot.navigation.water import WaterBaseComponent
        from robot.piper_component import PiperArmComponent

        factories = {
            "piper": PiperArmComponent,
            "alicia_leader": AliciaLeaderComponent,
            "realsense": RealsenseCameraComponent,
            "cv2_camera": Cv2CameraComponent,
            "water": WaterBaseComponent,
        }

    robot_type = config.get("type", "assembly")
    if robot_type in {"dual_piper_assembly", "dual_alicia_piper_assembly", "dual_arm_teleop"}:
        from robot.dual_arm_teleop import DualArmTeleopRobot

        robot = DualArmTeleopRobot(name, config.get("teleop"))
    elif robot_type == "assembly":
        if "teleop" in config:
            raise ValueError("robot.teleop requires a composition implementation")
        robot = BaseRobot(name)
    else:
        raise ValueError(f"unknown assembly robot type {robot_type!r}")
    for section, register in (("controllers", robot.add_controller), ("sensors", robot.add_sensor)):
        declarations = config.get(section, {})
        if not isinstance(declarations, Mapping):
            raise ValueError(f"robot.{section} must be a mapping")
        for component_name, raw in declarations.items():
            if not isinstance(raw, dict):
                raise ValueError(f"robot.{section}.{component_name} must be a mapping")
            driver = raw.get("driver")
            if not isinstance(driver, str) or driver not in factories:
                raise ValueError(f"robot.{section}.{component_name} has unknown driver {driver!r}")
            register(component_name, factories[driver](component_name, raw))
    validate = getattr(robot, "validate_composition", None)
    if callable(validate):
        validate()
    if "recording" in config:
        from robot.observation_recorder import ObservationRecorder

        robot.recorder = ObservationRecorder(robot, config["recording"])
    return robot
