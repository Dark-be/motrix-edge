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

"""Select a concrete robot model; each model assembles its own devices."""

from __future__ import annotations

import importlib
from typing import Any

from robot.base_robot import BaseRobot

ROBOT_MODELS = {
    "dual_piper": ("robot.dual_piper_robot", "DualPiperRobot"),
    "dual_alicia_piper": ("robot.dual_alicia_piper_robot", "DualAliciaPiperRobot"),
    "single_piper": ("robot.single_piper_robot", "SinglePiperRobot"),
    "rm_mobile": ("robot.mobile_base_robot", "MobileBaseRobot"),
    "single_rm_mobile": ("robot.single_rm_mobile_robot", "SingleRmMobileRobot"),
    "sim_single_rm_mobile": ("robot.sim_single_rm_mobile_robot", "SimSingleRmMobileRobot"),
    "test_robot": ("robot.test_robot", "TestRobot"),
}


def build_robot(config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0) -> BaseRobot:
    model = config.get("type")
    if model not in ROBOT_MODELS:
        raise ValueError(f"unknown robot model {model!r}; available: {', '.join(ROBOT_MODELS)}")
    module_name, class_name = ROBOT_MODELS[model]
    cls = getattr(importlib.import_module(module_name), class_name)
    return cls(config, collector=collector, control_hz=control_hz)
