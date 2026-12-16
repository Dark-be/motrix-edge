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

"""Read-only Alicia teaching arm with an independently configured serial port."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from robot.arm_schemas import GRIPPER_SCHEMA, JOINT_SCHEMA
from robot.assembly import Component, Observation


class AliciaLeaderComponent(Component):
    KIND = "arm_leader"
    OBSERVATIONS = (
        Observation("joint", value_schema=JOINT_SCHEMA),
        Observation("gripper", value_schema=GRIPPER_SCHEMA),
    )

    def __init__(self, name: str, config: dict[str, Any], *, driver: Any = None):
        if not isinstance(config, dict) or set(config) - {"driver", "port", "read_hz"}:
            raise ValueError(f"controller {name!r} has invalid Alicia config")
        self.name = name
        self.port = config.get("port")
        self.read_hz = config.get("read_hz", 30)
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError(f"controller {name!r} requires a nonempty port")
        if type(self.read_hz) not in (int, float) or not math.isfinite(self.read_hz) or self.read_hz <= 0:
            raise ValueError(f"controller {name!r} read_hz must be positive and finite")
        self.driver = driver

    def connect(self) -> None:
        if self.driver is None:
            from robot.controller.alicia_teach_controller import AliciaTeachController

            self.driver = AliciaTeachController(self.name)
        self.driver.connect(port=self.port, collect_frequency_hz=float(self.read_hz))

    def disconnect(self) -> None:
        self.driver.disconnect()

    def read(self, observation: str) -> Any:
        if observation == "joint":
            value = np.asarray(self.driver.get_joint(), dtype=np.float64)
            if value.shape != (6,) or not np.all(np.isfinite(value)):
                raise ValueError("Alicia joint reading requires six finite values")
            return value.copy()
        if observation == "gripper":
            value = float(self.driver.get_gripper())
            if not math.isfinite(value):
                raise ValueError("Alicia gripper reading must be finite")
            return value
        raise ValueError(f"unknown Alicia observation {observation!r}")
