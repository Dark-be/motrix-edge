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

"""Position-controlled lift in the shared physics world."""

import math

from robot.controller.controller import Controller


class SimLiftController(Controller):
    KIND = "lift"
    REQUIRES_TICK = True
    OPERATIONS = ("position_target", "stop")
    OBSERVATIONS = ("position", "control")

    def __init__(self, name, config, *, world):
        super().__init__(name)
        if set(config) - {"driver"} or config.get("driver") != "motrixsim_lift":
            raise ValueError("lift requires driver motrixsim_lift")
        self.world = world
        self.target = self.commanded = world.initial_lift

    def connect(self):
        self.target = self.commanded = self.world.initial_lift

    def disconnect(self):
        self.stop()

    def read(self, observation):
        if observation == "position":
            return float(self.world.positions(["lift"])[0])
        if observation == "control":
            return {
                "range_m": [0, 1.05],
                "max_speed_mps": 0.15,
                "target_m": self.target,
                "moving": abs(self.target - self.read("position")) > 0.002,
            }
        return super().read(observation)

    def execute(self, operation, target):
        if operation == "stop" and target is None:
            self.stop()
        elif (
            operation == "position_target"
            and type(target) in (float, int)
            and math.isfinite(target)
            and 0 <= target <= 1.05
        ):
            self.target = float(target)
        else:
            raise ValueError("lift requires position_target in [0, 1.05] or stop with null")
        return {"state": "accepted"}

    def tick(self, dt):
        self.commanded += max(-0.15 * dt, min(0.15 * dt, self.target - self.commanded))
        self.world.targets(["lift"], [self.commanded])

    def stop(self):
        if self.world.model is not None:
            self.target = self.commanded = self.read("position")
            self.world.targets(["lift"], [self.commanded])
