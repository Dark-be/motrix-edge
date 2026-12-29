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

"""Planar differential-drive servo and local map navigation in MotrixSim."""

from __future__ import annotations

import math
import time

import numpy as np

from robot.controller.controller import Controller
from robot.controller.water.delta import WaterMoveDelta
from robot.controller.water_base_controller import WaterBaseController


def wrap(value):
    return (value + math.pi) % (2 * math.pi) - math.pi


class _VelocityChannel:
    def __init__(self, world):
        self.world = world

    def send(self, *, linear_velocity, angular_velocity):
        self.world.base_velocity(linear_velocity, angular_velocity)

    def close(self):
        pass


class SimBaseController(Controller):
    KIND = "base"
    REQUIRES_TICK = True
    OPERATIONS = WaterBaseController.OPERATIONS
    OBSERVATIONS = WaterBaseController.OBSERVATIONS
    FRAMES = WaterBaseController.FRAMES

    def __init__(self, name, config, *, world):
        super().__init__(name)
        if set(config) - {"driver", "move_delta"} or config.get("driver") != "motrixsim_base":
            raise ValueError("base requires driver motrixsim_base and optional move_delta settings")
        self.world = world
        self.delta_config = config.get("move_delta")
        self.move_delta = None
        self.navigation = {"state": "idle"}

    def connect(self):
        self.navigation = {"state": "idle"}
        self.move_delta = WaterMoveDelta(
            lambda: self.read("map_pose"),
            _VelocityChannel(self.world),
            config=self.delta_config,
            clock=lambda: self.world.time,
            background=False,
        )

    def disconnect(self):
        self.stop()
        if self.move_delta is not None:
            self.move_delta.close()

    def read(self, observation):
        if observation == "map_pose":
            x, y, theta = self.world.positions(["base_x", "base_y", "base_yaw"])
            return {
                "frame_id": "map",
                "pose": {"x": float(x), "y": float(y), "theta": wrap(float(theta))},
                "valid": True,
                "pose_source": "motrixsim/ground_truth",
                "source_timestamp_ns": None,
                "received_at_ns": time.time_ns(),
                "simulation_time_s": self.world.time,
                "current_floor": 0,
                "move_status": self.navigation["state"],
                "estop_state": False,
                "soft_estop_state": False,
                "hard_estop_state": False,
                "error_code": 0,
            }
        if observation == "current_map":
            return {
                "frame_id": "map",
                "map_name": "simulation",
                "floor": 0,
                "info": {"origin_x": -5, "origin_y": -5, "resolution": 0.05, "width": 200, "height": 200},
            }
        if observation == "maps":
            return {"maps": [{"map_name": "simulation", "floor": 0}]}
        if observation == "navigation_status":
            return dict(self.navigation)
        if observation == "move_delta_status":
            return self.move_delta.status()
        return super().read(observation)

    def execute(self, operation, target):
        if operation == "stop":
            if target is not None:
                raise ValueError("stop requires a null target")
            self.stop()
            return {"state": "accepted"}
        if self.navigation["state"] in {"accepted", "running"} or self.move_delta.active():
            raise RuntimeError("base motion already active")
        if operation == "move_delta":
            return self.move_delta.start(target)
        if (
            operation != "navigate_to_pose"
            or not isinstance(target, dict)
            or set(target) != {"map_id", "floor", "x", "y", "yaw", "timeout_s"}
        ):
            raise ValueError("navigate_to_pose requires map_id, floor, x, y, yaw and timeout_s")
        if target["map_id"] != "simulation" or type(target["floor"]) is not int or target["floor"] != 0:
            raise ValueError("simulation map and floor 0 must be loaded")
        x, y, yaw, timeout = (target[k] for k in ("x", "y", "yaw", "timeout_s"))
        if any(type(v) not in (float, int) or not math.isfinite(v) for v in (x, y, yaw, timeout)):
            raise ValueError("navigation values must be finite")
        if not (-5 <= x < 5 and -5 <= y < 5 and -math.pi <= yaw <= math.pi and 0 < timeout <= 120):
            raise ValueError("goal outside map/yaw bounds or timeout outside (0, 120]")
        self.navigation = {
            "state": "accepted",
            "map_id": "simulation",
            "floor": 0,
            "goal": {"x": x, "y": y, "yaw": yaw},
            "reason": None,
        }
        self._deadline = self.world.time + timeout
        return {"state": "accepted"}

    def tick(self, dt):
        self.move_delta.step()
        if self.navigation["state"] not in {"accepted", "running"}:
            return
        self.navigation["state"] = "running"
        if self.world.time >= self._deadline:
            self.navigation.update(state="failed", reason="timeout")
            self.world.base_velocity(0, 0)
            return
        x, y, yaw = self.world.positions(["base_x", "base_y", "base_yaw"])
        goal = self.navigation["goal"]
        dx, dy = goal["x"] - x, goal["y"] - y
        distance = math.hypot(dx, dy)
        if distance > 0.025:
            error = wrap(math.atan2(dy, dx) - yaw)
            linear = min(0.15, distance) if abs(error) < 0.2 else 0.0
        else:
            error = wrap(goal["yaw"] - yaw)
            linear = 0.0
            if abs(error) < 0.03:
                self.navigation.update(state="succeeded", reason=None)
                error = 0.0
        self.world.base_velocity(linear, float(np.clip(2 * error, -0.5, 0.5)))

    def stop(self):
        if self.move_delta is not None:
            self.move_delta.stop()
        if self.navigation["state"] in {"accepted", "running"}:
            self.navigation.update(state="canceled", reason="safe_stop")
        if self.world.model is not None:
            self.world.base_velocity(0, 0)
