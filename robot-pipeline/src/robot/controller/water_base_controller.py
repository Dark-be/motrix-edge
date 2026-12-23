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

"""WATER chassis controller for map navigation and short relative moves."""

from __future__ import annotations

import math

from robot.controller.controller import Controller
from robot.controller.water.delta import WaterJoyChannel, WaterMoveDelta
from robot.controller.water.navigation import WaterApi, WaterNavigation


class WaterBaseController(Controller):
    """WATER navigation is a peer controller in a robot assembly."""

    KIND = "base"
    OPERATIONS = ("navigate_to_pose", "move_delta", "stop")
    OBSERVATIONS = ("map_pose", "maps", "current_map", "navigation_status", "move_delta_status")
    FRAMES = {"map_pose": "map", "current_map": "map"}

    def __init__(
        self,
        name: str,
        config: dict,
        *,
        navigation: WaterNavigation | None = None,
        move_delta: WaterMoveDelta | None = None,
    ):
        if not isinstance(config, dict) or set(config) - {"driver", "host", "port", "timeout_s", "move_delta"}:
            raise ValueError(f"controller {name!r} has invalid WATER config")
        if config.get("driver", "water") != "water":
            raise ValueError(f"controller {name!r} requires driver water")
        host = config.get("host")
        port = config.get("port")
        if not isinstance(host, str) or not host.strip() or type(port) is not int or not 0 < port < 65536:
            raise ValueError(f"controller {name!r} requires host and TCP port")
        timeout_s = config.get("timeout_s", 2.0)
        if type(timeout_s) not in (float, int) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError(f"controller {name!r} requires positive timeout_s")
        delta_config = config.get("move_delta")
        if delta_config is not None and not isinstance(delta_config, dict):
            raise ValueError(f"controller {name!r} move_delta config must be a mapping")
        self.name = name
        self.navigation = navigation or WaterNavigation(WaterApi(host, port, timeout_s=float(timeout_s)))
        self.move_delta = move_delta or WaterMoveDelta(
            self.navigation.state,
            WaterJoyChannel(host, port, connect_timeout_s=min(float(timeout_s), 1.0)),
            config=delta_config,
        )

    def connect(self) -> None:
        self.navigation.state()  # bounded vendor round trip; READY must not describe an unreachable chassis

    def read(self, observation: str) -> dict:
        if observation == "map_pose":
            return self.navigation.state()
        if observation == "maps":
            return self.navigation.maps()
        if observation == "current_map":
            return self.navigation.current_map()
        if observation == "navigation_status":
            return self.navigation.status()
        if observation == "move_delta_status":
            return self.move_delta.status()
        raise ValueError(f"unknown observation {observation!r}")

    def execute(self, operation: str, target: dict) -> dict:
        if operation == "stop":
            if target is not None:
                raise ValueError("stop requires a null target")
            self.stop()
            return {"state": "accepted"}
        if operation == "move_delta":
            if not isinstance(target, dict):
                raise ValueError("move_delta requires a delta mapping")
            if self.navigation.active():
                raise RuntimeError("navigation already active")
            return self.move_delta.start(target)
        if operation != "navigate_to_pose" or not isinstance(target, dict):
            raise ValueError("navigate_to_pose requires a goal mapping")
        if self.move_delta.active():
            raise RuntimeError("move_delta already active")
        return self.navigation.start(**target)

    def stop(self) -> None:
        self.move_delta.stop()
        if self.navigation.active():
            self.navigation.cancel(reason="safe_stop")

    def disconnect(self) -> None:
        try:
            self.stop()
        finally:
            self.move_delta.close()
