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

"""A robot owns named controllers and sensors; subclasses own cross-device behavior."""

from __future__ import annotations

from collections import defaultdict
from threading import RLock
from typing import Any

from robot.controller.controller import Controller
from robot.sensor.sensor import Sensor


class BaseRobot:
    OPERATIONS: tuple[str, ...] = ()

    def __init__(
        self,
        name: str,
        controllers: dict[str, Controller] | None = None,
        sensors: dict[str, Sensor] | None = None,
    ):
        self.name = name
        self.controllers = controllers or {}
        self.sensors = sensors or {}
        if set(self.controllers) & set(self.sensors):
            raise ValueError("controller and sensor names must be distinct")
        if any(not isinstance(device, Controller) for device in self.controllers.values()):
            raise TypeError("controllers must contain Controller instances")
        if any(not isinstance(device, Sensor) for device in self.sensors.values()):
            raise TypeError("sensors must contain Sensor instances")
        self.capture = None
        self.ready = False
        self._motion_lock = RLock()
        self._controller_locks = defaultdict(RLock)
        self._sensor_locks = defaultdict(RLock)

    def manifest(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "components": {
                **{name: controller.manifest() for name, controller in self.controllers.items()},
                **{name: sensor.manifest() for name, sensor in self.sensors.items()},
            },
            "compositions": [{"name": name} for name in self.OPERATIONS],
            "capture": self.capture is not None,
        }

    def connect(self) -> None:
        if self.ready:
            return
        connected = []
        try:
            for device in (*self.controllers.values(), *self.sensors.values()):
                try:
                    device.connect()
                except Exception:
                    device.disconnect()
                    raise
                connected.append(device)
        except Exception:
            for device in reversed(connected):
                device.disconnect()
            raise
        self.ready = True

    def disconnect(self) -> None:
        if not self.ready:
            return
        try:
            if self.capture is not None:
                self.capture.cancel()
            self.safe_stop()
        finally:
            self.ready = False
            error = None
            for device in reversed([*self.controllers.values(), *self.sensors.values()]):
                try:
                    device.disconnect()
                except Exception as exc:
                    error = error or exc
            if error is not None:
                raise error

    def execute_robot(self, operation: str, target: Any) -> Any:
        raise ValueError(f"unknown robot operation {operation!r}")

    def execute(self, component: str, operation: str, target: Any) -> Any:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        if component == "robot":
            if operation not in self.OPERATIONS:
                raise ValueError(f"unsupported robot operation {operation!r}")
            with self._motion_lock:
                return self.execute_robot(operation, target)
        controller = self.controllers.get(component)
        if controller is None or operation not in controller.OPERATIONS:
            raise ValueError(f"unsupported operation {component}.{operation}")
        with self._controller_locks[component]:
            return controller.execute(operation, target)

    def execute_many(self, commands: list[dict[str, Any]]) -> dict[str, Any]:
        if not commands:
            raise ValueError("commands must be nonempty")
        for command in commands:
            if set(command) != {"component", "operation", "target"}:
                raise ValueError("each command needs component, operation and target")
            component, operation = command["component"], command["operation"]
            allowed = (
                self.OPERATIONS if component == "robot" else getattr(self.controllers.get(component), "OPERATIONS", ())
            )
            if operation not in allowed:
                raise ValueError(f"unsupported operation {component}.{operation}")
        results = []
        for index, command in enumerate(commands):
            try:
                result = self.execute(command["component"], command["operation"], command["target"])
            except Exception as exc:
                return {
                    "state": "partial",
                    "results": results,
                    "failed": {
                        "index": index,
                        "component": command["component"],
                        "operation": command["operation"],
                        "error": str(exc),
                    },
                }
            results.append(
                {"index": index, "component": command["component"], "operation": command["operation"], "result": result}
            )
        return {"state": "accepted", "results": results}

    def _source(self, component: str) -> tuple[Controller | Sensor, RLock]:
        if component in self.controllers:
            return self.controllers[component], self._controller_locks[component]
        if component in self.sensors:
            return self.sensors[component], self._sensor_locks[component]
        raise ValueError(f"unknown device {component!r}")

    def observe(self, component: str, observation: str) -> Any:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        source, lock = self._source(component)
        if observation not in source.OBSERVATIONS and observation not in source.STREAMS:
            raise ValueError(f"unsupported observation {component}.{observation}")
        with lock:
            return source.read(observation)

    def observe_stream(self, component: str, observation: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        source, lock = self._source(component)
        if channel not in source.STREAMS.get(observation, ()):
            raise ValueError(f"unsupported stream {component}.{observation}/{channel}")
        with lock:
            return source.read_stream(observation, channel)

    def safe_stop(self) -> None:
        with self._motion_lock:
            for name, controller in self.controllers.items():
                with self._controller_locks[name]:
                    controller.stop()

    def reset(self) -> dict[str, Any]:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        submitted = []
        with self._motion_lock:
            for name, controller in self.controllers.items():
                with self._controller_locks[name]:
                    if controller.reset():
                        submitted.append(name)
        return {"state": "accepted", "components": submitted}

    def tick(self, dt: float) -> None:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        with self._motion_lock:
            self.prepare_tick(dt)
        for name, controller in self.controllers.items():
            if controller.REQUIRES_TICK:
                with self._controller_locks[name]:
                    controller.tick(dt)

    def prepare_tick(self, dt: float) -> None:
        pass
