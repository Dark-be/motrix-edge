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

"""Small robot assembly core; device semantics live in the components."""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass
from threading import RLock
from typing import Any


@dataclass(frozen=True)
class Operation:
    """An operation owned by one component, with a declared result lifecycle."""

    name: str
    task: bool = False
    cancellable: bool = False
    target_schema: dict[str, Any] | None = None

    def __post_init__(self) -> None:
        if not self.name:
            raise ValueError("operation name must be nonempty")
        if self.cancellable and not self.task:
            raise ValueError("only a task operation can be cancellable")


@dataclass(frozen=True)
class Observation:
    name: str
    frame_id: str | None = None
    value_schema: dict[str, Any] | None = None
    transport: str = "json"
    channels: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.name:
            raise ValueError("observation name must be nonempty")
        if self.transport not in {"json", "stream"}:
            raise ValueError("observation transport must be json or stream")
        if self.transport == "json" and self.channels:
            raise ValueError("only stream observations can declare channels")


class Component(ABC):
    """A controller or sensor. Implement only the advertised methods."""

    KIND = "component"
    REQUIRES_TICK = False
    OPERATIONS: tuple[Operation, ...] = ()
    OBSERVATIONS: tuple[Observation, ...] = ()

    def connect(self) -> None:
        """Acquire component resources."""

    def disconnect(self) -> None:
        """Release component resources."""

    def read(self, observation: str) -> Any:
        raise NotImplementedError(f"{type(self).__name__} has no observation {observation!r}")

    def read_stream(self, observation: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        raise NotImplementedError(f"{type(self).__name__} has no stream {observation!r}")

    def execute(self, operation: str, target: Any) -> Any:
        raise NotImplementedError(f"{type(self).__name__} has no operation {operation!r}")

    def cancel(self, task_id: str) -> Any:
        raise NotImplementedError(f"{type(self).__name__} has no cancellable tasks")

    def task_status(self, task_id: str) -> Any:
        raise NotImplementedError(f"{type(self).__name__} has no tasks")

    def stop(self) -> None:
        """Soft stop, if this component can move."""

    def tick(self, dt: float) -> None:
        """Advance an active short target; task based components can ignore ticks."""

    def manifest(self) -> dict[str, Any]:
        return {
            "kind": self.KIND,
            "operations": [
                {key: value for key, value in vars(spec).items() if value is not None} for spec in self.OPERATIONS
            ],
            "observations": [
                {
                    key: value
                    for key, value in vars(spec).items()
                    if value is not None and not (key == "transport" and value == "json") and value != ()
                }
                for spec in self.OBSERVATIONS
            ],
        }


class RobotAssembly:
    """Owns named components, their lifetime and command admission."""

    COMPOSITIONS: tuple[Operation, ...] = ()

    def __init__(self, name: str, *, recorder: Any = None):
        if not name or not name.strip():
            raise ValueError("robot name must be nonempty")
        self.name = name.strip()
        self.controllers: dict[str, Component] = {}
        self.sensors: dict[str, Component] = {}
        self.recorder = recorder
        self.ready = False
        self._motion_lock = RLock()
        self._controller_locks: dict[str, RLock] = {}
        self._sensor_locks: dict[str, RLock] = {}

    def add_controller(self, name: str, component: Component) -> None:
        self._add(name, component, self.controllers)

    def add_sensor(self, name: str, component: Component) -> None:
        if component.OPERATIONS:
            raise ValueError(f"sensor {name!r} cannot advertise write operations")
        self._add(name, component, self.sensors)

    def _add(self, name: str, component: Component, destination: dict[str, Component]) -> None:
        if self.ready:
            raise RuntimeError("cannot change a connected assembly")
        if not name or name != name.strip() or name in self.controllers or name in self.sensors:
            raise ValueError(f"invalid or duplicate component name {name!r}")
        if not isinstance(component, Component):
            raise TypeError(f"component {name!r} must implement Component")
        operation_names = [spec.name for spec in component.OPERATIONS]
        observation_names = [spec.name for spec in component.OBSERVATIONS]
        if len(operation_names) != len(set(operation_names)) or len(observation_names) != len(set(observation_names)):
            raise ValueError(f"component {name!r} has duplicate capability names")
        if operation_names and type(component).execute is Component.execute:
            raise TypeError(f"component {name!r} advertises operations without an execute implementation")
        if any(item.transport == "json" for item in component.OBSERVATIONS) and type(component).read is Component.read:
            raise TypeError(f"component {name!r} advertises observations without a read implementation")
        if (
            any(item.transport == "stream" for item in component.OBSERVATIONS)
            and type(component).read_stream is Component.read_stream
        ):
            raise TypeError(f"component {name!r} advertises streams without a read_stream implementation")
        if (
            any(spec.task and spec.cancellable for spec in component.OPERATIONS)
            and type(component).cancel is Component.cancel
        ):
            raise TypeError(f"component {name!r} advertises cancellable tasks without a cancel implementation")
        destination[name] = component
        if destination is self.controllers:
            self._controller_locks[name] = RLock()
        else:
            self._sensor_locks[name] = RLock()

    def _component(self, name: str) -> Component:
        try:
            return self.controllers[name] if name in self.controllers else self.sensors[name]
        except KeyError as exc:
            raise ValueError(f"unknown component {name!r}") from exc

    def manifest(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "components": {
                name: component.manifest() for name, component in {**self.controllers, **self.sensors}.items()
            },
            "compositions": [
                {key: value for key, value in vars(spec).items() if value is not None} for spec in self.COMPOSITIONS
            ],
            "recording": self.recorder is not None,
        }

    def execute_composition(self, operation: str, target: Any) -> Any:
        raise ValueError(f"unsupported robot composition {operation!r}")

    def connect(self) -> None:
        if self.ready:
            return
        connected: list[Component] = []
        try:
            for component in (*self.controllers.values(), *self.sensors.values()):
                try:
                    component.connect()
                except BaseException:
                    try:
                        component.disconnect()
                    except Exception:
                        pass  # preserve the failed connect as the primary error
                    raise
                connected.append(component)
        except BaseException:
            for component in reversed(connected):
                try:
                    component.disconnect()
                except Exception:
                    pass  # preserve the failed connect as the primary error
            raise
        self.ready = True

    def disconnect(self) -> None:
        if not self.ready:
            return
        try:
            if self.recorder is not None and getattr(self.recorder, "active", False):
                self.recorder.cancel()
            self.safe_stop()
        finally:
            self.ready = False
            first_error: Exception | None = None
            for component in reversed([*self.controllers.values(), *self.sensors.values()]):
                try:
                    component.disconnect()
                except Exception as exc:
                    if first_error is None:
                        first_error = exc
            if first_error is not None:
                raise first_error

    def execute(self, component: str, operation: str, target: Any) -> Any:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        if component == "robot":
            if operation not in {spec.name for spec in self.COMPOSITIONS}:
                raise ValueError(f"robot does not support {operation!r}")
            with self._motion_lock:
                return self.execute_composition(operation, target)
        controller = self.controllers.get(component)
        if controller is None:
            raise ValueError(f"unknown controller {component!r}")
        if operation not in {spec.name for spec in controller.OPERATIONS}:
            raise ValueError(f"controller {component!r} does not support {operation!r}")
        with self._controller_locks[component]:
            return controller.execute(operation, target)

    def observe(self, component: str, observation: str) -> Any:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        source = self._component(component)
        if observation not in {spec.name for spec in source.OBSERVATIONS}:
            raise ValueError(f"component {component!r} does not provide {observation!r}")
        lock = self._controller_locks.get(component) or self._sensor_locks[component]
        with lock:
            return source.read(observation)

    def observe_stream(self, component: str, observation: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        source = self._component(component)
        spec = next((item for item in source.OBSERVATIONS if item.name == observation), None)
        if spec is None or spec.transport != "stream" or channel not in spec.channels:
            raise ValueError(f"component {component!r} does not provide stream {observation!r}/{channel!r}")
        lock = self._controller_locks.get(component) or self._sensor_locks[component]
        with lock:
            return source.read_stream(observation, channel)

    def task_status(self, component: str, task_id: str) -> Any:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        controller = self.controllers.get(component)
        if controller is None or not any(spec.task for spec in controller.OPERATIONS):
            raise ValueError(f"controller {component!r} has no tasks")
        return controller.task_status(task_id)

    def cancel(self, component: str, task_id: str) -> Any:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        controller = self.controllers.get(component)
        if controller is None:
            raise ValueError(f"unknown controller {component!r}")
        if not any(spec.task and spec.cancellable for spec in controller.OPERATIONS):
            raise ValueError(f"controller {component!r} has no cancellable tasks")
        with self._controller_locks[component]:
            return controller.cancel(task_id)

    def safe_stop(self) -> None:
        with self._motion_lock:
            for name, controller in self.controllers.items():
                with self._controller_locks[name]:
                    controller.stop()

    def tick(self, dt: float) -> None:
        if not self.ready:
            raise RuntimeError("robot is not ready")
        if dt <= 0:
            raise ValueError("tick dt must be positive")
        with self._motion_lock:
            self.prepare_tick(dt)
        for name, controller in self.controllers.items():
            if not controller.REQUIRES_TICK:
                continue
            with self._controller_locks[name]:
                controller.tick(dt)

    def prepare_tick(self, dt: float) -> None:
        """Robot-specific cross-component work before each controller tick."""

    def recording_start(self, meta: dict[str, Any]) -> None:
        if self.recorder is None:
            raise RuntimeError("recording is not configured")
        self.recorder.start(meta)

    def recording_end(self) -> Any:
        if self.recorder is None:
            raise RuntimeError("recording is not configured")
        return self.recorder.end()

    def recording_cancel(self) -> None:
        if self.recorder is None:
            raise RuntimeError("recording is not configured")
        self.recorder.cancel()
