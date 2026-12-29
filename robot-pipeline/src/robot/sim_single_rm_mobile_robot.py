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

"""Single RM mobile assembly with a shared MotrixSim world."""

from __future__ import annotations

from contextlib import contextmanager
from threading import Condition

import numpy as np

from robot.composition.map_tracking import MapTargetTracker, MapTrackingSensor
from robot.controller.sim_base_controller import SimBaseController
from robot.controller.sim_lift_controller import SimLiftController
from robot.controller.sim_rm_controller import SimRmController
from robot.kinematics.transforms import pose7_to_transform
from robot.sensor.sim_camera_sensor import SimCameraSensor
from robot.simulation.world import SimulationWorld, positive
from robot.single_rm_mobile_robot import SingleRmMobileRobot


class _SceneResetGate:
    """Keep API calls outside the brief disconnect/reconnect interval."""

    def __init__(self):
        self._condition = Condition()
        self._readers = 0
        self._waiting_reset = 0
        self._resetting = False

    @contextmanager
    def access(self):
        with self._condition:
            while self._resetting or self._waiting_reset:
                self._condition.wait()
            self._readers += 1
        try:
            yield
        finally:
            with self._condition:
                self._readers -= 1
                if self._readers == 0:
                    self._condition.notify_all()

    @contextmanager
    def reset(self):
        with self._condition:
            self._waiting_reset += 1
            try:
                while self._resetting or self._readers:
                    self._condition.wait()
                self._resetting = True
            finally:
                self._waiting_reset -= 1
        try:
            yield
        finally:
            with self._condition:
                self._resetting = False
                self._condition.notify_all()


class SimSingleRmMobileRobot(SingleRmMobileRobot):
    OPERATIONS = (*SingleRmMobileRobot.OPERATIONS, "reset_scene")

    def __init__(self, config, *, collector=None, control_hz=100.0):
        positive(control_hz, "control_hz")
        if config.get("map_tracking"):
            raise ValueError("simulation derives the moving arm mount from its model; omit map_tracking")
        self._scene_gate = _SceneResetGate()
        self.world = SimulationWorld(config.get("simulation", {}))
        super().__init__(config, collector=collector, control_hz=control_hz)
        self.controllers["lift"] = SimLiftController("lift", config["controllers"]["lift"], world=self.world)
        # The arm mount moves with the lift. Read its actual transform every control tick.
        self._map_tracker = MapTargetTracker(
            read_map_pose=self._read_map_pose,
            set_arm_target=self._set_arm_target,
            base_arm_transform=self._read_mount_transform,
            poll_hz=None,
            clock=lambda: self.world.time,
        )
        self.sensors["map_tracking"] = MapTrackingSensor("map_tracking", self._map_tracker)

    def _assemble_devices(self, config):
        if set(config["controllers"]) != {"arm", "base", "lift"}:
            raise ValueError("sim single RM requires arm, base and lift controllers")
        return (
            SimRmController("arm", config["controllers"]["arm"], world=self.world),
            SimBaseController("base", config["controllers"]["base"], world=self.world),
            {
                name: SimCameraSensor(name, settings, world=self.world)
                for name, settings in config.get("sensors", {}).items()
            },
        )

    def _read_mount_transform(self):
        with self.world.lock:
            pose = self.controllers["base"].read("map_pose")["pose"]
            theta = pose["theta"]
            c, s = np.cos(theta), np.sin(theta)
            base = np.array([[c, -s, 0, pose["x"]], [s, c, 0, pose["y"]], [0, 0, 1, 0], [0, 0, 0, 1]])
            return np.linalg.inv(base) @ pose7_to_transform(self.world.link_pose("arm_base"))

    def connect(self):
        if self.ready:
            return
        try:
            self.world.open()
            super().connect()
            if self.world.viewer:
                self.world.start_renderer()
        except Exception:
            self.disconnect()
            raise

    def disconnect(self):
        try:
            super().disconnect()
        finally:
            self.world.close()

    def execute(self, component, operation, target):
        gate = (
            self._scene_gate.reset()
            if (component, operation) == ("robot", "reset_scene")
            else self._scene_gate.access()
        )
        with gate:
            return super().execute(component, operation, target)

    def observe(self, component, observation):
        with self._scene_gate.access():
            return super().observe(component, observation)

    def observe_stream(self, component, observation, channel):
        with self._scene_gate.access():
            return super().observe_stream(component, observation, channel)

    def execute_robot(self, operation, target):
        if operation != "reset_scene":
            return super().execute_robot(operation, target)
        if target is not None and (not isinstance(target, dict) or set(target) != {"seed"}):
            raise ValueError("reset_scene target must be null or contain only seed")
        seed = target["seed"] if target is not None else None
        if seed is not None and (type(seed) is not int or not 0 <= seed < 2**64):
            raise ValueError("reset_scene seed must be a nonnegative 64-bit integer")
        self.disconnect()
        if seed is not None:
            self.world.open(scene_seed=seed)
        self.connect()
        return {
            "state": "succeeded",
            "scene_seed": self.world.scene_seed,
            "base_pose": self.controllers["base"].read("map_pose")["pose"],
        }

    def prepare_tick(self, dt):
        self._map_tracker.refresh_pose()
        super().prepare_tick(dt)

    def tick(self, dt):
        positive(dt, "control dt")
        if dt > 1:
            raise ValueError("control dt must not exceed one second")
        with self._motion_lock:
            super().tick(dt)
            self.world.advance(dt)
