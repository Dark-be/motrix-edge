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

"""Dual Piper owns its leader to follower teleoperation composition."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from robot.assembly import Operation
from robot.base_robot import BaseRobot


class DualPiperAssemblyRobot(BaseRobot):
    COMPOSITIONS = (
        Operation(
            "teleop",
            target_schema={
                "type": "object",
                "properties": {"enabled": {"type": "boolean"}, "mode": {"enum": ["absolute", "delta"]}},
                "required": ["enabled"],
                "additionalProperties": False,
            },
        ),
    )

    def __init__(self, name: str, teleop: dict[str, Any]):
        super().__init__(name)
        if not isinstance(teleop, dict) or set(teleop) - {"pairs", "joint_offsets", "read_hz"}:
            raise ValueError("robot.teleop has invalid config")
        pairs = teleop.get("pairs")
        if not isinstance(pairs, dict) or len(pairs) != 2 or len(set(pairs.values())) != 2:
            raise ValueError("robot.teleop.pairs must map two distinct masters to two distinct followers")
        self.pairs = dict(pairs)
        raw_offsets = teleop.get("joint_offsets", {})
        if not isinstance(raw_offsets, dict) or set(raw_offsets) - set(pairs.values()):
            raise ValueError("robot.teleop.joint_offsets must address configured followers")
        self.offsets = {}
        for follower in pairs.values():
            values = np.asarray(raw_offsets.get(follower, [0.0] * 6), dtype=np.float64)
            if values.shape != (6,) or not np.all(np.isfinite(values)):
                raise ValueError(f"robot.teleop.joint_offsets[{follower!r}] must have six finite values")
            self.offsets[follower] = values
        read_hz = teleop.get("read_hz", 30)
        if type(read_hz) not in (int, float) or not math.isfinite(read_hz) or read_hz <= 0:
            raise ValueError("robot.teleop.read_hz must be positive and finite")
        self.read_hz = float(read_hz)
        self.teleop_enabled = False
        self.teleop_mode = "absolute"
        self._elapsed = 0.0
        self._anchors: dict[str, tuple[np.ndarray, np.ndarray]] = {}

    def validate_composition(self) -> None:
        for master, follower in self.pairs.items():
            leader = self.controllers.get(master)
            slave = self.controllers.get(follower)
            if leader is None or slave is None:
                raise ValueError(f"teleop pair {master!r} -> {follower!r} requires both controllers")
            if {"joint", "gripper"} - {item.name for item in leader.OBSERVATIONS}:
                raise ValueError(f"teleop master {master!r} requires joint and gripper observations")
            if {"joint_target", "gripper_target"} - {item.name for item in slave.OPERATIONS}:
                raise ValueError(f"teleop follower {follower!r} requires joint and gripper operations")

    def execute_composition(self, operation: str, target: Any) -> dict[str, Any]:
        if operation != "teleop" or not isinstance(target, dict) or set(target) - {"enabled", "mode"}:
            raise ValueError("teleop requires enabled and optional mode")
        enabled = target.get("enabled")
        mode = target.get("mode", "absolute")
        if type(enabled) is not bool or mode not in {"absolute", "delta"}:
            raise ValueError("teleop requires boolean enabled and absolute or delta mode")
        self.teleop_enabled = enabled
        self.teleop_mode = mode
        self._anchors.clear()
        self._elapsed = 1.0 / self.read_hz
        return {"state": "accepted", "enabled": enabled, "mode": mode}

    def execute(self, component: str, operation: str, target: Any) -> Any:
        with self._motion_lock:
            if self.teleop_enabled and component in self.pairs.values():
                raise RuntimeError(f"teleop owns controller {component!r}")
            return super().execute(component, operation, target)

    def prepare_tick(self, dt: float) -> None:
        if not self.teleop_enabled:
            return
        self._elapsed += dt
        period = 1.0 / self.read_hz
        if self._elapsed < period:
            return
        self._elapsed %= period
        samples = []
        for master, follower in self.pairs.items():
            leader_joint = np.asarray(self.observe(master, "joint"), dtype=np.float64)
            leader_gripper = self.observe(master, "gripper")
            follower_joint = np.asarray(self.observe(follower, "joint"), dtype=np.float64)
            if leader_joint.shape != (6,) or follower_joint.shape != (6,):
                raise ValueError("teleop joint readings must have six values")
            samples.append((master, follower, leader_joint, leader_gripper, follower_joint))
        for master, follower, leader_joint, leader_gripper, follower_joint in samples:
            if self.teleop_mode == "delta":
                leader_ref, follower_ref = self._anchors.setdefault(
                    master, (leader_joint.copy(), follower_joint.copy())
                )
                target = follower_ref + leader_joint - leader_ref
            else:
                target = leader_joint + self.offsets[follower]
            with self._controller_locks[follower]:
                self.controllers[follower].execute("joint_target", target)
                self.controllers[follower].execute("gripper_target", leader_gripper)

    def safe_stop(self) -> None:
        with self._motion_lock:
            self.teleop_enabled = False
            self._anchors.clear()
            super().safe_stop()
