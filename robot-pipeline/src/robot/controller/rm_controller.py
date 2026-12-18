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

"""RM65 arm controller: TCP JSON motion commands and UDP measured joint state."""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

from robot.kinematics.ik import IK_CONFIG_KEYS, solve_ik
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.transforms import pose6_to_pose7, pose7_to_pose6, pose7_to_transform

from .controller import Controller
from .rm_protocol import RmArmChannel, RmUdpMonitor, build_gripper_position, build_movej_canfd


class RmController(Controller):
    KIND = "arm"
    REQUIRES_TICK = True
    OPERATIONS = ("joint_target", "joint_delta", "gripper_target", "pose_target", "pose_delta")
    OBSERVATIONS = ("joint", "gripper", "pose", "control")
    FRAMES = {"pose": "arm_base"}

    def __init__(self, name: str, config: dict[str, Any], *, arm=None, udp=None, kinematics=None):
        super().__init__(name)
        if not isinstance(config, dict) or set(config) - {"driver", "host", "port", "udp_port", "control"}:
            raise ValueError(f"controller {name!r} has invalid RM config")
        if config.get("driver", "rm65") != "rm65":
            raise ValueError(f"controller {name!r} requires driver rm65")
        host, port, udp_port = config.get("host"), config.get("port"), config.get("udp_port")
        if not isinstance(host, str) or not host.strip() or type(port) is not int or not 0 < port < 65536:
            raise ValueError(f"controller {name!r} requires RM TCP host and port")
        if type(udp_port) is not int or not 0 < udp_port < 65536:
            raise ValueError(f"controller {name!r} requires local UDP port")
        control = config.get("control", {})
        if not isinstance(control, dict) or set(control) - {
            "max_joint_speed_rad_s",
            "init_joint",
            "joint_limits_rad",
            "ik",
        }:
            raise ValueError(f"controller {name!r} has invalid control config")
        speed = control.get("max_joint_speed_rad_s")
        if type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0:
            raise ValueError(f"controller {name!r} requires positive max_joint_speed_rad_s")
        self.max_joint_speed_rad_s = float(speed)
        self.init_joint = self._vector(control["init_joint"], "init_joint") if "init_joint" in control else None
        self.ik_config = control.get("ik", {})
        if not isinstance(self.ik_config, dict) or set(self.ik_config) - IK_CONFIG_KEYS:
            raise ValueError(f"controller {name!r} has invalid IK config")
        self.kinematics = kinematics or Rm65Kinematics(control.get("joint_limits_rad"))
        if self.init_joint is not None and not self.kinematics.within_limits(self.init_joint):
            raise ValueError(f"controller {name!r} init_joint exceeds configured limits")
        self._arm_state_at = 0.0
        self.arm = arm or RmArmChannel(host, port, name=f"{name}.tcp", on_state=self._on_arm_state)
        self.udp = udp or RmUdpMonitor(udp_port, name=f"{name}.udp")
        self._target_joint: np.ndarray | None = None
        self._commanded_joint: np.ndarray | None = None
        self._target_gripper: float | None = None
        self._gripper_position = 1

    @staticmethod
    def _vector(value: Any, label: str) -> np.ndarray:
        vector = np.asarray(value, dtype=np.float64)
        if vector.shape != (6,) or not np.all(np.isfinite(vector)):
            raise ValueError(f"{label} requires six finite values")
        return vector.copy()

    def connect(self) -> None:
        self.arm.connect()
        self.udp.start()
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            if self.arm.healthy and time.monotonic() - self._arm_state_at < 3.0 and self._joint_snapshot() is not None:
                return
            time.sleep(0.1)
        raise RuntimeError(f"{self.name}: RM TCP heartbeat or UDP joint stream unavailable")

    def disconnect(self) -> None:
        self.stop()
        try:
            self.arm.close()
        finally:
            self.udp.stop()

    def _joint_snapshot(self) -> np.ndarray | None:
        snapshot = self.udp.snapshot()
        if snapshot["joint_rad"] is None or snapshot["age"] is None or snapshot["age"] > 0.5:
            return None
        return snapshot["joint_rad"].copy()

    def _on_arm_state(self, state: dict) -> None:
        self._arm_state_at = time.monotonic()

    def read(self, observation: str) -> Any:
        if observation == "joint":
            joint = self._joint_snapshot()
            if joint is None:
                raise RuntimeError(f"{self.name}: UDP joint state unavailable")
            return joint
        if observation == "gripper":
            return (self._gripper_position - 1) / 999.0
        if observation == "pose":
            return pose7_to_pose6(self.kinematics.pose(self.read("joint")))
        if observation == "control":
            return {
                "max_joint_speed_rad_s": self.max_joint_speed_rad_s,
                "joint_limits_rad": self.kinematics.joint_limits.tolist(),
                "gripper_source": "last_command",
            }
        raise ValueError(f"unknown observation {observation!r}")

    def flange_transform(self, joint: np.ndarray | None = None) -> np.ndarray:
        """Current Link6 flange pose in arm_base as a 4×4 homogeneous transform."""
        q = self.read("joint") if joint is None else self._vector(joint, "joint")
        return pose7_to_transform(self.kinematics.pose(q))

    def execute(self, operation: str, target: Any) -> dict[str, str]:
        if operation == "gripper_target":
            if type(target) not in (int, float) or not math.isfinite(target) or not 0 <= target <= 1:
                raise ValueError("gripper target must be within [0, 1]")
            self._target_gripper = float(target)
            return {"state": "accepted"}
        if operation == "joint_target":
            joint = self._vector(target, "joint_target")
        elif operation == "joint_delta":
            start = self._target_joint if self._target_joint is not None else self.read("joint")
            joint = start + self._vector(target, "joint_delta")
        elif operation in {"pose_target", "pose_delta"}:
            pose = self._vector(target, operation)
            seed = self._target_joint if self._target_joint is not None else self.read("joint")
            if operation == "pose_delta":
                pose += pose7_to_pose6(self.kinematics.pose(seed))
                pose[3:] = (pose[3:] + np.pi) % (2 * np.pi) - np.pi
            result = solve_ik(self.kinematics, pose6_to_pose7(pose), seed, **self.ik_config)
            if not result.ok or result.q is None:
                raise ValueError(f"RM IK failed: {result.describe()}")
            joint = self._vector(result.q, "IK result")
        else:
            raise ValueError(f"unknown operation {operation!r}")
        if not self.kinematics.within_limits(joint):
            raise ValueError("RM joint target exceeds configured limits")
        self._target_joint = joint
        return {"state": "accepted"}

    def tick(self, dt: float) -> None:
        if self._target_joint is not None:
            current = self._commanded_joint if self._commanded_joint is not None else self.read("joint")
            candidate = current + np.clip(
                self._target_joint - current,
                -self.max_joint_speed_rad_s * dt,
                self.max_joint_speed_rad_s * dt,
            )
            self.arm.send_json(build_movej_canfd(candidate))
            self._commanded_joint = candidate
        if self._target_gripper is not None:
            frame = build_gripper_position(self._target_gripper)
            if frame["position"] != self._gripper_position:
                self.arm.send_json(frame)
                self._gripper_position = frame["position"]
            self._target_gripper = None

    def stop(self) -> None:
        self._target_joint = None
        self._target_gripper = None
        self._commanded_joint = None

    def reset(self) -> bool:
        if self.init_joint is None:
            return False
        self.stop()
        self.execute("joint_target", self.init_joint)
        return True
