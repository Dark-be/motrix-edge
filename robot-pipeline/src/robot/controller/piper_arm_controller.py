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

"""One Piper arm: connection, motion limits, IK and observations share one owner."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from robot.controller.controller import Controller
from robot.controller.piper_mit_profiles import resolve_mit_profiles


class PiperArmController(Controller):
    KIND = "arm"
    REQUIRES_TICK = True
    OBSERVATIONS = ("joint", "gripper", "pose", "control", "motor_telemetry")
    FRAMES = {"pose": "arm_base"}
    OPERATIONS = ("joint_target", "joint_delta", "gripper_target", "pose_target", "pose_delta")

    def __init__(self, name: str, config: dict[str, Any], *, driver: Any = None):
        if not isinstance(config, dict):
            raise ValueError(f"controller {name!r} config must be a mapping")
        unknown = set(config) - {"driver", "port", "role", "firmware", "control"}
        if unknown:
            raise ValueError(f"controller {name!r} has unknown keys {sorted(unknown)}")
        self.name = name
        self.port = config.get("port")
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError(f"controller {name!r} requires a nonempty port")
        self.role = config.get("role", "follower")
        self.firmware = config.get("firmware", "v188")
        if self.role not in {"leader", "follower", "observer"}:
            raise ValueError(f"controller {name!r} has invalid role {self.role!r}")
        control = config.get("control", {})
        if not isinstance(control, dict) or set(control) - {"mode", "max_joint_speed_rad_s", "mit", "gravity", "ik"}:
            raise ValueError(f"controller {name!r} has invalid control config")
        self.mode = control.get("mode", "mit")
        if self.mode not in {"mit", "joint"}:
            raise ValueError(f"controller {name!r} has invalid mode {self.mode!r}")
        speed = control.get("max_joint_speed_rad_s")
        if isinstance(speed, bool) or not isinstance(speed, (float, int)) or not math.isfinite(speed) or speed <= 0:
            raise ValueError(f"controller {name!r} requires positive finite max_joint_speed_rad_s")
        self.max_joint_speed_rad_s = float(speed)
        self.mit_profile = resolve_mit_profiles({"mit": control.get("mit", {})}, (name,))[name]
        self.gravity = control.get("gravity")
        self.ik_config = control.get("ik", {})
        if not isinstance(self.ik_config, dict):
            raise ValueError(f"controller {name!r} control.ik must be a mapping")
        if self.role != "follower":
            self.OPERATIONS = ()
        self.driver = driver
        self._target_joint: np.ndarray | None = None
        self._commanded_joint: np.ndarray | None = None
        self._target_gripper: float | None = None
        self._commanded_gripper: float | None = None

    @staticmethod
    def _vector(value: Any, length: int, label: str) -> np.ndarray:
        vector = np.asarray(value, dtype=np.float64)
        if vector.shape != (length,) or not np.all(np.isfinite(vector)):
            raise ValueError(f"{label} must contain exactly {length} finite values")
        return vector.copy()

    def connect(self) -> None:
        if self.driver is None:
            from robot.controller.piper_controller import PiperController

            self.driver = PiperController(self.name)
        self.driver.connect(
            port=self.port,
            role=self.role,
            firmware=self.firmware,
            ctrl_mode=self.mode,
            mit_profile=self.mit_profile,
            gravity=self.gravity,
        )

    def disconnect(self) -> None:
        self._target_joint = None
        self._commanded_joint = None
        self._commanded_gripper = None
        self.driver.disconnect()

    def capture_sample(self) -> tuple[np.ndarray, np.ndarray]:
        """Return measured state and last successfully submitted command for recording."""
        joint = self.read("joint")
        gripper = self.read("gripper")
        state = np.append(joint, gripper)
        command = np.append(
            self._commanded_joint if self._commanded_joint is not None else joint,
            self._commanded_gripper if self._commanded_gripper is not None else gripper,
        )
        return state, command

    def read(self, observation: str) -> Any:
        if observation == "joint":
            return self._vector(self.driver.get_joint(), 6, "joint observation")
        if observation == "gripper":
            value = float(self.driver.get_gripper())
            if not math.isfinite(value):
                raise ValueError("gripper observation must be finite")
            return value
        if observation == "pose":
            return self._vector(self.driver.joint_to_pose(self.read("joint")), 6, "pose observation")
        if observation == "control":
            return self.driver.control_detail
        if observation == "motor_telemetry":
            snapshot = self.driver.get_motor_telemetry_snapshot()
            if snapshot is None:
                return None
            tau_ff = self.driver.last_tau_ff if self.driver.tau_ff_valid else None
            return {
                "position": snapshot.q.tolist(),
                "velocity": snapshot.vel.tolist(),
                "torque": snapshot.tau.tolist(),
                "tau_ff": None if tau_ff is None else tau_ff.tolist(),
            }
        raise ValueError(f"unknown observation {observation!r}")

    def execute(self, operation: str, target: Any) -> dict[str, str]:
        if operation == "joint_target":
            self._target_joint = self._vector(target, 6, "joint target")
        elif operation == "joint_delta":
            current = self._target_joint if self._target_joint is not None else self.read("joint")
            self._target_joint = current + self._vector(target, 6, "joint delta")
        elif operation in {"pose_target", "pose_delta"}:
            pose = self._vector(target, 6, "pose target")
            seed = self._commanded_joint if self._commanded_joint is not None else self.read("joint")
            if operation == "pose_delta":
                base_joint = self._target_joint if self._target_joint is not None else seed
                pose += self._vector(self.driver.joint_to_pose(base_joint), 6, "target pose")
                pose[3:] = (pose[3:] + np.pi) % (2 * np.pi) - np.pi
                seed = base_joint
            result = self.driver.pose_to_joint(pose, seed=seed, **self.ik_config)
            if not result.ok or result.q is None:
                raise ValueError(f"IK failed: {result.describe()}")
            self._target_joint = self._vector(result.q, 6, "IK result")
        elif operation == "gripper_target":
            if isinstance(target, bool) or not isinstance(target, (int, float)) or not math.isfinite(target):
                raise ValueError("gripper target must be finite")
            if not 0 <= target <= 1:
                raise ValueError("gripper target must be within [0, 1]")
            self._target_gripper = float(target)
        else:
            raise ValueError(f"unknown operation {operation!r}")
        return {"state": "accepted"}

    def tick(self, dt: float) -> None:
        if self._target_joint is not None:
            current = self._commanded_joint if self._commanded_joint is not None else self.read("joint")
            max_step = self.max_joint_speed_rad_s * dt
            candidate = current + np.clip(self._target_joint - current, -max_step, max_step)
            applied = self.driver.set_joint(candidate)
            self._commanded_joint = self._vector(applied, 6, "applied joint")
            if np.array_equal(self._commanded_joint, self._target_joint):
                self._target_joint = None
        if self._target_gripper is not None:
            self.driver.set_gripper(self._target_gripper)
            self._commanded_gripper = self._target_gripper
            self._target_gripper = None

    def stop(self) -> None:
        self._target_joint = None
        self._target_gripper = None
