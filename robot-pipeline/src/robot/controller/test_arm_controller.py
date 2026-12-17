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

"""Deterministic offline arm with rate-limited targets and linear FK/IK."""

from typing import Any

import numpy as np

from robot.kinematics import IkResult, normalize_ik_config, normalize_ik_seeds

from .controller import Controller


class TestArmController(Controller):
    KIND = "arm"
    REQUIRES_TICK = True
    OPERATIONS = ("joint_target", "joint_delta", "gripper_target", "pose_target", "pose_delta")
    OBSERVATIONS = ("joint", "gripper", "pose")
    FRAMES = {"pose": "arm_base"}
    # 「手搓 FK」：6 关节 → 6 维末端位姿的固定可逆线性映射（对角：x←j1 y←j2 z←j3，
    # rx←j4 ry←j5 rz←j6；平移 0.2 m/rad）。保证位姿与关节严格一致（关节动则 EEF 跟着动）。
    POSE_MAP = np.diag([0.2, 0.2, 0.2, 1.0, 1.0, 1.0])
    JOINT_MIN = 0.0  # 关节值域（与随机游走边界一致）
    JOINT_MAX = 2.0

    def __init__(self, name="test_arm", config: dict[str, Any] | None = None):
        super().__init__(name)
        if config is not None and config.get("driver", "virtual") != "virtual":
            raise ValueError(f"controller {name!r} requires driver virtual")
        control = (config or {}).get("control", {})
        self.max_joint_speed_rad_s = float(control.get("max_joint_speed_rad_s", 1.0))
        if self.max_joint_speed_rad_s <= 0:
            raise ValueError("max_joint_speed_rad_s must be positive")
        self.joint = np.zeros(6, dtype=np.float64)
        self.init_joint = None
        if "init_joint" in control:
            joint = np.asarray(control["init_joint"], dtype=np.float64)
            if (
                joint.shape != (6,)
                or not np.all(np.isfinite(joint))
                or np.any((joint < self.JOINT_MIN) | (joint > self.JOINT_MAX))
            ):
                raise ValueError("init_joint must contain six joints within virtual arm limits")
            self.init_joint = joint.copy()
        self.gripper = 0.0
        self._target_joint: np.ndarray | None = None

    # ---- 虚拟运动学（**静态**，与 PiperController 同形：上层只拿「位姿 ↔ 关节」的结果）--------
    @staticmethod
    def joint_to_pose(q: np.ndarray) -> np.ndarray:
        """正解：关节 → 末端位姿（线性的 ``POSE_MAP @ q``）。"""
        values = np.asarray(q, dtype=np.float64).reshape(-1)
        if values.shape != (6,) or not np.all(np.isfinite(values)):
            raise ValueError("joint vector must contain exactly six finite values")
        return TestArmController.POSE_MAP @ values

    @staticmethod
    def pose_to_joint(
        pose,
        seed=None,
        fallback_seeds=(),
        *,
        pos_tol=1e-4,
        rot_tol=1e-3,
        max_iters=200,
        damping=1e-2,
        step_size=0.5,
    ) -> IkResult:
        """位姿 → 关节（线性可逆；任何关节越界都失败，容差不能掩盖不可达目标）。"""
        try:
            values = np.asarray(pose, dtype=np.float64).reshape(-1)
        except (TypeError, ValueError, OverflowError):
            return IkResult(False, None, float("inf"), float("inf"), 0, "bad_input")
        if values.shape != (6,) or not np.all(np.isfinite(values)):
            return IkResult(False, None, float("inf"), float("inf"), 0, "bad_input")
        config = normalize_ik_config(pos_tol, rot_tol, max_iters, damping, step_size)
        if config is None:
            return IkResult(False, None, float("inf"), float("inf"), 0, "bad_config")
        start = np.zeros(6) if seed is None else seed
        if normalize_ik_seeds(start, fallback_seeds, 6) is None:
            return IkResult(False, None, float("inf"), float("inf"), 0, "bad_seed")
        pos_tol, rot_tol, _, _, _ = config
        joints = np.diag(1.0 / np.diag(TestArmController.POSE_MAP)) @ values
        clipped = np.clip(joints, TestArmController.JOINT_MIN, TestArmController.JOINT_MAX)
        achieved = TestArmController.joint_to_pose(clipped)
        pos_err = float(np.linalg.norm(values[:3] - achieved[:3]))
        rot_err = float(np.linalg.norm(values[3:] - achieved[3:]))
        if not np.array_equal(clipped, joints):
            return IkResult(False, None, pos_err, rot_err, 1, "joint_limit")
        if pos_err <= pos_tol and rot_err <= rot_tol:
            return IkResult(True, joints, pos_err, rot_err, 1, "", 0.0)
        return IkResult(False, None, pos_err, rot_err, 1, "stalled")

    def connect(self):
        pass

    def disconnect(self):
        self.stop()

    def read(self, observation: str) -> Any:
        if observation == "joint":
            return self.joint.copy()
        if observation == "gripper":
            return self.gripper
        if observation == "pose":
            return self.joint_to_pose(self.joint).tolist()
        raise ValueError(f"unknown observation {observation!r}")

    def execute(self, operation: str, target: Any) -> dict[str, str]:
        if operation not in self.OPERATIONS:
            raise ValueError(f"unknown operation {operation!r}")
        if operation == "gripper_target":
            value = float(target)
            if not np.isfinite(value) or not 0 <= value <= 1:
                raise ValueError("gripper target must be within [0, 1]")
            self.gripper = value
            return {"state": "accepted"}
        values = np.asarray(target, dtype=np.float64)
        if values.shape != (6,) or not np.all(np.isfinite(values)):
            raise ValueError("target must contain six finite values")
        if operation == "joint_delta":
            values = (self._target_joint if self._target_joint is not None else self.joint) + values
        elif operation in {"pose_target", "pose_delta"}:
            pose = values
            if operation == "pose_delta":
                pose = self.joint_to_pose(self._target_joint if self._target_joint is not None else self.joint) + values
            result = self.pose_to_joint(pose)
            if not result.ok:
                raise ValueError(f"IK failed: {result.describe()}")
            values = result.q
        self._target_joint = np.clip(values, self.JOINT_MIN, self.JOINT_MAX)
        return {"state": "accepted"}

    def tick(self, dt: float) -> None:
        if self._target_joint is None:
            return
        step = self.max_joint_speed_rad_s * dt
        self.joint += np.clip(self._target_joint - self.joint, -step, step)
        if np.array_equal(self.joint, self._target_joint):
            self._target_joint = None

    def stop(self) -> None:
        self._target_joint = None

    def reset(self) -> bool:
        if self.init_joint is None:
            return False
        self.stop()
        self.execute("joint_target", self.init_joint)
        return True
