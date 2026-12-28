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

"""Shared MotrixSim backend for six-axis serial arms."""

import hashlib
import threading
from pathlib import Path

import numpy as np


class MotrixKinematics:
    """线程隔离的六轴串联臂 MotrixSim FK/IK 后端。"""

    DOF = 6

    def __init__(self, model_path: Path, end_link: str, joint_limits: np.ndarray):
        limits = np.asarray(joint_limits, dtype=np.float64)
        if limits.shape != (self.DOF, 2):
            raise ValueError(f"joint limits must have shape ({self.DOF}, 2), got {limits.shape}")
        if not np.all(np.isfinite(limits)):
            raise ValueError("joint limits must contain finite values")
        if np.any(limits[:, 0] > limits[:, 1]):
            raise ValueError("joint limits must satisfy min <= max")
        self.joint_limits = limits.copy()
        self.joint_limits.setflags(write=False)
        self._model_path = model_path
        self.model_sha256 = hashlib.sha256(model_path.read_bytes()).hexdigest()
        self._end_link = end_link
        self._model = None
        self._chain_value = None
        self._load_lock = threading.Lock()
        self._thread_state = threading.local()

    @property
    def _chain(self):
        with self._load_lock:
            if self._chain_value is None:
                try:
                    import motrixsim
                    from motrixsim import ik
                except ImportError as exc:
                    raise RuntimeError("FK/IK requires robot-pipeline[kinematics]") from exc
                model = motrixsim.load_model(str(self._model_path))
                chain = ik.IkChain(model, end_link=self._end_link)
                if chain.num_dof_pos != self.DOF:
                    raise RuntimeError(f"MJCF must expose {self.DOF} DoF, got {chain.num_dof_pos}")
                self._model = model
                self._chain_value = chain
        return self._chain_value

    def _data(self):
        self._chain  # Initialize the model before allocating per-thread state.
        import motrixsim

        data = getattr(self._thread_state, "data", None)
        if data is None:
            data = motrixsim.SceneData(self._model)
            self._thread_state.data = data
        return data

    def _set_state(self, q: np.ndarray):
        values = np.asarray(q, dtype=np.float64).reshape(-1)
        if values.shape != (self.DOF,):
            raise ValueError(f"joint vector must have {self.DOF} entries, got {values.shape[0]}")
        if not np.all(np.isfinite(values)):
            raise ValueError("joint vector must contain finite values")
        data = self._data()
        data.set_dof_pos(values, self._model)
        self._model.forward_kinematic(data)
        return data

    def pose(self, q: np.ndarray) -> np.ndarray:
        """MotrixSim 原生 Pose7：``[x, y, z, qx, qy, qz, qw]``。"""
        return np.asarray(self._chain.get_end_effector_pose(self._set_state(q)), dtype=np.float64)

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """MotrixSim 原生雅可比：前三行为角速度，后三行为线速度。"""
        return np.asarray(self._chain.get_end_effector_jac(self._set_state(q)), dtype=np.float64)

    def solve_dls(
        self,
        target_pose: np.ndarray,
        seed: np.ndarray,
        *,
        max_iters: int,
        step_size: float,
        tolerance: float,
        damping: float,
    ) -> np.ndarray:
        data = self._set_state(seed)
        from motrixsim import ik

        solver = ik.DlsSolver(
            max_iter=max_iters,
            step_size=step_size,
            tolerance=tolerance,
            damping=damping,
            adaptive_damping=False,
        )
        return np.asarray(solver.solve(self._chain, data, target_pose), dtype=np.float64).reshape(-1)

    def clip_joints(self, q: np.ndarray) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=np.float64), self.joint_limits[:, 0], self.joint_limits[:, 1])

    def within_limits(self, q: np.ndarray, tol: float = 1e-9) -> bool:
        q = np.asarray(q, dtype=np.float64)
        return bool(np.all(q >= self.joint_limits[:, 0] - tol) and np.all(q <= self.joint_limits[:, 1] + tol))
