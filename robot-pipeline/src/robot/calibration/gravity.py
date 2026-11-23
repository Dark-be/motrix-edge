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

"""重力模型标定：位形规划、持续判稳、样本统计、拟合与原子落盘。"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from robot.dynamics.gravity import (
    N_PARAMS,
    PI_PER_LINK,
    GravityModel,
    default_kinematics,
    gravity_regressor,
    write_strict_json,
)

DEFAULT_SETTLE = {"vel": 0.02, "dq": 0.002, "dtau": 0.05, "ticks": 10}
DEFAULT_WINDOW = 15


def within_limits(q, limits) -> bool:
    """判断关节向量是否落在逐关节软限位内；``None`` 表示不检查。"""
    if limits is None:
        return True
    values = np.asarray(q, dtype=np.float64).reshape(-1)
    table = np.asarray(limits, dtype=np.float64)
    if table.shape != (values.size, 2) or not np.all(np.isfinite(table)):
        return False
    return bool(np.all(np.isfinite(values)) and np.all(values >= table[:, 0]) and np.all(values <= table[:, 1]))


def plan_waypoints(q_home, *, span=0.3, limits=None, combined=0, seed=0):
    """生成逐关节正反位形和可选的确定性多关节组合位形。"""
    home = np.asarray(q_home, dtype=np.float64).reshape(-1).copy()
    points: list[tuple[str, np.ndarray]] = []
    dropped: list[str] = []

    def add(label: str, q: np.ndarray) -> None:
        if within_limits(q, limits):
            points.append((label, q))
        else:
            dropped.append(label)

    for joint in range(home.size):
        for sign in (+1, -1):
            q = home.copy()
            q[joint] += sign * span
            add(f"j{joint + 1}{'+' if sign > 0 else '-'}", q)
    rng = np.random.default_rng(seed)
    for index in range(max(0, int(combined))):
        add(f"combo{index + 1}", home + rng.uniform(-span / 2.0, span / 2.0, size=home.size))
    return points, dropped


class SettleDetector:
    """连续若干拍满足阈值才稳定；稳定后受扰会立即重新变为不稳定。"""

    def __init__(self, params=None):
        merged = {**DEFAULT_SETTLE, **(params or {})}
        self.vel = float(merged["vel"])
        self.dq = float(merged["dq"])
        self.dtau = float(merged["dtau"])
        self.ticks = int(merged["ticks"])
        if not all(np.isfinite(value) and value > 0 for value in (self.vel, self.dq, self.dtau)):
            raise ValueError("settle thresholds must be finite and positive")
        if self.ticks <= 0:
            raise ValueError("settle ticks must be positive")
        self.reset()

    def reset(self) -> None:
        self._streak = 0
        self._prev: tuple[np.ndarray, np.ndarray] | None = None
        self.stable = False

    def update(self, q, vel, tau) -> bool:
        """输入一拍状态；非有限值、维度变化或扰动均会打断稳定状态。"""
        position = np.asarray(q, dtype=np.float64).reshape(-1)
        velocity = np.asarray(vel, dtype=np.float64).reshape(-1)
        torque = np.asarray(tau, dtype=np.float64).reshape(-1)
        valid = position.size > 0 and position.shape == velocity.shape == torque.shape
        valid = bool(
            valid and np.all(np.isfinite(position)) and np.all(np.isfinite(velocity)) and np.all(np.isfinite(torque))
        )
        if not valid:
            self._streak = 0
            self._prev = None
            self.stable = False
            return False
        if self._prev is not None and position.shape != self._prev[0].shape:
            self.reset()
            return False
        quiet = float(np.max(np.abs(velocity))) < self.vel
        if self._prev is not None:
            quiet = quiet and float(np.max(np.abs(position - self._prev[0]))) < self.dq
            quiet = quiet and float(np.max(np.abs(torque - self._prev[1]))) < self.dtau
        self._streak = self._streak + 1 if quiet else 0
        self._prev = (position.copy(), torque.copy())
        self.stable = self._streak >= self.ticks
        return self.stable


def window_stats(records) -> dict:
    """计算有限、同维稳态窗口的关节和力矩统计。"""
    if not records:
        raise ValueError("window_stats requires at least one record")
    q = np.stack([_as_vector(item["q"]) for item in records])
    vel = np.stack([_as_vector(item["vel"]) for item in records])
    tau = np.stack([_as_vector(item["tau"]) for item in records])
    if q.shape != vel.shape or q.shape != tau.shape or not all(np.all(np.isfinite(value)) for value in (q, vel, tau)):
        raise ValueError("window records must contain finite q/vel/tau vectors with matching dimensions")
    return {
        "q": q.mean(axis=0),
        "tau": tau.mean(axis=0),
        "tau_std": tau.std(axis=0),
        "vel_absmax": float(np.max(np.abs(vel))),
        "n": int(q.shape[0]),
    }


@dataclass(frozen=True)
class GravityFit:
    model: GravityModel
    n_samples: int
    n_equations: int
    n_params: int
    rank: int
    cond: float
    ridge: float
    residual_rms: float
    residual_max: float
    residual_rms_per_joint: np.ndarray

    @property
    def underdetermined(self) -> bool:
        return self.n_equations < self.n_params or self.rank < self.n_params

    def report(self) -> str:
        ill_conditioned = "（可辨识子空间病态）" if self.cond > 1e6 else ""
        lines = [
            f"样本 {self.n_samples} 条 / 方程 {self.n_equations} 个 / 参数 {self.n_params} 个",
            f"秩 {self.rank} / {self.n_params} / 可辨识子空间条件数 {self.cond:.3g}{ill_conditioned}",
            f"残差 RMS {self.residual_rms:.4f} N·m / 最大 {self.residual_max:.4f} N·m",
            "逐关节 RMS " + np.array2string(self.residual_rms_per_joint, precision=4, suppress_small=True),
        ]
        if self.underdetermined:
            lines.append("⚠️ 参数解不唯一：重力模型存在结构性不可辨识组合；不能仅凭秩小于参数数判定需要补采")
        return "\n".join(lines)


def fit_gravity(samples, *, kinematics=None, ridge=0.0) -> GravityFit:
    """由实测 ``q/tau`` 样本拟合重力参数，并返回秩、条件数与残差。"""
    pairs = [(_as_vector(item["q"]), _as_vector(item["tau"])) for item in samples]
    if not pairs:
        raise ValueError("fit_gravity requires at least one sample")
    if not np.isfinite(ridge) or ridge < 0:
        raise ValueError("ridge must be a finite non-negative value")
    kinematics = default_kinematics() if kinematics is None else kinematics
    regressors = np.stack([gravity_regressor(q, kinematics) for q, _ in pairs])
    torques = np.stack([tau for _, tau in pairs])
    matrix = regressors.reshape(-1, N_PARAMS)
    target = torques.reshape(-1)
    if ridge > 0:
        params = np.linalg.solve(matrix.T @ matrix + float(ridge) * np.eye(N_PARAMS), matrix.T @ target)
    else:
        params = np.linalg.lstsq(matrix, target, rcond=None)[0]
    residual = (matrix @ params - target).reshape(torques.shape)
    singular = np.linalg.svd(matrix, compute_uv=False)
    rank = int(np.linalg.matrix_rank(matrix))
    cond = float(singular[0] / singular[rank - 1]) if rank else float("inf")
    return GravityFit(
        model=GravityModel(params.reshape(kinematics.DOF, PI_PER_LINK), kinematics=kinematics),
        n_samples=len(pairs),
        n_equations=int(matrix.shape[0]),
        n_params=N_PARAMS,
        rank=rank,
        cond=cond,
        ridge=float(ridge),
        residual_rms=float(np.sqrt(np.mean(residual**2))),
        residual_max=float(np.max(np.abs(residual))),
        residual_rms_per_joint=np.sqrt(np.mean(residual**2, axis=0)),
    )


def save_samples(path, payload) -> Path:
    """以严格 JSON 原子更新样本文件，进程中断不会破坏上一版。"""
    return write_strict_json(path, payload)


def load_samples(path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _as_vector(value) -> np.ndarray:
    return np.asarray(value, dtype=np.float64).reshape(-1)
