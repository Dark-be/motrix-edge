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

"""Piper 六轴 MotrixSim 运动学后端。

FK、雅可比和 IK 都来自同一份由 AgileX 官方 URDF 转换的 MJCF；生产代码不再维护或使用简化 DH。
"""

from __future__ import annotations

import sysconfig
from pathlib import Path

import numpy as np

from .motrix import MotrixKinematics
from .transforms import make_transform

_MODEL_RELATIVE_PATH = Path("assets/robots/piper/mjcf/arm/piper.xml")
_SOURCE_MODEL_PATH = Path(__file__).resolve().parents[3] / _MODEL_RELATIVE_PATH
_INSTALLED_MODEL_PATH = Path(sysconfig.get_path("data")) / "share" / "robot-pipeline" / _MODEL_RELATIVE_PATH
PIPER_MODEL_PATH = _SOURCE_MODEL_PATH if _SOURCE_MODEL_PATH.is_file() else _INSTALLED_MODEL_PATH

# 真机限位取 SDK 的 Piper 弧度 preset。MJCF 的 J6 ±170° 是机械范围，但 SDK 当前只接受 ±120°。
PIPER_SDK_LIMITS: np.ndarray = np.array(
    [
        [-2.617994, 2.617994],
        [0.0, 3.141593],
        [-2.967060, 0.0],
        [-1.745330, 1.745330],
        [-1.221730, 1.221730],
        [-2.094396, 2.094396],
    ],
    dtype=np.float64,
)
JOINT_LIMIT_MARGIN = 0.001


def _shrink_limits(limits: np.ndarray, margin: float) -> np.ndarray:
    lo = np.where(limits[:, 0] == 0.0, limits[:, 0], limits[:, 0] + margin)
    hi = np.where(limits[:, 1] == 0.0, limits[:, 1], limits[:, 1] - margin)
    return np.column_stack([lo, hi])


PIPER_SDK_LIMITS.setflags(write=False)
PIPER_JOINT_LIMITS: np.ndarray = _shrink_limits(PIPER_SDK_LIMITS, JOINT_LIMIT_MARGIN)
PIPER_JOINT_LIMITS.setflags(write=False)


class PiperKinematics(MotrixKinematics):
    """线程安全的 MotrixSim Piper FK/IK 适配器，保持现有控制器接口。"""

    DOF = 6

    def __init__(self, joint_limits: np.ndarray | None = None):
        limits = PIPER_JOINT_LIMITS if joint_limits is None else np.asarray(joint_limits, dtype=np.float64)
        super().__init__(PIPER_MODEL_PATH, "link6", limits)

    def prefix_transforms(self, q: np.ndarray) -> list[np.ndarray]:
        """``[I, T_base_link1, ..., T_base_link6]``（4×4，全部由 MJCF 正解生成）。

        重力回归器按「连杆 k 的坐标系 = 第 k+1 个变换」取位姿，与 :meth:`jacobian` 同一帧约定。
        """
        data = self._set_state(q)
        poses = np.asarray(self._model.get_link_poses(data), dtype=np.float64)
        rotations = np.asarray(self._model.get_link_rotation_mats(data), dtype=np.float64)
        if poses.shape != (self.DOF, 7) or rotations.shape != (self.DOF, 3, 3):
            raise RuntimeError(
                f"Piper MJCF link transforms have unexpected shapes: poses={poses.shape}, rotations={rotations.shape}"
            )
        return [np.eye(4, dtype=np.float64)] + [
            make_transform(rotations[index], poses[index, :3]) for index in range(self.DOF)
        ]
