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

"""Standard RM65 model, independent of the hardware transport."""

import sysconfig
from pathlib import Path

import numpy as np

from .motrix import MotrixKinematics

_RELATIVE_PATH = Path("assets/robots/rm65/mjcf/arm/rm65.xml")
_SOURCE_PATH = Path(__file__).resolve().parents[3] / _RELATIVE_PATH
_INSTALLED_PATH = Path(sysconfig.get_path("data")) / "share/robot-pipeline" / _RELATIVE_PATH
RM65_MODEL_PATH = _SOURCE_PATH if _SOURCE_PATH.is_file() else _INSTALLED_PATH

# Distance from the joint 4/5 wrist center to the Link6 flange along the tool +z axis.
RM65_WRIST_TO_FLANGE_M = 0.144

# Intersection of the standard URDF bounds and existing conservative hardware limits.
RM65_JOINT_LIMITS = np.array(
    [
        [-3.106, 3.106],
        [-2.2689, 2.2689],
        [-2.356, 2.356],
        [-3.106, 3.106],
        [-2.23, 2.23],
        [-6.28, 6.28],
    ]
)
RM65_JOINT_LIMITS.setflags(write=False)


class Rm65Kinematics(MotrixKinematics):
    def __init__(self, joint_limits=None):
        limits = RM65_JOINT_LIMITS if joint_limits is None else np.asarray(joint_limits, dtype=np.float64)
        if limits.shape != (6, 2) or not np.all(np.isfinite(limits)):
            raise ValueError("RM65 limits must be finite (6, 2)")
        if np.any(limits[:, 0] < RM65_JOINT_LIMITS[:, 0]) or np.any(limits[:, 1] > RM65_JOINT_LIMITS[:, 1]):
            raise ValueError("RM65 configured limits may only narrow model/hardware limits")
        super().__init__(RM65_MODEL_PATH, "Link6", limits)
