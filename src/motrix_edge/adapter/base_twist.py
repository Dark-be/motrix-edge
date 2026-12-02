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

"""Differential-base action validation shared by adapters and robot processes."""

import numpy as np


def normalize_base_twist(layout, values, *, max_linear=0.5, max_angular=1.0) -> list[float]:
    if layout != "twist":
        raise ValueError("base requires layout=twist")
    vector = np.asarray(values, dtype=np.float64)
    if vector.shape != (3,) or not np.all(np.isfinite(vector)):
        raise ValueError("base twist must be three finite values [vx, vy, wz]")
    vx, vy, wz = vector.tolist()
    if vy != 0:
        raise ValueError("differential base does not support lateral velocity vy")
    if abs(vx) > max_linear or abs(wz) > max_angular:
        raise ValueError("base twist exceeds configured velocity limits")
    return [vx, vy, wz]
