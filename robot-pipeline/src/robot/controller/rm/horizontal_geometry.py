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

"""Horizontal approach geometry shared by RM tracking and grasp planners."""

import numpy as np


def horizontal_direction(displacement: np.ndarray, gravity_down: np.ndarray, *, minimum_m: float = 0.02):
    """Return unit direction and horizontal length, or no direction near the gravity axis."""
    horizontal = displacement - gravity_down * float(np.dot(displacement, gravity_down))
    length = float(np.linalg.norm(horizontal))
    if length < minimum_m:
        return None, length
    return horizontal / length, length
