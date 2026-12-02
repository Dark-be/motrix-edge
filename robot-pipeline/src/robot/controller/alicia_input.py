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

"""Continuous joint input for an Alicia master; no hardware SDK imports."""

import math
import time

import numpy as np


class AliciaJointInput:
    def __init__(self):
        self.rejects = 0
        self.reset()

    def reset(self):
        self.previous = None
        self.unwrapped = None
        self.last_valid = time.monotonic()

    def update(self, raw):
        raw = np.asarray(raw, dtype=float)
        if raw.shape != (6,) or not np.all(np.isfinite(raw)):
            raise RuntimeError("Alicia master requires six finite joint values")
        if self.previous is None:
            result = raw.copy()
        else:
            delta = (raw - self.previous + np.pi) % (2 * np.pi) - np.pi
            if np.max(np.abs(delta)) > math.radians(30):
                self.rejects += 1
                if time.monotonic() - self.last_valid > 0.3:
                    raise RuntimeError("Alicia master has no valid motion sample for 0.3s")
                return None
            result = self.unwrapped + delta
        self.previous = raw.copy()
        self.unwrapped = result
        self.last_valid = time.monotonic()
        return result.copy()
