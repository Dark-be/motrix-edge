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
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject
# to the terms and conditions in the license file accompanying. You may not use this software
# except in compliance with the license file.

"""Startup layout variation for the pinned stocked-market scene."""

import math

import numpy as np

PRODUCT_COUNT = 50


def jitter_products(model, data, radius_m: float, seed: int) -> None:
    """Move each free product within a horizontal disk around its authored slot."""
    rng = np.random.default_rng(seed)
    for index in range(PRODUCT_COUNT):
        name = f"product_{index:02d}"
        body = model.get_body(name)
        nominal = np.asarray(model.get_link(name).get_pose(data)[:3], dtype=float)
        angle = rng.uniform(0, 2 * math.pi)
        radius = radius_m * math.sqrt(rng.uniform())
        offset = np.array([radius * math.cos(angle), radius * math.sin(angle), 0.0])
        body.floatingbase.set_translation(data, nominal + offset)
    model.forward_kinematic(data)
