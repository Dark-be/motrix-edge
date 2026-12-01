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

"""Internal recording-only event keys; not part of the online observation contract."""

import numpy as np

KEY_JOINT_VELOCITY = "observations/joint_velocity"
KEY_TORQUE = "observations/torque"
KEY_TAU_FF = "observations/tau_ff"
MOTOR_TELEMETRY_KEYS = (KEY_JOINT_VELOCITY, KEY_TORQUE, KEY_TAU_FF)
RECORDING_ONLY_KEYS = frozenset(MOTOR_TELEMETRY_KEYS)


def recording_real_array(value) -> np.ndarray:
    """Preserve type/missing-value checks before NumPy promotes mixed sequences.

    Accept numeric scalars, NumPy arrays and list/tuple containers only.
    Shape and finiteness remain the caller's responsibility. An unmasked numeric
    array is valid; masked samples must never expose their hidden backing values.
    """
    if not isinstance(value, (int, float, np.integer, np.floating, np.ndarray, list, tuple)):
        raise ValueError("motor telemetry must contain real values in supported containers")
    if np.ma.is_masked(value):
        raise ValueError("motor telemetry must contain real values without masked samples")
    if isinstance(value, (list, tuple)):
        for item in value:
            recording_real_array(item)
    values = np.asarray(value)
    if values.dtype.kind not in "iuf":
        raise ValueError("motor telemetry must contain real values")
    return values
