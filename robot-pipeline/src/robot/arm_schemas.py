# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""Shared six-axis observation shapes; device behavior stays in each component."""

JOINT_SCHEMA = {"type": "array", "items": {"type": "number"}, "minItems": 6, "maxItems": 6}
GRIPPER_SCHEMA = {"type": "number", "minimum": 0, "maximum": 1}
POSE_SCHEMA = {"type": "array", "items": {"type": "number"}, "minItems": 6, "maxItems": 6}
