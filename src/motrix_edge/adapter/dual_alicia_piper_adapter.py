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

"""Alicia 主手 + Piper 从臂双臂机器人的 Edge 适配器。

连接与观测布局和 ``DualPiperAdapter`` 相同，但该机器人当前只实现关节与夹爪动作；使用
独立 adapter 类型，保留从臂 FK 位姿观测，同时避免错误声明 ``pose`` / ``pose_delta`` 下发能力。
"""

from motrix_edge.adapter.base import ActionSpace
from motrix_edge.adapter.dual_piper_adapter import DualPiperAdapter


class DualAliciaPiperAdapter(DualPiperAdapter):
    NAME = "dual_alicia_piper"
    ADAPTER_TYPE = "dual_alicia_piper"
    ACTION_SPACES = (ActionSpace.JOINT, ActionSpace.GRIPPER)
    HAS_POSE_TARGET = False
    POSE_FRAME = "flange"
    DEPTH_CAMERAS = ("cam_head",)
