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

"""单臂 Piper 的 Edge 薄 Adapter。

机器人由一个只读 Leader 和右侧 Follower 组成；Edge 只看见可执行的右臂。当前机器人端没有
发布或执行笛卡尔位姿，因此本类只声明 joint / gripper，避免继承双臂 Piper 的 Pose 能力。
"""

from motrix_edge.adapter.base import ActionSpace
from motrix_edge.adapter.dual_piper_adapter import DualPiperAdapter


class SinglePiperAdapter(DualPiperAdapter):
    NAME = "single_piper"
    ADAPTER_TYPE = "single_piper"
    ROBOT_MODEL_ID = "single-piper"

    ARM_NAMES = ("right",)
    DEFAULT_ENABLED_ARMS = ARM_NAMES
    ACTION_SPACES = (
        ActionSpace.JOINT,
        ActionSpace.JOINT_DELTA,
        ActionSpace.POSE,
        ActionSpace.POSE_DELTA,
        ActionSpace.GRIPPER,
    )
    HOME = {
        ActionSpace.JOINT.value: [0.0] * 6,
        ActionSpace.GRIPPER.value: [1.0],
    }
    POSE_DIM_PER_ARM = 6
    HAS_POSE_TARGET = True
    POSE_FRAME = "flange"

    IMAGES = {name: DualPiperAdapter.IMAGES[name] for name in ("cam_head", "cam_right_wrist")}
    DEPTH_CAMERAS = tuple(IMAGES)
    SHM_NAME = "single_piper_obs"
