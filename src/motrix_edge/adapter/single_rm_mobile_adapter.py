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

"""Standalone RM arm and differential base adapter (HTTP + shared memory)."""

from motrix_edge.adapter.base import ActionSpace, AdapterCapability
from motrix_edge.adapter.base_twist import normalize_base_twist
from motrix_edge.adapter.http_shm_adapter import HttpShmAdapter

# ---- 单臂布局（各动作空间按臂等长展开）----
#   joint → 每臂 6 关节角（绝对目标）
#   gripper → 每臂 1 夹爪（归一化 [0, 1]）
# pose / pose_delta 在机器人端通过 MotrixSim 逆解为关节目标。
RM_ARM_NAMES = ("arm",)
RM_ACTION_DIM_PER_ARM = {
    ActionSpace.JOINT.value: 6,
    ActionSpace.POSE.value: 6,
    ActionSpace.POSE_DELTA.value: 6,
    ActionSpace.GRIPPER.value: 1,
}
RM_ACTION_DIM = {space: per_arm for space, per_arm in RM_ACTION_DIM_PER_ARM.items()}
# 未启用臂的填充值（单臂恒全启用；HOME 仅供基类 configure 兜底）。
# joint home 与包内默认 init_joint 镜像（竖直朝上）。
RM_HOME = {
    ActionSpace.JOINT.value: [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0],
    ActionSpace.GRIPPER.value: [1.0] * RM_ACTION_DIM[ActionSpace.GRIPPER.value],  # 1 = 张开
}
# 标准 RM65 URDF 与既有硬件软限位的交集；Console 优先采用 discovery 的生效值。
RM_JOINT_LIMITS = [
    [-3.106, 3.106],
    [-2.2689, 2.2689],
    [-2.356, 2.356],
    [-3.106, 3.106],
    [-2.23, 2.23],
    [-6.28, 6.28],
]


class SingleRmMobileAdapter(HttpShmAdapter):
    # ---- 身份（discover 解析传入；缺省回退类常量）----
    NAME = "single_rm_mobile"
    ADAPTER_TYPE = "single_rm_mobile"

    # ---- 能力 / 连接参数 ----
    ROBOT_MODEL_ID = "single-rm-mobile"
    ROBOT_MODEL_VERSION = "0.0.0"
    ACTION_DIM_PER_ARM = RM_ACTION_DIM_PER_ARM
    ACTION_SPACES = (
        ActionSpace.JOINT,
        ActionSpace.POSE,
        ActionSpace.POSE_DELTA,
        ActionSpace.GRIPPER,
    )
    ARM_NAMES = RM_ARM_NAMES
    POSE_DIM_PER_ARM = 6
    HAS_POSE_TARGET = True
    POSE_FRAME = "flange"
    HOME = RM_HOME
    JOINT_LIMITS = RM_JOINT_LIMITS
    DEFAULT_ENABLED_ARMS = RM_ARM_NAMES
    IMAGES: dict[str, tuple[int, int]] = {"cam_wrist": (640, 480)}
    DEPTH_CAMERAS: tuple[str, ...] = ("cam_wrist",)

    CAPABILITIES: dict[AdapterCapability, bool] = {
        AdapterCapability.CAPTURE: True,
        AdapterCapability.EXECUTE: True,
        AdapterCapability.STREAMING: True,
    }

    SDK_URL = "http://127.0.0.1:8090"
    SHM_NAME = "single_rm_mobile_obs"
    HTTP_TIMEOUT = 3.0

    @property
    def capabilities(self):
        caps = super().capabilities
        caps.executor_layouts = {
            f"arm/{arm}": {name: sum(dim for _, dim in segments) for name, segments in self.action_layouts().items()}
            for arm in self.enabled_arms
        }
        caps.executor_layouts["base"] = {"twist": 3}
        return caps

    def _normalize_executor_action(self, executor, layout, values, operation):
        if executor == "base":
            return {"executor": "base", "layout": "twist", "values": normalize_base_twist(layout, values)}
        return super()._normalize_executor_action(executor, layout, values, operation)
