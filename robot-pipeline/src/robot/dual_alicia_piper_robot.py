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

"""Alicia 串口主手 + Piper 双执行臂；执行、运动学与相机复用 DualPiperRobot。"""

from robot.controller.alicia_teach_controller import AliciaTeachController
from robot.dual_piper_robot import DualPiperRobot


class DualAliciaPiperRobot(DualPiperRobot):
    NAME = "dual_alicia_piper"
    ADAPTER_TYPE = "dual_alicia_piper"
    PORT_KINDS = {"left_master": "serial", "right_master": "serial", "left": "can", "right": "can"}
    # 从臂笛卡尔指令与主手跟随是不同能力；不能把 Alicia 关节送进 Piper FK。
    TELEOP_FOLLOW_SPACES = (DualPiperRobot.TELEOP_FOLLOW_JOINT,)
    MASTER_JOINT_OFFSET = (0.0,) * 6  # SDK 已标定，不能叠加 Piper 主手装配补偿

    def _create_masters(self):
        return {name: AliciaTeachController(name) for name in ("left_master", "right_master")}

    def _connect_masters(self):
        for name in ("left_master", "right_master"):
            self.controllers[name].connect(port=self.ports[name])
