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

执行和观测能力继承 ``DualPiperAdapter``；保留独立类型作为现有部署入口。
"""

from motrix_edge.adapter.dual_piper_adapter import DualPiperAdapter


class DualAliciaPiperAdapter(DualPiperAdapter):
    NAME = "dual_alicia_piper"
    ADAPTER_TYPE = "dual_alicia_piper"
