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

"""Device-neutral robot base. Arm-specific runtime lives in :mod:`robot.arm_robot`."""

from robot.assembly import RobotAssembly


class BaseRobot(RobotAssembly):
    """Base class for robots assembled from controllers and sensors."""
