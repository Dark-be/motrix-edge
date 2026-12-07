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

"""RealSense 彩色内参映射（纯值转换，不需要真相机）。"""

from types import SimpleNamespace

from robot.sensor.realsense_sensor import RealsenseSensor


def test_realsense_intrinsics_uses_ppx_ppy_for_principal_point():
    """pyrealsense2 的主点是 ``ppx`` / ``ppy``；读 ``cx`` / ``cy`` 会静默丢掉整套内参。"""
    payload = RealsenseSensor._intrinsics_payload(SimpleNamespace(fx=600.0, fy=601.0, ppx=320.0, ppy=240.0))

    assert payload == {"fx": 600.0, "fy": 601.0, "cx": 320.0, "cy": 240.0}
