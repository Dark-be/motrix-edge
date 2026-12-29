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

"""Local base/gripper handoff geometry for the side-mounted RM."""

import math

import numpy as np
import pytest
from robot.composition.tool_alignment import base_tool_delta, target_center_from_surface

MOUNT = np.array([[0.0, 0.0, 1.0, 0.1], [0.0, -1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.6], [0.0, 0.0, 0.0, 1.0]])


def test_neck_surface_is_shifted_to_axis_along_the_tool():
    point = target_center_from_surface({"point": [0.47, 0, 0.58], "surface_offset_m": 0.011}, [0, 0, 1])
    assert point == pytest.approx([0.47, 0, 0.591])
    assert target_center_from_surface({"point": [0.47, 0, 0.591]}, [0, 0, 1]) == pytest.approx(point)


def test_base_alignment_moves_forward_with_fixed_arm():
    result = base_tool_delta([0.3, 0, 0.7], [0.3, 0, 0.5], [0, 0, 1], MOUNT)
    assert result["state"] == "move"
    assert result["delta"]["forward_m"] == pytest.approx(0.2)
    assert result["delta"]["left_m"] == pytest.approx(0)
    assert result["delta"]["turn_rad"] == pytest.approx(0)


def test_base_alignment_requires_coarse_stance_for_lateral_aim():
    result = base_tool_delta([0.3, -0.04, 0.7], [0.3, 0, 0.5], [0, 0, 1], MOUNT)
    assert result["state"] == "reposition_required"
    assert result["reason"] == "lateral_route_required"


def test_small_lateral_error_uses_only_straight_motion():
    axis = [0, -math.sin(0.18), math.cos(0.18)]
    result = base_tool_delta([0.3, -0.015, 0.58], [0.3, 0, 0.5], axis, MOUNT)
    assert result["state"] == "move"
    assert result["delta"] == pytest.approx({"forward_m": 0.08, "left_m": 0, "turn_rad": 0}, abs=1e-3)


def test_extended_arm_handoff_rejects_long_forward_move():
    result = base_tool_delta([0.3, 0, 0.8], [0.3, 0, 0.5], [0, 0, 1], MOUNT)
    assert result["state"] == "reposition_required"
    assert result["reason"] == "base_stance_required"


def test_recorded_short_gap_moves_straight_and_then_satisfies_closure():
    center = np.array([0.199985268, 0.039962626, 0.932380872])
    point = np.array([0.208296384, 0.051871270, 0.973685872])
    axis = np.array([-0.207970488, 0.067020771, 0.975836304])
    result = base_tool_delta(point, center, axis, MOUNT)
    assert result["state"] == "move"
    assert result["delta"]["turn_rad"] == 0
    assert result["delta"]["left_m"] == 0
    moved_center = center + np.array([0, 0, result["delta"]["forward_m"]])
    assert np.linalg.norm(point - moved_center) < 0.03


def test_combined_height_and_lateral_residual_cannot_report_ready():
    result = base_tool_delta([0.312, -0.012, 0.5], [0.3, 0, 0.5], [0, 0, 1], MOUNT)
    assert result["state"] == "reposition_required"


def test_height_error_is_not_hidden_in_base_motion():
    result = base_tool_delta([0.34, 0, 0.7], [0.3, 0, 0.5], [0, 0, 1], MOUNT)
    assert result == {"state": "reposition_required", "reason": "height_mismatch"}


def test_large_sideways_route_returns_reposition_instead_of_turning_into_shelf():
    result = base_tool_delta([0.3, -0.2, 0.5], [0.3, 0, 0.5], [0, 0, 1], MOUNT)
    assert result["state"] == "reposition_required"
