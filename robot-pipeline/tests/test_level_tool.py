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

"""Prepare height and level orientation independently of the remaining base approach."""

import math

import numpy as np
import pytest
from robot.calibration.frames import load_frames
from robot.controller.rm_controller import RmController
from robot.kinematics.rm65 import RM65_JOINT_LIMITS
from robot.kinematics.transforms import quat_xyzw_to_matrix
from test_rm_tracking import RM_CONFIG, ArmChannel, JointStream


def _calibration():
    return load_frames("src/config/calibration/single_rm_mobile_frames.json").flange_camera("cam_wrist")


def _controller(joint, channel):
    # The deployed mobile arm narrows J2 below the model's default limit.
    limits = RM65_JOINT_LIMITS.copy()
    limits[1, 0] = -1.6581
    config = {**RM_CONFIG, "control": {**RM_CONFIG["control"], "joint_limits_rad": limits.tolist()}}
    controller = RmController("arm", config, arm=channel, udp=JointStream(np.array(joint)))
    controller.set_tool_camera_calibration(_calibration(), gravity_down_arm=np.array([-1.0, 0.0, 0.0]))
    return controller


@pytest.mark.parametrize(
    "joint",
    [
        [0, -1.5, 0.5, 0, 1, 0],
        [-0.010629, -1.472761, 0.617847, -0.020909, 1.132405, -0.021345],
        [0.039165, -1.463825, 0.682214, -0.101805, 1.218013, -0.011013],
        [-0.087354, -1.401639, 0.657378, 0.164026, 1.177975, -0.084701],
        [-0.013526, -1.449199, 0.607113, 0.027384, 1.123468, -0.051505],
    ],
)
def test_prepare_lowers_and_levels_from_observation_and_recorded_tracking(joint):
    channel = ArmChannel()
    controller = _controller(joint, channel)
    controller.execute("track_target", [0.19, 0, 1.5])
    before = controller.grip_center(np.array(joint))[0]
    plan = controller.plan_level_tool([0.19, 0, 1.5])
    candidate = np.array(plan["joint"])
    center = controller.grip_center(candidate)[0]
    axis = quat_xyzw_to_matrix(controller._tcp_pose7(candidate)[3:])[:, 2]
    assert center[0] == pytest.approx(0.19, abs=0.005)
    assert center[0] < before[0] - 0.05
    assert abs(axis[0]) <= math.sin(math.radians(15))
    assert controller.kinematics.within_limits(candidate)
    assert np.max(np.abs(candidate - joint)) <= 1.2
    assert plan["estimated_base_forward_m"] > 0.2
    assert plan["planned_grip_center"] == pytest.approx(center)
    assert controller.read("tracking")["enabled"]
    assert channel.sent == []


def test_preparation_does_not_move_or_cancel_tracking_on_unreachable_height():
    channel = ArmChannel()
    controller = _controller([0, -1.5, 0.5, 0, 1, 0], channel)
    controller.execute("track_target", [0.19, 0, 1.5])
    with pytest.raises(ValueError, match="no reachable level tool posture"):
        controller.plan_level_tool([3, 0, 1.5])
    assert controller.read("tracking")["enabled"]
    assert channel.sent == []


def test_prepared_height_is_independent_of_remaining_base_distance():
    controller = _controller([0, -1.5, 0.5, 0, 1, 0], ArmChannel())
    near = controller.plan_level_tool([0.19, 0, 1.2])
    far = controller.plan_level_tool([0.19, 0, 2.0])
    assert near["joint"] == pytest.approx(far["joint"])
    assert far["estimated_base_forward_m"] - near["estimated_base_forward_m"] == pytest.approx(0.8)


def test_preparation_can_refine_height_from_prepared_posture():
    controller = _controller([0, -1.5, 0.5, 0, 1, 0], ArmChannel())
    first = controller.plan_level_tool([0.19, 0, 1.5])
    prepared = _controller(first["joint"], ArmChannel())
    correction = prepared.plan_level_tool([0.20, 0, 1.2])
    center = prepared.grip_center(np.array(correction["joint"]))[0]
    assert center[0] == pytest.approx(0.20, abs=0.005)
    assert np.max(np.abs(np.array(correction["joint"]) - first["joint"])) < 0.2
