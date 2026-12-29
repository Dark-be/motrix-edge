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

"""Offline checks for RM65 arm-base orientation tracking."""

import math

import numpy as np
import pytest
from robot import build_robot
from robot.controller.rm.tracking import (
    TRACK_CONVERGED_RAD,
    roll_free_rpy,
    tracking_metrics,
    tracking_step,
    wrist_center,
)
from robot.controller.rm_controller import RmController
from robot.kinematics.rm65 import RM65_WRIST_TO_FLANGE_M, Rm65Kinematics
from robot.kinematics.transforms import (
    quat_xyzw_conjugate,
    quat_xyzw_multiply,
    quat_xyzw_to_matrix,
    quat_xyzw_to_rotvec,
    rpy_to_matrix,
    rpy_to_quat_xyzw,
)

RM_CONFIG = {
    "driver": "rm65",
    "host": "192.0.2.10",
    "port": 8080,
    "udp_port": 8089,
    "tcp_offset_m": [0.0, 0.0, 0.20],
    "control": {"max_joint_speed_rad_s": 1.0},
}
INITIAL_JOINT = np.array([0.0, -1.5708, 0.0, 0.0, 0.0, 0.0])
TARGET = np.array([1.0, 0.0, 0.6])


class ArmChannel:
    healthy = True

    def __init__(self):
        self.sent = []

    def send_json(self, packet):
        self.sent.append(packet)


class JointStream:
    def __init__(self, joint):
        self.joint = np.asarray(joint, dtype=np.float64)

    def snapshot(self):
        return {"joint_rad": self.joint.copy(), "age": 0.01}


@pytest.mark.parametrize(
    "direction",
    [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -1.0],
        [1.0, 1.0, -1.0],
        [-2.0, 0.5, 0.1],
    ],
)
def test_roll_free_rpy_aims_tool_axis(direction):
    rpy, yaw = roll_free_rpy(np.asarray(direction, dtype=np.float64))
    unit = np.asarray(direction, dtype=np.float64)
    unit /= np.linalg.norm(unit)
    rotation = rpy_to_matrix(rpy)
    assert rpy[0] == 0.0
    assert np.allclose(rotation[:, 2], unit, atol=1e-9)
    assert abs(float(rotation[2, 1])) < 1e-9
    assert yaw == rpy[2]


def test_roll_free_rpy_keeps_yaw_near_pole_and_rejects_bad_direction():
    rpy, yaw = roll_free_rpy(np.array([1e-4, 0.0, 1.0]), previous_yaw=0.7)
    assert yaw == 0.7
    assert rpy[2] == 0.7
    downward, _ = roll_free_rpy(np.array([1.0, 0.0, -0.2]))
    assert downward[1] > math.pi / 2
    with pytest.raises(ValueError, match="non-zero"):
        roll_free_rpy(np.zeros(3))
    with pytest.raises(ValueError, match="three finite"):
        roll_free_rpy(np.array([1.0, 2.0]))


def test_quaternion_error_helpers():
    quaternion = rpy_to_quat_xyzw(np.array([0.1, -0.2, 0.3]))
    identity = quat_xyzw_multiply(quaternion, quat_xyzw_conjugate(quaternion))
    assert np.allclose(identity, [0.0, 0.0, 0.0, 1.0], atol=1e-9)
    rotated = quat_xyzw_to_rotvec(rpy_to_quat_xyzw(np.array([0.0, 0.0, math.pi / 2])))
    assert np.allclose(rotated, [0.0, 0.0, math.pi / 2], atol=1e-9)
    negated = quat_xyzw_to_rotvec(-rpy_to_quat_xyzw(np.array([0.0, 0.0, math.pi / 2])))
    assert np.allclose(negated, [0.0, 0.0, math.pi / 2], atol=1e-9)


def test_wrist_center_matches_rm65_geometry():
    center = wrist_center(Rm65Kinematics(), np.zeros(6))
    assert RM65_WRIST_TO_FLANGE_M == 0.144
    assert np.allclose(center, [0.0, 0.0, 0.7065], atol=1e-5)


def test_wrist_center_jacobian_matches_finite_difference():
    kinematics = Rm65Kinematics()
    joint = INITIAL_JOINT.copy()
    rotation = quat_xyzw_to_matrix(kinematics.pose(joint)[3:])
    tool_axis = rotation[:, 2]
    jacobian = kinematics.jacobian(joint)
    skew = np.array(
        [
            [0.0, -tool_axis[2], tool_axis[1]],
            [tool_axis[2], 0.0, -tool_axis[0]],
            [-tool_axis[1], tool_axis[0], 0.0],
        ]
    )
    wrist_jacobian = jacobian[3:] + RM65_WRIST_TO_FLANGE_M * (skew @ jacobian[:3])
    step = np.array([1e-4, -2e-4, 1e-4, 0.0, 0.0, 0.0])
    actual = wrist_center(kinematics, joint + step) - wrist_center(kinematics, joint)
    assert np.allclose(actual, wrist_jacobian @ step, atol=1e-6)


def test_tracking_step_points_far_target_with_bounded_joint_steps():
    kinematics = Rm65Kinematics()
    target = np.array([5.0, 2.0, -3.0])
    joint = INITIAL_JOINT.copy()
    reference = wrist_center(kinematics, joint)
    yaw = None
    max_step = 1.5 / 30.0
    for _ in range(160):
        step = tracking_step(
            kinematics,
            joint,
            target,
            wrist_ref=reference,
            previous_yaw=yaw,
            max_joint_speed_rad_s=1.5,
            dt=1.0 / 30.0,
        )
        assert np.all(step.joint >= kinematics.joint_limits[:, 0])
        assert np.all(step.joint <= kinematics.joint_limits[:, 1])
        assert float(np.max(np.abs(step.joint - joint))) <= max_step + 1e-9
        joint = step.joint
        reference = step.wrist_ref
        yaw = step.yaw
        if step.orientation_error_rad is not None and step.orientation_error_rad < TRACK_CONVERGED_RAD:
            break
    metrics = tracking_metrics(kinematics, joint, target, previous_yaw=yaw)
    assert metrics.reason is None
    assert metrics.desired_rpy is not None
    assert metrics.desired_rpy[0] == 0.0
    assert metrics.desired_rpy[1] > math.pi / 2
    assert metrics.orientation_error_rad is not None and metrics.orientation_error_rad < 0.03
    assert metrics.pointing_error_rad is not None and metrics.pointing_error_rad < 0.03
    rotation = quat_xyzw_to_matrix(kinematics.pose(joint)[3:])
    assert abs(float(rotation[2, 1])) < 0.03


def test_tracking_step_holds_when_target_too_close():
    kinematics = Rm65Kinematics()
    joint = INITIAL_JOINT.copy()
    target = wrist_center(kinematics, joint)
    step = tracking_step(
        kinematics,
        joint,
        target,
        wrist_ref=target,
        max_joint_speed_rad_s=1.0,
        dt=1.0 / 30.0,
    )
    assert step.reason == "target_too_close"
    assert np.allclose(step.joint, joint)
    metrics = tracking_metrics(kinematics, joint, target)
    assert metrics.reason == "target_too_close"
    assert metrics.desired_rpy is None


def test_tracking_step_follows_moving_target_with_bounded_joint_steps():
    kinematics = Rm65Kinematics()
    joint = INITIAL_JOINT.copy()
    reference = wrist_center(kinematics, joint)
    yaw = None
    speed = 1.5
    dt = 1.0 / 30.0
    max_step = speed * dt
    for _ in range(110):
        step = tracking_step(
            kinematics,
            joint,
            TARGET,
            wrist_ref=reference,
            previous_yaw=yaw,
            max_joint_speed_rad_s=speed,
            dt=dt,
        )
        assert float(np.max(np.abs(step.joint - joint))) <= max_step + 1e-9
        joint, reference, yaw = step.joint, step.wrist_ref, step.yaw
    for index in range(60):
        fraction = (index + 1) / 60.0
        target = np.array([1.0 - 0.2 * fraction, 0.5 * fraction, 0.6 + 0.1 * fraction])
        step = tracking_step(
            kinematics,
            joint,
            target,
            wrist_ref=reference,
            previous_yaw=yaw,
            max_joint_speed_rad_s=speed,
            dt=dt,
        )
        assert float(np.max(np.abs(step.joint - joint))) <= max_step + 1e-9
        joint, reference, yaw = step.joint, step.wrist_ref, step.yaw
    metrics = tracking_metrics(kinematics, joint, target, previous_yaw=yaw)
    assert metrics.orientation_error_rad is not None and metrics.orientation_error_rad < 0.03
    assert metrics.pointing_error_rad is not None and metrics.pointing_error_rad < 0.03


def test_rm_controller_track_target_runs_continuously_and_clears_on_manual_motion():
    arm = ArmChannel()
    stream = JointStream(INITIAL_JOINT)
    controller = RmController("arm", RM_CONFIG, arm=arm, udp=stream)
    assert controller.read("tracking")["enabled"] is False
    assert controller.execute("track_target", TARGET.tolist()) == {"state": "accepted"}
    status = controller.read("tracking")
    assert status["enabled"] is True
    assert status["frame"] == "arm_base"
    assert status["target"] == TARGET.tolist()
    assert status["desired_rpy"][0] == 0.0

    for _ in range(200):
        controller.tick(1.0 / 30.0)
        sent = [packet for packet in arm.sent if packet.get("command") == "movej_canfd"]
        stream.joint = np.deg2rad(np.asarray(sent[-1]["joint"], dtype=np.float64) / 1000.0)
        if controller.read("tracking")["converged"]:
            break
    status = controller.read("tracking")
    assert status["converged"] is True
    assert status["orientation_error_rad"] <= TRACK_CONVERGED_RAD

    controller.execute("gripper_target", 0.5)
    assert controller.read("tracking")["enabled"] is True
    controller.execute("joint_target", INITIAL_JOINT.tolist())
    assert controller.read("tracking")["enabled"] is False

    controller.execute("track_target", TARGET.tolist())
    assert controller.execute("track_target", None) == {"state": "accepted"}
    assert controller.read("tracking")["enabled"] is False
    assert controller._target_joint is None

    controller.execute("track_target", TARGET.tolist())
    with pytest.raises(ValueError, match="three finite"):
        controller.execute("track_target", [1.0, 2.0])
    assert controller.read("tracking")["enabled"] is True


def test_single_rm_mobile_manifest_exposes_tracking():
    robot = build_robot(
        {
            "type": "single_rm_mobile",
            "name": "rm01",
            "controllers": {
                "arm": RM_CONFIG,
                "base": {"driver": "water", "host": "192.0.2.11", "port": 31001},
            },
        }
    )
    arm = robot.manifest()["components"]["arm"]
    assert {item["name"] for item in arm["operations"]} >= {"track_target"}
    observations = {item["name"]: item for item in arm["observations"]}
    assert observations["tracking"]["frame_id"] == "arm_base"
