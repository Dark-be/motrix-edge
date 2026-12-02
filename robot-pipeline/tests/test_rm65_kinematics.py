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

"""Independent URDF/model and RM Cartesian contract regression tests."""

import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pytest
from robot.base_robot import CartesianActionError
from robot.kinematics.ik import solve_ik
from robot.kinematics.rm65 import RM65_MODEL_PATH, Rm65Kinematics
from robot.kinematics.transforms import pose6_to_pose7
from test_single_rm_mobile_arm import _make_robot

URDF = RM65_MODEL_PATH.with_name("rm_65.urdf")


def axis_rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew @ skew


def quaternion_matrix(quat):
    x, y, z, w = quat / np.linalg.norm(quat)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def urdf_fk(q):
    transform = np.eye(4)
    for joint, angle in zip(ET.parse(URDF).getroot().findall("joint"), q, strict=True):
        origin = joint.find("origin")
        fixed = np.eye(4)
        r, p, y = np.fromstring(origin.get("rpy"), sep=" ")
        fixed[:3, :3] = axis_rotation([0, 0, 1], y) @ axis_rotation([0, 1, 0], p) @ axis_rotation([1, 0, 0], r)
        fixed[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        moving = np.eye(4)
        moving[:3, :3] = axis_rotation(np.fromstring(joint.find("axis").get("xyz"), sep=" "), angle)
        transform = transform @ fixed @ moving
    return transform


def test_official_urdf_fk_and_thread_isolation():
    kin = Rm65Kinematics()
    rng = np.random.default_rng(65)
    samples = [np.zeros(6), np.array([0, -1.5708, 0, 0, 0, 0])]
    samples.extend(rng.uniform(kin.joint_limits[:, 0], kin.joint_limits[:, 1], (20, 6)))
    with ThreadPoolExecutor(4) as pool:
        poses = list(pool.map(kin.pose, samples))
    for q, pose in zip(samples, poses, strict=True):
        expected = urdf_fk(q)
        np.testing.assert_allclose(pose[:3], expected[:3, 3], atol=2e-6)
        np.testing.assert_allclose(quaternion_matrix(pose[3:]), expected[:3, :3], atol=2e-6)


def test_jacobian_and_ik_round_trip():
    kin = Rm65Kinematics()
    q = np.array([0.2, -0.7, 0.5, 0.3, 0.4, -0.2])
    jac = kin.jacobian(q)
    for i in range(6):
        delta = np.eye(6)[i] * 1e-3
        plus, minus = kin.pose(q + delta), kin.pose(q - delta)
        np.testing.assert_allclose(jac[3:, i], (plus[:3] - minus[:3]) / 2e-3, atol=2e-4)
        rotation = quaternion_matrix(plus[3:]) @ quaternion_matrix(minus[3:]).T
        omega = (
            np.array(
                [rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0], rotation[1, 0] - rotation[0, 1]]
            )
            / 4e-3
        )
        np.testing.assert_allclose(jac[:3, i], omega, atol=2e-4)
    result = solve_ik(kin, kin.pose(q), q + 0.04)
    assert result.ok, result.describe()
    assert result.pos_err <= 1e-4 and result.rot_err <= 1e-3
    assert kin.within_limits(result.q)
    target = kin.pose(q)
    target[:3] = 10
    failed = solve_ik(kin, target, q, max_iters=10)
    assert not failed.ok and failed.q is None


def test_configured_limits_cannot_expand():
    limits = Rm65Kinematics().joint_limits.copy()
    limits[0, 1] += 0.1
    with pytest.raises(ValueError, match="narrow"):
        _make_robot(joint_limits_rad=limits)


@pytest.mark.parametrize("tcp", [None, {"enabled": True, "offset": [0, 0, 0.12]}])
def test_pose_commands_use_ik_and_existing_joint_stream(tcp):
    q = np.array([0.2, -0.7, 0.5, 0.3, 0.4, -0.2])
    robot, fake = _make_robot(joint_rad=q, tcp=tcp)
    robot.target_action = np.r_[q, 1.0]
    target = robot.get_target_pose(q + 0.02)
    robot.execute_actions(
        [{"executor": "arm/arm", "layout": "pose", "values": target.tolist()}],
        commit_guard=lambda commit: commit(),
    )
    assert not fake.joint_sends
    actual = pose6_to_pose7(robot.get_target_pose())
    expected = pose6_to_pose7(target)
    np.testing.assert_allclose(actual[:3], expected[:3], atol=1e-4)
    assert abs(np.dot(actual[3:], expected[3:])) > 0.999999
    robot.step()
    assert fake.joint_sends and not fake.movej_calls
    assert np.max(np.abs(fake.joint_sends[0] - q)) <= robot.step_rad + 1e-9
    assert robot.get_observation_pose(q).shape == (6,)


def test_delta_uses_target_and_failed_group_is_atomic():
    q = np.array([0.2, -0.7, 0.5, 0.3, 0.4, -0.2])
    robot, _ = _make_robot(joint_rad=np.zeros(6))
    robot.target_action = np.r_[q, 0.4]
    # Zero delta must use the target, not lagging actual feedback.
    robot.execute_actions(
        [{"executor": "arm/arm", "layout": "pose_delta", "values": [0.0] * 6}],
        commit_guard=lambda commit: commit(),
    )
    np.testing.assert_allclose(robot.target_action[:6], q, atol=1e-6)
    previous = robot.target_action.copy()
    robot.ik_config = {"max_iters": 10}
    with pytest.raises(CartesianActionError):
        robot.execute_actions(
            [
                {"executor": "base", "layout": "twist", "values": [0.05, 0, 0]},
                {"executor": "arm/arm", "layout": "pose", "values": [10, 10, 10, 0, 0, 0]},
            ],
            commit_guard=lambda commit: commit(),
        )
    np.testing.assert_array_equal(robot.target_action, previous)
    assert robot._base._target == (0, 0)


def test_packaging_declares_all_rm_assets():
    # Also exercised by the wheel build; keep missing package-data visible in unit tests.
    project = Path(__file__).parents[1]
    config = (project / "pyproject.toml").read_text()
    for name in ("rm65.xml", "rm_65.urdf", "LICENSE", "README.md"):
        assert (RM65_MODEL_PATH.parent / name).is_file()
        assert f'"assets/robots/rm65/{name}"' in config
