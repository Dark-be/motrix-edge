"""Offline checks for RM arm packets and the arm/base component boundary."""

import math

import numpy as np
import pytest
from robot import build_robot
from robot.controller.rm.protocol import build_gripper_position, build_movej_canfd
from robot.controller.rm_controller import RmController
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.transforms import pose6_to_transform, pose7_to_transform


class ArmChannel:
    healthy = True

    def __init__(self):
        self.sent = []

    def send_json(self, packet):
        self.sent.append(packet)


class JointStream:
    def __init__(self, joint=None):
        self.joint = np.zeros(6) if joint is None else np.asarray(joint, dtype=np.float64)

    def snapshot(self):
        return {"joint_rad": self.joint.copy(), "age": 0.01}


RM_CONFIG = {
    "driver": "rm65",
    "host": "192.0.2.10",
    "port": 8080,
    "udp_port": 8089,
    "tcp_offset_m": [0.0, 0.0, 0.20],
    "control": {"max_joint_speed_rad_s": 1.0},
}

TCP_OFFSET = np.array([0.0, 0.0, 0.20])
SAMPLE_JOINT = np.array([0.2, -1.0, 1.0, 0.5, 0.3, 0.2])


def test_rm_packets_use_millidegrees_and_gripper_position():
    packet = build_movej_canfd([math.pi / 2, 0, 0, 0, 0, 0])
    assert packet == {"command": "movej_canfd", "joint": [90000, 0, 0, 0, 0, 0], "follow": False, "expand": 0}
    assert build_gripper_position(1.0) == {"command": "set_gripper_position", "position": 1000}


def test_rm_controller_limits_joints_and_uses_one_tick_per_command():
    arm = ArmChannel()
    controller = RmController("arm", RM_CONFIG, arm=arm, udp=JointStream())
    assert controller.execute("joint_target", [0.2, 0, 0, 0, 0, 0]) == {"state": "accepted"}
    controller.tick(0.1)
    assert arm.sent[-1]["joint"][0] == round(0.1 * 180000 / math.pi)
    controller.tick(0.1)
    assert arm.sent[-1]["joint"][0] == round(0.2 * 180000 / math.pi)
    assert controller.read("control")["max_joint_speed_rad_s"] == 1.0
    assert controller.execute("gripper_target", 1.0) == {"state": "accepted"}
    controller.tick(0.1)
    assert arm.sent[-1]["command"] == "set_gripper_position"
    with pytest.raises(ValueError, match="limits"):
        controller.execute("joint_target", [10, 0, 0, 0, 0, 0])


def test_rm_controller_requires_valid_tcp_offset():
    missing = dict(RM_CONFIG)
    missing.pop("tcp_offset_m")
    with pytest.raises(ValueError, match="tcp_offset_m"):
        RmController("arm", missing, arm=ArmChannel(), udp=JointStream())
    for offset in ([0.0, 0.0], [0.0, 0.0, float("nan")]):
        config = dict(RM_CONFIG, tcp_offset_m=offset)
        with pytest.raises(ValueError, match="tcp_offset_m"):
            RmController("arm", config, arm=ArmChannel(), udp=JointStream())


def test_rm_pose_observation_uses_tcp_offset():
    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(SAMPLE_JOINT))
    transform = controller.tcp_transform(SAMPLE_JOINT)
    expected_offset = np.eye(4)
    expected_offset[:3, 3] = TCP_OFFSET
    assert np.allclose(controller.tcp_offset_transform(), expected_offset)
    assert np.allclose(transform, controller.flange_transform(SAMPLE_JOINT) @ expected_offset)
    pose = controller.read("pose")
    assert np.allclose(pose[:3], transform[:3, 3], atol=1e-6)
    assert not np.allclose(pose[:3], controller.flange_transform(SAMPLE_JOINT)[:3, 3], atol=1e-6)
    assert controller.read("control")["pose_frame"] == "tcp"
    assert np.allclose(controller.read("control")["tcp_offset_m"], TCP_OFFSET)


def test_rm_pose_target_and_pose_delta_use_tcp_origin_in_arm_base():
    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(SAMPLE_JOINT))
    controller.execute("joint_target", SAMPLE_JOINT.tolist())
    before = controller.tcp_transform(SAMPLE_JOINT)

    target = controller.read("pose")
    target[0] += 0.03
    controller.execute("pose_target", target.tolist())
    target_transform = controller.tcp_transform(controller._target_joint)
    assert np.allclose(target_transform[:3, 3], pose6_to_transform(target)[:3, 3], atol=2e-4)
    assert np.allclose(target_transform[:3, :3], before[:3, :3], atol=2e-3)

    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(SAMPLE_JOINT))
    controller.execute("joint_target", SAMPLE_JOINT.tolist())
    controller.execute("pose_delta", [0.03, 0.0, 0.0, 0.0, 0.0, 0.0])
    delta_transform = controller.tcp_transform(controller._target_joint)
    expected = before.copy()
    expected[:3, 3] += np.array([0.03, 0.0, 0.0])
    assert np.allclose(delta_transform[:3, 3], expected[:3, 3], atol=2e-4)
    assert np.allclose(delta_transform[:3, :3], before[:3, :3], atol=2e-3)


def test_rm_tcp_delta_uses_current_tcp_frame():
    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(SAMPLE_JOINT))
    controller.execute("joint_target", SAMPLE_JOINT.tolist())
    before = controller.tcp_transform(SAMPLE_JOINT)
    delta = [0.02, -0.03, 0.02, 0.04, 0.03, -0.05]
    controller.execute("tcp_delta", delta)
    after = controller.tcp_transform(controller._target_joint)
    expected = before @ pose6_to_transform(np.asarray(delta, dtype=np.float64))
    assert np.allclose(after[:3, 3], expected[:3, 3], atol=2e-4)
    assert np.allclose(after[:3, :3], expected[:3, :3], atol=2e-3)

    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(SAMPLE_JOINT))
    controller.execute("tcp_delta", [0.0, 0.0, 0.03, 0.0, 0.0, 0.0])
    forward = controller.tcp_transform(controller._target_joint)
    expected_forward = before.copy()
    expected_forward[:3, 3] += before[:3, 2] * 0.03
    assert np.allclose(forward[:3, 3], expected_forward[:3, 3], atol=2e-4)
    assert not np.allclose(before[:3, 2], [0.0, 0.0, 1.0])

    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(SAMPLE_JOINT))
    controller.execute("tcp_delta", [0.0, 0.0, 0.0, 0.05, 0.0, 0.0])
    rotated = controller.tcp_transform(controller._target_joint)
    assert np.allclose(rotated[:3, 3], before[:3, 3], atol=2e-4)
    assert not np.allclose(rotated[:3, :3], before[:3, :3])


def test_rm_controller_flange_transform_matches_fk():
    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream())
    joint = np.zeros(6)
    transform = controller.flange_transform(joint)
    expected = pose7_to_transform(controller.kinematics.pose(joint))
    assert transform.shape == (4, 4)
    assert np.allclose(transform, expected)


def test_rm65_pose_round_trip_and_mobile_composition():
    kin = Rm65Kinematics()
    assert kin.pose(np.zeros(6)).shape == (7,)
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
    manifest = robot.manifest()
    assert set(manifest["components"]) == {"arm", "base", "map_tracking"}
    assert {operation["name"] for operation in manifest["components"]["arm"]["operations"]} >= {"plan_grasp"}
    assert manifest["compositions"] == [{"name": "track_map_target"}]
    assert manifest["components"]["map_tracking"]["observations"] == [{"name": "status"}]
    assert {item["name"] for item in manifest["components"]["arm"]["operations"]} >= {
        "joint_target",
        "pose_target",
        "tcp_delta",
    }
    assert {item["name"] for item in manifest["components"]["base"]["operations"]} == {
        "navigate_to_pose",
        "move_delta",
        "stop",
    }
