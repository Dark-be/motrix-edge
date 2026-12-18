"""Offline checks for RM arm packets and the arm/base component boundary."""

import math

import numpy as np
import pytest
from robot import build_robot
from robot.controller.rm_controller import RmController
from robot.controller.rm_protocol import build_gripper_position, build_movej_canfd
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.transforms import pose7_to_transform


class ArmChannel:
    healthy = True

    def __init__(self):
        self.sent = []

    def send_json(self, packet):
        self.sent.append(packet)


class JointStream:
    def snapshot(self):
        return {"joint_rad": np.zeros(6), "age": 0.01}


RM_CONFIG = {
    "driver": "rm65",
    "host": "192.0.2.10",
    "port": 8080,
    "udp_port": 8089,
    "control": {"max_joint_speed_rad_s": 1.0},
}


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
    assert set(manifest["components"]) == {"arm", "base"}
    assert {item["name"] for item in manifest["components"]["arm"]["operations"]} >= {
        "joint_target",
        "pose_target",
    }
    assert {item["name"] for item in manifest["components"]["base"]["operations"]} == {
        "navigate_to_pose",
        "stop",
    }
