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

"""Per-controller Piper settings and command behavior without hardware access."""

from types import SimpleNamespace

import numpy as np
import pytest
from robot.base_robot import BaseRobot
from robot.controller.piper_controller import _KINEMATICS, PiperController


class Driver:
    def __init__(self):
        self.joint = np.zeros(6)
        self.commands = []
        self.connect_args = {}

    def connect(self, **kwargs):
        self.connect_args = kwargs

    def disconnect(self):
        pass

    def get_joint(self):
        return self.joint.copy()

    def get_gripper(self):
        return 0.5

    def joint_to_pose(self, joint):
        return joint

    def pose_to_joint(self, pose, seed, **kwargs):
        class Result:
            ok = True
            q = pose

        return Result()

    def set_joint(self, joint):
        self.joint = joint.copy()
        self.commands.append(joint.copy())
        return joint

    def set_gripper(self, value):
        self.commands.append(("gripper", value))


class FakePiper(PiperController):
    def __init__(self, name, config, driver):
        super().__init__(name, config)
        self.fake = driver
        self.last_tau_ff = getattr(driver, "last_tau_ff", None)
        self.tau_ff_valid = getattr(driver, "tau_ff_valid", False)

    def connect(self):
        self.fake.connect(
            port=self.port,
            role=self.role,
            firmware=self.firmware,
            ctrl_mode=self.configured_mode,
            mit_profile=self.configured_mit_profile,
            gravity=self.configured_gravity,
        )

    def disconnect(self):
        self.fake.disconnect()

    def get_joint(self):
        return self.fake.get_joint()

    def get_gripper(self):
        return self.fake.get_gripper()

    def joint_to_pose(self, joint):
        return self.fake.joint_to_pose(joint)

    def pose_to_joint(self, pose, seed, **kwargs):
        return self.fake.pose_to_joint(pose, seed, **kwargs)

    def set_joint(self, joint):
        return self.fake.set_joint(joint)

    def set_gripper(self, value):
        self.fake.set_gripper(value)

    @property
    def control_detail(self):
        return self.fake.control_detail

    def get_motor_telemetry_snapshot(self):
        return self.fake.get_motor_telemetry_snapshot()


def config(speed, *, role="follower", port="can0"):
    return {
        "driver": "piper",
        "port": port,
        "role": role,
        "control": {"mode": "mit", "max_joint_speed_rad_s": speed, "mit": {"profile": "default"}},
    }


def test_each_arm_owns_speed_and_connection_settings():
    robot = BaseRobot("dual")
    left, right = Driver(), Driver()
    robot.controllers.__setitem__("arm/left", FakePiper("arm/left", config(1.0, port="can_left"), driver=left))
    robot.controllers.__setitem__("arm/right", FakePiper("arm/right", config(2.0, port="can_right"), driver=right))
    robot.connect()
    assert left.connect_args["port"] == "can_left"
    assert right.connect_args["port"] == "can_right"
    robot.execute("arm/left", "joint_target", [1] * 6)
    robot.execute("arm/right", "joint_target", [1] * 6)
    robot.tick(0.1)
    assert left.commands[0] == pytest.approx([0.1] * 6)
    assert right.commands[0] == pytest.approx([0.2] * 6)
    robot.disconnect()


def test_invalid_target_preserves_previous_joint_target():
    robot = BaseRobot("single")
    driver = Driver()
    robot.controllers.__setitem__("arm/left", FakePiper("arm/left", config(1.0), driver=driver))
    robot.connect()
    robot.execute("arm/left", "joint_target", [1] * 6)
    with pytest.raises(ValueError, match="six finite|6 finite"):
        robot.execute("arm/left", "joint_target", [float("nan")] * 6)
    robot.tick(0.1)
    assert driver.commands[0] == pytest.approx([0.1] * 6)
    robot.disconnect()


def test_joint_target_outside_soft_limits_finishes_at_limit():
    class LimitedDriver(Driver):
        def set_joint(self, joint):
            limits = _KINEMATICS.joint_limits
            return super().set_joint(np.clip(joint, limits[:, 0], limits[:, 1]))

    driver = LimitedDriver()
    arm = FakePiper("arm", config(10000.0), driver=driver)
    arm.execute("joint_target", [1000] * 6)
    arm.tick(1.0)
    assert driver.commands[-1] == pytest.approx(_KINEMATICS.joint_limits[:, 1])
    assert arm._target_joint is None


def test_capture_sample_uses_submitted_joint_and_gripper_values():
    robot = BaseRobot("single")
    driver = Driver()
    component = FakePiper("arm/left", config(1.0), driver=driver)
    robot.controllers.__setitem__("arm/left", component)
    robot.connect()
    state, command = component.capture_sample()
    assert state == pytest.approx([0] * 6 + [0.5])
    assert command == pytest.approx(state)
    robot.execute("arm/left", "joint_target", [1] * 6)
    robot.execute("arm/left", "gripper_target", 0.7)
    robot.tick(0.1)
    state, command = component.capture_sample()
    assert command == pytest.approx([0.1] * 6 + [0.7])
    assert state[-1] == 0.5  # fake driver does not update the measured gripper
    robot.disconnect()


def test_leader_is_read_only():
    robot = BaseRobot("single")
    robot.controllers.__setitem__("master/left", FakePiper("master/left", config(1.0, role="leader"), driver=Driver()))
    assert robot.manifest()["components"]["master/left"]["operations"] == []
    robot.connect()
    with pytest.raises(ValueError, match="unsupported operation"):
        robot.execute("master/left", "joint_target", [0] * 6)
    robot.disconnect()


def test_role_switch_updates_available_operations():
    arm = PiperController("arm", config(1.0, role="leader"))
    arm.robot = SimpleNamespace(set_follower_mode=lambda: None, set_leader_mode=lambda: None)
    assert arm.manifest()["operations"] == []
    arm.set_follower_mode()
    assert {item["name"] for item in arm.manifest()["operations"]} == set(PiperController.OPERATIONS)
    arm.set_leader_mode()
    assert arm.manifest()["operations"] == []


def test_arm_manifest_lists_operations_and_observations():
    robot = BaseRobot("single")
    robot.controllers.__setitem__("arm/left", FakePiper("arm/left", config(1.0), driver=Driver()))
    manifest = robot.manifest()["components"]["arm/left"]
    assert {item["name"] for item in manifest["operations"]} == {
        "joint_target",
        "joint_delta",
        "gripper_target",
        "pose_target",
        "pose_delta",
    }
    observations = {item["name"]: item for item in manifest["observations"]}
    assert observations["pose"]["frame_id"] == "arm_base"


@pytest.mark.parametrize("speed", [0, float("nan"), True])
def test_unsafe_speed_is_rejected(speed):
    with pytest.raises(ValueError, match="max_joint_speed_rad_s"):
        FakePiper("arm/left", config(speed), driver=Driver())


def test_delta_targets_use_pending_target_and_firmware_reaches_driver():
    driver = Driver()
    settings = config(100.0)
    settings["firmware"] = "v189"
    arm = FakePiper("arm", settings, driver=driver)
    arm.connect()
    assert driver.connect_args["firmware"] == "v189"
    arm.execute("joint_target", [0.2] * 6)
    arm.execute("joint_delta", [0.1] * 6)
    arm.tick(0.01)
    assert driver.commands[-1] == pytest.approx([0.3] * 6)
    arm.execute("pose_delta", [0.1] * 6)
    arm.tick(0.01)
    assert driver.commands[-1] == pytest.approx([0.4] * 6)
    arm.disconnect()


def test_controller_exposes_control_and_motor_telemetry():
    driver = Driver()
    driver.control_detail = {"mode": "mit+gravity"}
    driver.get_motor_telemetry_snapshot = lambda: SimpleNamespace(q=np.zeros(6), vel=np.ones(6), tau=np.full(6, 2.0))
    driver.last_tau_ff = np.full(6, 0.5)
    driver.tau_ff_valid = True
    arm = FakePiper("arm", config(1.0), driver=driver)
    assert arm.read("control") == {"mode": "mit+gravity"}
    assert arm.read("motor_telemetry") == {
        "position": [0.0] * 6,
        "velocity": [1.0] * 6,
        "torque": [2.0] * 6,
        "tau_ff": [0.5] * 6,
    }
