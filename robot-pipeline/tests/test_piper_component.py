"""Per-controller Piper settings and command behavior without hardware access."""

import numpy as np
import pytest
from robot.assembly import RobotAssembly
from robot.piper_component import PiperArmComponent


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


def config(speed, *, role="follower", port="can0"):
    return {
        "driver": "piper",
        "port": port,
        "role": role,
        "control": {"mode": "mit", "max_joint_speed_rad_s": speed, "mit": {"profile": "default"}},
    }


def test_each_arm_owns_speed_and_connection_settings():
    robot = RobotAssembly("dual")
    left, right = Driver(), Driver()
    robot.add_controller("arm/left", PiperArmComponent("arm/left", config(1.0, port="can_left"), driver=left))
    robot.add_controller("arm/right", PiperArmComponent("arm/right", config(2.0, port="can_right"), driver=right))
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
    robot = RobotAssembly("single")
    driver = Driver()
    robot.add_controller("arm/left", PiperArmComponent("arm/left", config(1.0), driver=driver))
    robot.connect()
    robot.execute("arm/left", "joint_target", [1] * 6)
    with pytest.raises(ValueError, match="six finite|6 finite"):
        robot.execute("arm/left", "joint_target", [float("nan")] * 6)
    robot.tick(0.1)
    assert driver.commands[0] == pytest.approx([0.1] * 6)
    robot.disconnect()


def test_capture_sample_uses_submitted_joint_and_gripper_values():
    robot = RobotAssembly("single")
    driver = Driver()
    component = PiperArmComponent("arm/left", config(1.0), driver=driver)
    robot.add_controller("arm/left", component)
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
    robot = RobotAssembly("single")
    robot.add_controller("master/left", PiperArmComponent("master/left", config(1.0, role="leader"), driver=Driver()))
    assert robot.manifest()["components"]["master/left"]["operations"] == []
    robot.connect()
    with pytest.raises(ValueError, match="does not support"):
        robot.execute("master/left", "joint_target", [0] * 6)
    robot.disconnect()


def test_arm_manifest_describes_ik_and_target_shapes():
    robot = RobotAssembly("single")
    robot.add_controller("arm/left", PiperArmComponent("arm/left", config(1.0), driver=Driver()))
    manifest = robot.manifest()["components"]["arm/left"]
    operations = {item["name"]: item for item in manifest["operations"]}
    assert operations["pose_target"]["target_schema"]["maxItems"] == 6
    assert operations["gripper_target"]["target_schema"]["maximum"] == 1
    observations = {item["name"]: item for item in manifest["observations"]}
    assert observations["pose"]["frame_id"] == "arm_base"


@pytest.mark.parametrize("speed", [0, float("nan"), True])
def test_unsafe_speed_is_rejected(speed):
    with pytest.raises(ValueError, match="max_joint_speed_rad_s"):
        PiperArmComponent("arm/left", config(speed), driver=Driver())
