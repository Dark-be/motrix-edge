"""Dual Piper owns leader mapping; the generic robot has no teleop policy."""

import numpy as np
import pytest
from robot.assembly_config import build_assembly
from robot.piper_component import PiperArmComponent


class Driver:
    def __init__(self, joint):
        self.joint = np.array(joint, dtype=np.float64)
        self.gripper = 0.5
        self.commands = []

    def connect(self, **kwargs):
        pass

    def disconnect(self):
        pass

    def get_joint(self):
        return self.joint.copy()

    def get_gripper(self):
        return self.gripper

    def set_joint(self, value):
        self.joint = value.copy()
        self.commands.append(value.copy())
        return value

    def set_gripper(self, value):
        self.gripper = value


def config():
    controllers = {}
    for name, role in (
        ("master/left", "leader"),
        ("master/right", "leader"),
        ("arm/left", "follower"),
        ("arm/right", "follower"),
    ):
        controllers[name] = {
            "driver": "piper",
            "port": name.replace("/", "_"),
            "role": role,
            "control": {"mode": "mit", "max_joint_speed_rad_s": 100.0},
        }
    return {
        "type": "dual_piper_assembly",
        "name": "dual",
        "controllers": controllers,
        "teleop": {
            "pairs": {"master/left": "arm/left", "master/right": "arm/right"},
            "joint_offsets": {"arm/left": [0, 0.1, 0, 0, 0, 0]},
            "read_hz": 30,
        },
    }


def build():
    drivers = {
        "master/left": Driver([0.2] * 6),
        "master/right": Driver([0.3] * 6),
        "arm/left": Driver([0] * 6),
        "arm/right": Driver([0] * 6),
    }
    robot = build_assembly(
        config(), factories={"piper": lambda name, section: PiperArmComponent(name, section, driver=drivers[name])}
    )
    return robot, drivers


def test_dual_piper_teleop_maps_both_leaders_and_grippers():
    robot, drivers = build()
    assert robot.manifest()["compositions"][0]["name"] == "teleop"
    robot.connect()
    robot.execute("robot", "teleop", {"enabled": True})
    with pytest.raises(RuntimeError, match="teleop owns"):
        robot.execute("arm/left", "joint_target", [0] * 6)
    robot.tick(0.01)
    assert drivers["arm/left"].commands[-1] == pytest.approx([0.2, 0.3, 0.2, 0.2, 0.2, 0.2])
    assert drivers["arm/right"].commands[-1] == pytest.approx([0.3] * 6)
    robot.safe_stop()
    assert robot.teleop_enabled is False
    robot.disconnect()


def test_delta_mode_anchors_on_first_sample():
    robot, drivers = build()
    robot.connect()
    robot.execute("robot", "teleop", {"enabled": True, "mode": "delta"})
    robot.tick(0.01)
    drivers["master/left"].joint += 0.1
    robot.tick(0.04)
    assert drivers["arm/left"].commands[-1] == pytest.approx([0.1] * 6)
    robot.disconnect()


def test_missing_follower_rejects_composition_at_build_time():
    model = config()
    del model["controllers"]["arm/right"]
    with pytest.raises(ValueError, match="requires both controllers"):
        build_assembly(
            model, factories={"piper": lambda name, section: PiperArmComponent(name, section, driver=Driver([0] * 6))}
        )
