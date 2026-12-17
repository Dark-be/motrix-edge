"""Machine profile overrides can address a single component without changing peers."""

from pathlib import Path

import pytest
import yaml
from config import deep_merge
from robot.robot_factory import build_robot


def model():
    return {
        "name": "dual",
        "controllers": {
            "arm/left": {
                "driver": "piper",
                "port": "can_left",
                "control": {"mode": "mit", "max_joint_speed_rad_s": 1.0},
            },
            "arm/right": {
                "driver": "piper",
                "port": "can_right",
                "control": {"mode": "mit", "max_joint_speed_rad_s": 2.0},
            },
        },
    }


def test_machine_profile_fills_one_controller_port():
    merged = deep_merge(model(), {"controllers": {"arm/left": {"port": "can_lab_left"}}})

    from robot.controller.controller import Controller

    class Builder(Controller):
        def __init__(self, name, config):
            self.config = config

    robot = build_robot(merged, factories={"piper": Builder})
    assert robot.controllers["arm/left"].config["port"] == "can_lab_left"
    assert robot.controllers["arm/right"].config["port"] == "can_right"
    assert robot.controllers["arm/left"].config["control"]["max_joint_speed_rad_s"] == 1.0
    assert robot.controllers["arm/right"].config["control"]["max_joint_speed_rad_s"] == 2.0


def test_default_factory_rejects_missing_port_before_hardware_import():
    config = model()
    config["controllers"]["arm/left"]["port"] = ""
    with pytest.raises(ValueError, match="requires a nonempty port"):
        build_robot(config)


def test_dual_piper_example_merges_camera_serials_from_machine_profile():
    path = Path(__file__).resolve().parents[1] / "src" / "config" / "dual_piper_assembly.yml"
    model_config = yaml.safe_load(path.read_text(encoding="utf-8"))["robot"]
    profile = {
        "sensors": {
            "camera/head": {"serial": "head-1"},
            "camera/left_wrist": {"serial": "left-2"},
            "camera/right_wrist": {"serial": "right-3"},
        }
    }
    robot = build_robot(deep_merge(model_config, profile))
    assert list(robot.controllers) == ["master/left", "master/right", "arm/left", "arm/right"]
    assert robot.sensors["camera/head"].serial == "head-1"
    assert robot.manifest()["compositions"][0]["name"] == "teleop"
    assert "recording" not in robot.manifest()
