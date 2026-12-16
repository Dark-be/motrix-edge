"""Machine profile overrides can address a single component without changing peers."""

import pytest
from config import deep_merge
from robot.assembly_config import build_assembly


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

    from robot.assembly import Component

    class Builder(Component):
        def __init__(self, name, config):
            self.config = config

    robot = build_assembly(merged, factories={"piper": Builder})
    assert robot.controllers["arm/left"].config["port"] == "can_lab_left"
    assert robot.controllers["arm/right"].config["port"] == "can_right"
    assert robot.controllers["arm/left"].config["control"]["max_joint_speed_rad_s"] == 1.0
    assert robot.controllers["arm/right"].config["control"]["max_joint_speed_rad_s"] == 2.0


def test_default_factory_rejects_missing_port_before_hardware_import():
    config = model()
    config["controllers"]["arm/left"]["port"] = ""
    with pytest.raises(ValueError, match="requires a nonempty port"):
        build_assembly(config)
