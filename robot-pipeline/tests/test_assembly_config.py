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

"""Machine profile overrides can address a single component without changing peers."""

from pathlib import Path

import pytest
import yaml
from config import deep_merge
from robot import build_robot


def model():
    return {
        "type": "single_piper",
        "name": "single",
        "controllers": {
            "master": {
                "driver": "piper",
                "port": "can_master",
                "role": "leader",
                "control": {"mode": "mit", "max_joint_speed_rad_s": 1.0},
            },
            "arm": {
                "driver": "piper",
                "port": "can_left",
                "control": {"mode": "mit", "max_joint_speed_rad_s": 1.0},
            },
        },
        "teleop": {"pairs": {"master": "arm"}},
    }


def test_machine_profile_fills_one_controller_port():
    merged = deep_merge(model(), {"controllers": {"arm": {"port": "can_lab_left"}}})
    robot = build_robot(merged)
    assert robot.controllers["arm"].port == "can_lab_left"
    assert robot.controllers["master"].port == "can_master"
    assert robot.controllers["arm"].max_joint_speed_rad_s == 1.0


def test_machine_profile_overrides_one_arm_initial_joint():
    settings = model()
    settings["controllers"]["arm"]["control"]["init_joint"] = [0, 0, 0, 0, 0, 0]
    merged = deep_merge(settings, {"controllers": {"arm": {"control": {"init_joint": [0, 0.2, 0, 0, 0, 0]}}}})
    robot = build_robot(merged)
    assert robot.controllers["arm"].init_joint.tolist() == [0, 0.2, 0, 0, 0, 0]
    assert robot.controllers["master"].init_joint is None


def test_declared_driver_must_match_model_assembly():
    settings = model()
    settings["controllers"]["arm"]["driver"] = "rm65"
    with pytest.raises(ValueError, match="requires driver piper"):
        build_robot(settings)

    path = Path(__file__).resolve().parents[1] / "src" / "config" / "test_robot.yml"
    virtual = yaml.safe_load(path.read_text(encoding="utf-8"))["robot"]
    virtual["sensors"]["camera/head"]["driver"] = "realsense"
    with pytest.raises(ValueError, match="requires driver virtual"):
        build_robot(virtual)


def test_default_factory_rejects_missing_port_before_hardware_import():
    config = model()
    config["controllers"]["arm"]["port"] = ""
    with pytest.raises(ValueError, match="requires a nonempty port"):
        build_robot(config)


def test_dual_piper_example_merges_camera_serials_from_machine_profile():
    path = Path(__file__).resolve().parents[1] / "src" / "config" / "dual_piper.yml"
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


def test_dual_piper_model_owns_capture_mapping(tmp_path):
    path = Path(__file__).resolve().parents[1] / "src" / "config" / "dual_piper.yml"
    model_config = yaml.safe_load(path.read_text(encoding="utf-8"))["robot"]
    model = deep_merge(
        model_config,
        {"sensors": {name: {"serial": name} for name in model_config["sensors"]}},
    )
    robot = build_robot(
        model,
        collector={"type": "act_mcap", "save_dir": str(tmp_path)},
        control_hz=30,
    )
    assert robot.capture is not None
    assert robot.manifest()["capture"] is True
