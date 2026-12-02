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

import subprocess
from pathlib import Path

import config.setup as setup_config
import pytest
import yaml
from config import ENV_ROOT_DIR, list_configs, load_config, save_machine_profile
from config.probe import KIND_CAN, KIND_REALSENSE, added, identity
from config.setup import check_declarations, dump_bindings, merge_patch, patch_for, steps_for


def test_device_diff_and_profile_patch_are_stable():
    assert added({"old": {}}, {"old": {}, "new": {}}) == ["new"]
    assert identity(KIND_REALSENSE, {"serial": "camera-1"}) == "camera-1"
    assert identity(KIND_CAN, {"bus_info": "3-2.2:1.0"}) == "3-2.2:1.0"

    patch = {}
    merge_patch(patch, patch_for("ports", "left", KIND_CAN, "3-2.2:1.0", {}, bitrate=1_000_000))
    assert patch == {
        "robot": {"ports": {"left": "left"}},
        "can": {"bindings": {"3-2.2:1.0": "left:1000000"}},
    }


def test_robot_setup_declarations_match_current_hardware_layouts():
    class MixedRobot:
        PORT_ROLES = ("left_master", "left")
        PORT_KINDS = {"left_master": "serial", "left": "can"}
        IMAGE_NAMES = ("cam_head", "cam_left_wrist")
        CAMERA_KINDS = {"cam_head": "realsense", "cam_left_wrist": "v4l2"}

    check_declarations(MixedRobot)
    assert ("ports", "left_master", "serial") in steps_for(MixedRobot)
    assert ("cameras", "cam_left_wrist", "v4l2") in steps_for(MixedRobot)


def test_save_machine_profile_is_profile_only_and_deep_merges(tmp_path: Path, monkeypatch):
    root = tmp_path / "runtime"
    monkeypatch.setenv(ENV_ROOT_DIR, str(root))

    path = save_machine_profile("station-1", {"robot": {"ports": {"left": "left"}}})
    save_machine_profile("station-1", {"robot": {"ports": {"right": "right"}}})

    assert path == root / "config" / "robot" / "station-1.yml"
    payload = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert payload["machine"] == "station-1"
    assert payload["robot"]["ports"] == {"left": "left", "right": "right"}
    assert not (root / "config" / "dual_piper.yml").exists()
    ports = load_config("dual_piper", "station-1")["robot"]["ports"]
    assert ports["left"] == "left"
    assert ports["right"] == "right"
    assert "dual_piper.yml" in list_configs()


def test_dump_bindings_reads_merged_robot_and_machine_config(tmp_path: Path, monkeypatch, capsys):
    root = tmp_path / "runtime"
    config_dir = root / "config"
    config_dir.mkdir(parents=True)
    (config_dir / "dual_piper.yml").write_text(
        yaml.safe_dump({"robot": {"type": "dual_piper_robot", "ports": {"left": "left"}}}),
        encoding="utf-8",
    )
    save_dir = config_dir / "robot"
    save_dir.mkdir()
    (save_dir / "station-1.yml").write_text(
        yaml.safe_dump({"can": {"bindings": {"3-2.2:1.0": "left:1000000"}}}),
        encoding="utf-8",
    )
    monkeypatch.setenv(ENV_ROOT_DIR, str(root))

    assert dump_bindings("dual_piper", "station-1") == 0
    assert capsys.readouterr().out == "3-2.2:1.0\tleft:1000000\n"


def test_dump_bindings_rejects_port_name_mismatch(tmp_path: Path, monkeypatch):
    class DualPiperDeclaration:
        PORT_KINDS = {"left": KIND_CAN}

    monkeypatch.setattr(setup_config, "load_robot_class", lambda _robot_type: DualPiperDeclaration)
    config_path = tmp_path / "robot.yml"
    config_path.write_text(
        yaml.safe_dump(
            {
                "robot": {"type": "dual_piper_robot", "ports": {"left": "can_left"}},
                "can": {"bindings": {"3-2.2:1.0": "left:1000000"}},
            }
        ),
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="不一致"):
        dump_bindings(str(config_path))


def test_can_activate_script_consumes_config_bindings(tmp_path: Path):
    config_path = tmp_path / "robot.yml"
    config_path.write_text(
        yaml.safe_dump({"can": {"bindings": {"3-2.2:1.0": "left:1000000"}}}),
        encoding="utf-8",
    )
    script = Path(__file__).parents[1] / "scripts" / "can_muti_activate.sh"

    result = subprocess.run(
        ["bash", str(script), "--config", str(config_path), "--list"],
        text=True,
        capture_output=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr
    assert "3-2.2:1.0" in result.stdout
    assert "left" in result.stdout
