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

"""robot-pipeline 运行根目录与配置回退测试。"""

import pytest
from config import config_path, get_config_dir, get_log_dir, get_root_dir, load_config


def test_runtime_paths_prefer_env(monkeypatch, tmp_path):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    assert get_root_dir() == tmp_path
    assert get_config_dir() == tmp_path / "config"
    assert get_log_dir() == tmp_path / "logs"
    assert config_path("test_robot.yml") == tmp_path / "config" / "test_robot.yml"


def test_runtime_paths_default_under_cwd(monkeypatch, tmp_path):
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_DIR", raising=False)
    monkeypatch.chdir(tmp_path)
    assert get_root_dir() == tmp_path / "motrix-robot-pipeline"


def test_load_config_falls_back_without_writing(monkeypatch, tmp_path):
    runtime_dir = tmp_path / "runtime"
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(runtime_dir))
    assert load_config("test_robot.yml")["robot"]["type"] == "test_robot"
    assert not runtime_dir.exists()


def test_load_config_prefers_runtime_config(monkeypatch, tmp_path):
    config_dir = tmp_path / "config"
    config_dir.mkdir()
    (config_dir / "test_robot.yml").write_text("robot:\n  type: local_robot\n", encoding="utf-8")
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    assert load_config("test_robot.yml")["robot"]["type"] == "local_robot"


def test_dual_piper_capture_profile_is_three_640x480_30hz_streams(monkeypatch, tmp_path):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))

    config = load_config("dual_piper.yml")
    profiles = config["streams"]["cameras"]["profiles"]

    assert set(profiles) == {"cam_head", "cam_left_wrist", "cam_right_wrist"}
    assert all(
        profile == {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30} for profile in profiles.values()
    )
    assert config["streams"]["cameras"] == {"profiles": profiles}
    assert config["streams"]["recording"] == {"buffer_seconds": 1.0}
    assert config["collector"]["jpeg_quality"] == 90
    assert config["robot"]["max_joint_speed_rad_s"] == 3.0


def test_dual_alicia_piper_capture_keeps_motor_telemetry(monkeypatch, tmp_path):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))
    assert load_config("dual_alicia_piper.yml")["streams"]["motor"] == {"enabled": True}


@pytest.mark.parametrize("name", ["dual_alicia_piper.yml", "test_robot.yml"])
def test_30hz_capture_config_keeps_10hz_preview(monkeypatch, tmp_path, name):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))
    streams = load_config(name)["streams"]
    assert (streams["control_hz"], streams["follower_state_hz"], streams["leader_read_hz"]) == (30, 30, 30)
    assert streams["observation_hz"] == 10
    profiles = streams["cameras"]["profiles"]
    assert set(profiles) == {"cam_head", "cam_left_wrist", "cam_right_wrist"}
    assert all(profile["read_hz"] == 30 for profile in profiles.values())
