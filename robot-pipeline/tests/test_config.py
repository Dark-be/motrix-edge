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

import math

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


def test_all_packaged_profiles_use_unified_multistream_runtime(monkeypatch, tmp_path):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))

    expected_cameras = {
        "dual_alicia_piper.yml": {"cam_head", "cam_left_wrist", "cam_right_wrist"},
        "dual_piper.yml": {"cam_head", "cam_left_wrist", "cam_right_wrist"},
        "single_piper.yml": {"cam_head", "cam_right_wrist"},
        "test_robot.yml": {"cam_head", "cam_left_wrist", "cam_right_wrist"},
    }
    for name, expected in expected_cameras.items():
        config = load_config(name)
        streams = config["streams"]
        profiles = streams["cameras"]["profiles"]

        assert streams["enabled"] is True
        assert (streams["control_hz"], streams["follower_state_hz"], streams["leader_read_hz"]) == (100, 100, 30)
        assert set(profiles) == expected
        assert all(
            {key: profile[key] for key in ("width", "height", "stream_fps", "read_hz")}
            == {"width": 640, "height": 480, "stream_fps": 30, "read_hz": 30}
            for profile in profiles.values()
        )
        assert streams["recording"] == {"buffer_seconds": 1.0}
        if name == "test_robot.yml":
            assert "motor" not in streams
        else:
            assert streams["motor"] == {"enabled": True}
        assert config["collector"]["jpeg_quality"] == 90
        assert config["collector"]["skip_until_motion"] == {
            "enabled": True,
            "joint_eps": 0.05,
            "gripper_eps": 0.05,
        }


def test_all_packaged_robot_profiles_use_pi_joint_speed(monkeypatch, tmp_path):
    """真机、混合机型与测试机器人共用同一 π rad/s 关节限速。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))

    for name in ("dual_alicia_piper.yml", "dual_piper.yml", "single_piper.yml", "test_robot.yml"):
        assert load_config(name)["robot"]["max_joint_speed_rad_s"] == math.pi


def test_all_packaged_piper_profiles_use_13cm_tcp(monkeypatch, tmp_path):
    """三个 Piper 机型首次引入 TCP 时即统一使用用户确认的 13cm 工具长度。"""
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))

    for name in ("dual_alicia_piper.yml", "dual_piper.yml", "single_piper.yml"):
        assert load_config(name)["robot"]["tcp"] == {"enabled": True, "offset": [0, 0, 0.13], "arms": {}}
