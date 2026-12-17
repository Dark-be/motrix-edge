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

from config import config_path, get_config_dir, get_log_dir, get_root_dir, load_config


def test_runtime_paths_prefer_env(monkeypatch, tmp_path):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    assert get_root_dir() == tmp_path
    assert get_config_dir() == tmp_path / "config"
    assert get_log_dir() == tmp_path / "logs"
    assert config_path("dual_piper_assembly.yml") == tmp_path / "config" / "dual_piper_assembly.yml"


def test_runtime_paths_default_under_cwd(monkeypatch, tmp_path):
    monkeypatch.delenv("MOTRIX_ROBOT_PIPELINE_DIR", raising=False)
    monkeypatch.chdir(tmp_path)
    assert get_root_dir() == tmp_path / "motrix-robot-pipeline"


def test_load_config_falls_back_without_writing(monkeypatch, tmp_path):
    runtime_dir = tmp_path / "runtime"
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(runtime_dir))
    assert load_config("dual_piper_assembly.yml")["robot"]["type"] == "dual_piper"
    assert not runtime_dir.exists()


def test_load_config_prefers_runtime_config(monkeypatch, tmp_path):
    config_dir = tmp_path / "config"
    config_dir.mkdir()
    (config_dir / "dual_piper_assembly.yml").write_text("robot:\n  type: local_robot\n", encoding="utf-8")
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    assert load_config("dual_piper_assembly.yml")["robot"]["type"] == "local_robot"


def test_dual_piper_capture_profile_is_per_device(monkeypatch, tmp_path):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path / "runtime"))
    config = load_config("dual_piper_assembly.yml")
    assert set(config["robot"]["sensors"]) == {"camera/head", "camera/left_wrist", "camera/right_wrist"}
    assert all(
        camera["stream"]["color"] == {"width": 640, "height": 480, "fps": 30}
        for camera in config["robot"]["sensors"].values()
    )
    assert config["collector"]["jpeg_quality"] == 90
