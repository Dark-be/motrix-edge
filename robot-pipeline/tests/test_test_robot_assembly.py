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

"""Offline demo model exercises the same assembly path as hardware models."""

from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient
from robot import build_robot
from server.robot_server import build_app


def test_virtual_arm_and_cameras_use_assembly_contract():
    path = Path(__file__).resolve().parents[1] / "src/config/test_robot.yml"
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    robot = build_robot(config["robot"])
    robot.connect()
    try:
        assert set(robot.manifest()["components"]) == {
            "arm/left",
            "arm/right",
            "camera/head",
            "camera/left_wrist",
            "camera/right_wrist",
        }
        robot.execute_many(
            [
                {"component": "arm/left", "operation": "joint_target", "target": [0.5] * 6},
                {"component": "arm/right", "operation": "gripper_target", "target": 0.7},
            ]
        )
        robot.tick(0.1)
        assert robot.observe("arm/left", "joint") == pytest.approx([0.1] * 6)
        assert robot.observe("arm/right", "gripper") == 0.7
        assert robot.observe("arm/left", "pose") == pytest.approx([0.02] * 3 + [0.1] * 3)

        color, color_type, _ = robot.observe_stream("camera/head", "frame", "color")
        depth, depth_type, headers = robot.observe_stream("camera/head", "frame", "depth")
        assert color_type == "image/jpeg"
        assert cv2.imdecode(np.frombuffer(color, dtype=np.uint8), cv2.IMREAD_COLOR).shape == (480, 640, 3)
        assert depth_type == "image/png"
        assert headers["X-Depth-Alignment"] == "aligned_to_color"
        assert cv2.imdecode(np.frombuffer(depth, dtype=np.uint8), cv2.IMREAD_UNCHANGED).dtype == np.uint16
    finally:
        robot.disconnect()


def test_virtual_robot_starts_from_packaged_config(tmp_path, monkeypatch):
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    app = build_app("test_robot")
    with TestClient(app) as client:
        assert client.get("/v2/health").json() == {"ready": True, "error": None}
        manifest = client.post("/v2/discover").json()
        assert manifest["name"] == "test_robot"
        assert not manifest["capture"]
        assert client.post(
            "/v2/commands",
            json={"component": "arm/right", "operation": "gripper_target", "target": 0.4},
        ).json() == {"state": "accepted"}
        assert (
            client.get("/v2/observations", params={"component": "arm/right", "name": "gripper"}).json()["value"] == 0.4
        )
        assert (
            client.get(
                "/v2/streams", params={"component": "camera/left_wrist", "name": "frame", "channel": "color"}
            ).headers["content-type"]
            == "image/jpeg"
        )
