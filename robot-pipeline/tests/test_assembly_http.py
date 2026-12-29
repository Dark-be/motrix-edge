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

"""A base-only robot remains operable through the shared Edge HTTP client."""

import yaml
from fastapi.testclient import TestClient
from robot.base_robot import BaseRobot
from robot.controller.controller import Controller
from robot.controller.test_arm_controller import TestArmController as VirtualArm
from robot.sensor.sensor import Sensor
from server.assembly_server import create_assembly_app
from server.robot_server import build_app

from motrix_edge.adapter.assembly_client import AssemblyClient


class Base(Controller):
    KIND = "base"
    OPERATIONS = ("navigate_to_pose", "stop")
    OBSERVATIONS = ("map_pose", "navigation_status")

    def __init__(self):
        self.navigation_status = {"state": "idle"}

    def connect(self):
        pass

    def disconnect(self):
        pass

    def read(self, name):
        if name == "navigation_status":
            return self.navigation_status
        return {"frame_id": "map", "pose": {"x": 0.0, "y": 0.0, "theta": 0.0}, "valid": True}

    def execute(self, operation, target):
        if operation == "stop":
            self.navigation_status["state"] = "canceled"
        else:
            self.navigation_status = {"state": "running", "goal": target}
        return {"state": "accepted"}


class Camera(Sensor):
    KIND = "camera"
    STREAMS = {"frame": ("color",)}

    def connect(self):
        pass

    def disconnect(self):
        pass

    def read_stream(self, observation, channel):
        return b"jpeg-data", "image/jpeg", {"X-Timestamp-Ns": "123"}


def test_binary_observation_is_available_as_stream():
    robot = BaseRobot("camera")
    robot.sensors.__setitem__("camera/head", Camera())
    with TestClient(create_assembly_app(robot)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        manifest = http.post("/v2/discover").json()
        assert manifest["components"]["camera/head"]["observations"][0]["channels"] == ["color"]
        content, mime, headers = edge.read_stream("camera/head", "frame", "color")
        assert content == b"jpeg-data"
        assert mime == "image/jpeg"
        assert headers["x-timestamp-ns"] == "123"
        assert (
            http.get(
                "/v2/streams", params={"component": "camera/head", "name": "frame", "channel": "depth"}
            ).status_code
            == 422
        )


def test_base_only_http_discovery_and_navigation():
    robot = BaseRobot("mobile")
    robot.controllers.__setitem__("base", Base())
    with TestClient(create_assembly_app(robot)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        manifest = http.post("/v2/discover").json()
        assert set(manifest["components"]) == {"base"}
        assert manifest["capture"] is False
        assert http.post("/v1/capture/start").status_code == 404
        assert "qpos" not in str(manifest)
        assert edge.health()["ready"] is True
        assert edge.observe("base", "map_pose")["frame_id"] == "map"
        goal = {"map_id": "shelf", "floor": 1, "x": 1.0, "y": 0.0, "yaw": 0.0, "timeout_s": 10.0}
        assert edge.execute("base", "navigate_to_pose", goal) == {"state": "accepted"}
        assert edge.observe("base", "navigation_status")["goal"] == goal
        assert edge.execute("base", "stop", None) == {"state": "accepted"}
        assert edge.observe("base", "navigation_status")["state"] == "canceled"
        batch = http.post(
            "/v2/commands/batch",
            json={
                "commands": [
                    {"component": "base", "operation": "navigate_to_pose", "target": goal},
                    {"component": "base", "operation": "stop", "target": None},
                ]
            },
        )
        assert batch.status_code == 200
        assert batch.json()["state"] == "accepted"
        assert len(batch.json()["results"]) == 2
    assert not robot.ready


def test_reset_submits_configured_arm_target_without_moving_base():
    robot = BaseRobot(
        "mobile_arm",
        controllers={
            "arm": VirtualArm("arm", {"control": {"init_joint": [1, 0, 0, 0, 0, 0]}}),
            "base": Base(),
        },
    )
    with TestClient(create_assembly_app(robot, control_hz=0.01)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        assert edge.reset() == {"state": "accepted", "components": ["arm"]}
        assert robot.controllers["arm"]._target_joint.tolist() == [1, 0, 0, 0, 0, 0]
        assert robot.controllers["base"].navigation_status == {"state": "idle"}


def test_main_robot_server_selects_assembly_runtime(tmp_path, monkeypatch):
    root = tmp_path / "pipeline"
    config_dir = root / "config"
    config_dir.mkdir(parents=True)
    (config_dir / "mobile.yml").write_text(
        yaml.safe_dump(
            {
                "robot": {
                    "type": "rm_mobile",
                    "name": "mobile",
                    "controllers": {"base": {"driver": "water", "host": "192.0.2.1", "port": 31001}},
                },
                "runtime": {"control_hz": 30},
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(root))
    from robot.controller.water_base_controller import WaterBaseController

    monkeypatch.setattr(WaterBaseController, "connect", lambda self: None)
    with TestClient(build_app("mobile.yml")) as http:
        manifest = http.post("/v2/discover").json()
        assert manifest["name"] == "mobile"
        assert set(manifest["components"]) == {"base"}
