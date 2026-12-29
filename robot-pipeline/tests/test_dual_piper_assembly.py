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

"""Dual Piper owns leader mapping and the standard MCAP capture mapping."""

import json
import time

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient
from mcap_ros2.reader import read_ros2_messages
from robot.composition.teleop_capture import TeleopMcapCapture
from robot.controller.piper_controller import PiperController
from robot.sensor.sensor import Sensor
from robot.teleop_robot import TeleopRobot
from server.assembly_server import create_assembly_app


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

    @property
    def control_detail(self):
        return {"mode": "mit", "role": "follower"}


class FakePiper(PiperController):
    def __init__(self, name, config, driver):
        super().__init__(name, config)
        self.fake = driver

    def connect(self):
        self.fake.connect()

    def disconnect(self):
        self.fake.disconnect()

    def get_joint(self):
        return self.fake.get_joint()

    def get_gripper(self):
        return self.fake.get_gripper()

    def set_joint(self, value):
        return self.fake.set_joint(value)

    def set_gripper(self, value):
        self.fake.set_gripper(value)


class Camera(Sensor):
    KIND = "camera"
    STREAMS = {"frame": ("color",)}
    color_fps = 30

    def connect(self):
        pass

    def disconnect(self):
        pass

    def read_stream(self, observation, channel):
        ok, image = cv2.imencode(".jpg", np.zeros((8, 8, 3), dtype=np.uint8))
        assert ok
        return image.tobytes(), "image/jpeg", {}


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
        "type": "dual_piper",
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
    model = config()
    controllers = {
        name: FakePiper(name, section, driver=drivers[name]) for name, section in model["controllers"].items()
    }
    robot = TeleopRobot(model["name"], model["teleop"], controllers=controllers)
    robot.validate_composition()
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
        robot = TeleopRobot(
            model["name"],
            model["teleop"],
            controllers={
                name: FakePiper(name, section, driver=Driver([0] * 6)) for name, section in model["controllers"].items()
            },
        )
        robot.validate_composition()


def test_dual_arm_capture_uses_standard_mcap_and_episode_api(tmp_path):
    robot, _ = build()
    for name in ("camera/head", "camera/left_wrist", "camera/right_wrist"):
        robot.sensors.__setitem__(name, Camera())
    robot.capture = TeleopMcapCapture(robot, {"type": "act_mcap", "save_dir": str(tmp_path)})
    with TestClient(create_assembly_app(robot)) as http:
        assert http.post("/v2/discover").json()["capture"] is True
        assert http.post("/v1/capture/sync", json={"meta": {"operator": "tester"}}).status_code == 200
        assert http.post("/v1/capture/start").status_code == 200
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            accepted = http.get("/v1/capture/status").json()["recording"]["accepted"]
            if accepted.get("state", 0) and all(accepted.get(f"image:{name}", 0) for name in robot.sensors):
                break
            time.sleep(0.01)
        assert accepted.get("state", 0) > 0
        assert all(accepted.get(f"image:{name}", 0) > 0 for name in robot.sensors)
        assert http.post("/v1/capture/end").status_code == 200
        assert http.get("/v1/capture/status").json()["running"] is False
        assert http.post("/v1/capture/end").status_code == 409
        assert http.post("/v1/capture/start").status_code == 200
        assert http.post("/v1/capture/cancel").status_code == 200

    paths = list(tmp_path.glob("*.mcap"))
    assert len(paths) == 1
    assert list(tmp_path.glob("*.json")) == [paths[0].with_suffix(".json")]
    metadata = json.loads(paths[0].with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["schema_version"] == 1
    assert metadata["task"]["operator"] == "tester"
    assert len(metadata["vector_layout"]["dims"]) == 14
    assert set(metadata["control"]) == {"left", "right"}
    assert {message.channel.topic for message in read_ros2_messages(paths[0])} == {
        "observations/qpos",
        "action",
        "observations/images/cam_head",
        "observations/images/cam_left_wrist",
        "observations/images/cam_right_wrist",
    }


def test_single_arm_capture_keeps_standard_state_and_action_topics(tmp_path):
    leader = FakePiper(
        "master",
        {"port": "can0", "role": "leader", "control": {"max_joint_speed_rad_s": 1.0}},
        driver=Driver([0] * 6),
    )
    follower = FakePiper(
        "arm",
        {"port": "can1", "control": {"max_joint_speed_rad_s": 1.0}},
        driver=Driver([0] * 6),
    )
    robot = TeleopRobot("single", {"pairs": {"master": "arm"}}, controllers={"master": leader, "arm": follower})
    robot.capture = TeleopMcapCapture(robot, {"type": "act_mcap", "save_dir": str(tmp_path)}, robot_type="single_piper")
    with TestClient(create_assembly_app(robot)) as http:
        assert http.post("/v1/capture/start").status_code == 200
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if http.get("/v1/capture/status").json()["recording"]["accepted"].get("state", 0):
                break
            time.sleep(0.01)
        assert http.post("/v1/capture/end").status_code == 200
    paths = list(tmp_path.glob("*.mcap"))
    assert len(paths) == 1
    assert {message.channel.topic for message in read_ros2_messages(paths[0])} == {"observations/qpos", "action"}
    metadata = json.loads(paths[0].with_suffix(".json").read_text(encoding="utf-8"))
    assert len(metadata["vector_layout"]["dims"]) == 7
