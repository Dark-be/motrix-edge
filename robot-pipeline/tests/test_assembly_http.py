"""A base-only robot remains operable through the shared Edge HTTP client."""

import yaml
from fastapi.testclient import TestClient
from robot.assembly import Component, Observation, Operation
from robot.base_robot import BaseRobot
from server.assembly_server import create_assembly_app
from server.robot_server import build_app

from motrix_edge.adapter.assembly_client import AssemblyClient


class Base(Component):
    KIND = "base"
    OPERATIONS = (Operation("navigate_to_pose", task=True, cancellable=True),)
    OBSERVATIONS = (Observation("map_pose", frame_id="map"),)

    def __init__(self):
        self.task = None

    def read(self, name):
        return {"frame_id": "map", "pose": {"x": 0.0, "y": 0.0, "theta": 0.0}, "valid": True}

    def execute(self, operation, target):
        self.task = {"task_id": "nav-1", "state": "accepted", "goal": target}
        return self.task

    def task_status(self, task_id):
        return self.task

    def cancel(self, task_id):
        self.task["state"] = "canceled"
        return self.task


class Recorder:
    def __init__(self):
        self.meta = None

    def start(self, meta):
        self.meta = meta

    def end(self):
        return {"episodes": 1}

    def cancel(self):
        self.meta = None


class Camera(Component):
    KIND = "camera"
    OBSERVATIONS = (Observation("frame", transport="stream", channels=("color",)),)

    def read_stream(self, observation, channel):
        return b"jpeg-data", "image/jpeg", {"X-Timestamp-Ns": "123"}


def test_binary_observation_is_available_as_stream():
    robot = BaseRobot("camera")
    robot.add_sensor("camera/head", Camera())
    with TestClient(create_assembly_app(robot)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        manifest = edge.discover()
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


def test_base_only_http_discovery_navigation_and_robot_recording():
    recorder = Recorder()
    robot = BaseRobot("mobile", recorder=recorder)
    robot.add_controller("base", Base())
    with TestClient(create_assembly_app(robot)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        manifest = edge.discover()
        assert set(manifest["components"]) == {"base"}
        assert "qpos" not in str(manifest)
        assert edge.health()["ready"] is True
        assert edge.observe("base", "map_pose")["frame_id"] == "map"
        goal = {"map_id": "shelf", "floor": 1, "x": 1.0, "y": 0.0, "yaw": 0.0, "timeout_s": 10.0}
        task = edge.execute("base", "navigate_to_pose", goal)
        assert edge.task_status("base", task["task_id"])["goal"] == goal
        assert edge.cancel("base", task["task_id"])["state"] == "canceled"
        edge.recording_start({"operator": "demo"})
        assert recorder.meta == {"operator": "demo"}
        assert edge.recording_end()["result"] == {"episodes": 1}
    assert not robot.ready


def test_main_robot_server_selects_assembly_runtime(tmp_path, monkeypatch):
    root = tmp_path / "pipeline"
    config_dir = root / "config"
    config_dir.mkdir(parents=True)
    (config_dir / "mobile.yml").write_text(
        yaml.safe_dump(
            {
                "robot": {
                    "type": "assembly",
                    "name": "mobile",
                    "controllers": {"base": {"driver": "water", "host": "192.0.2.1", "port": 31001}},
                },
                "runtime": {"control_hz": 30},
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(root))
    from robot.navigation.water import WaterBaseComponent

    monkeypatch.setattr(WaterBaseComponent, "connect", lambda self: None)
    with TestClient(build_app("mobile.yml")) as http:
        manifest = http.post("/v2/discover").json()
        assert manifest["name"] == "mobile"
        assert set(manifest["components"]) == {"base"}
