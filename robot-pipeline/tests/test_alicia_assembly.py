"""Alicia leaders and USB cameras use the same assembly contract as Piper followers."""

from pathlib import Path

import numpy as np
import pytest
import yaml
from config import deep_merge
from robot import build_robot
from robot.controller.alicia_teach_controller import AliciaTeachController
from robot.sensor.cv2_camera_sensor import Cv2CameraSensor


class AliciaDriver:
    def __init__(self):
        self.options = None

    def connect(self, **options):
        self.options = options

    def disconnect(self):
        pass

    def get_joint(self):
        return np.zeros(6)

    def get_gripper(self):
        return 0.5


class FakeAlicia(AliciaTeachController):
    def __init__(self, name, config, driver):
        super().__init__(name, config)
        self.fake = driver

    def connect(self):
        self.fake.connect(port=self.port, collect_frequency_hz=self.collect_frequency_hz)

    def disconnect(self):
        self.fake.disconnect()

    def get_joint(self):
        return self.fake.get_joint()

    def get_gripper(self):
        return self.fake.get_gripper()


class CameraDriver:
    def __init__(self):
        self.options = None

    def connect(self, **options):
        self.options = options

    def disconnect(self):
        pass

    def get_information(self):
        return {"color": np.zeros((2, 2, 3), dtype=np.uint8), "timestamp_ns": 123}


def test_alicia_and_usb_camera_components_without_hardware():
    leader_driver, camera_driver = AliciaDriver(), CameraDriver()
    leader = FakeAlicia("master/left", {"port": "/dev/ttyUSB0", "read_hz": 20}, driver=leader_driver)
    camera = Cv2CameraSensor(
        "camera/wrist",
        {"device": "/dev/video0", "stream": {"width": 2, "height": 2, "fps": 15}},
        driver=camera_driver,
    )
    leader.connect()
    camera.connect()
    assert leader_driver.options == {"port": "/dev/ttyUSB0", "collect_frequency_hz": 20.0}
    assert camera_driver.options["device"] == "/dev/video0"
    assert leader.read("joint").shape == (6,)
    assert camera.read_stream("frame", "color")[1:] == ("image/jpeg", {"X-Timestamp-Ns": "123"})
    assert leader.manifest()["operations"] == []
    leader.disconnect()
    camera.disconnect()


def test_dual_alicia_example_requires_machine_profile_ports():
    path = Path(__file__).resolve().parents[1] / "src" / "config" / "dual_alicia_piper_assembly.yml"
    model = yaml.safe_load(path.read_text(encoding="utf-8"))["robot"]
    with pytest.raises(ValueError, match="nonempty port"):
        build_robot(model)
    profile = {
        "controllers": {"master/left": {"port": "/dev/ttyUSB0"}, "master/right": {"port": "/dev/ttyUSB1"}},
        "sensors": {
            "camera/head": {"serial": "head-serial"},
            "camera/left_wrist": {"device": "/dev/video0"},
            "camera/right_wrist": {"device": "/dev/video2"},
        },
    }
    robot = build_robot(deep_merge(model, profile))
    assert "recording" not in robot.manifest()
    assert robot.manifest()["compositions"][0]["name"] == "teleop"
    assert robot.controllers["master/left"].port == "/dev/ttyUSB0"
    assert robot.sensors["camera/right_wrist"].device == "/dev/video2"
