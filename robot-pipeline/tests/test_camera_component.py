"""Camera stream settings are applied by its component."""

import pytest
from robot.assembly import RobotAssembly
from robot.camera_component import RealsenseCameraComponent


class Driver:
    def __init__(self):
        self.options = None

    def connect(self, **kwargs):
        self.options = kwargs

    def disconnect(self):
        pass

    def get_information(self):
        return {"color": b"rgb", "depth": b"depth"}


def test_camera_owns_depth_alignment_resolution_and_fps():
    driver = Driver()
    camera = RealsenseCameraComponent(
        "camera/head",
        {
            "driver": "realsense",
            "serial": "camera-123",
            "stream": {
                "color": {"width": 848, "height": 480, "fps": 30},
                "depth": {"width": 640, "height": 480, "fps": 15, "alignment": "aligned_to_color"},
            },
        },
        driver=driver,
    )
    robot = RobotAssembly("camera-only")
    robot.add_sensor("camera/head", camera)
    robot.connect()
    assert driver.options == {
        "device": "camera-123",
        "pixel_format": "raw",
        "color_size": (848, 480),
        "color_fps": 30,
        "enable_depth": True,
        "depth_size": (640, 480),
        "depth_fps": 15,
        "depth_alignment": "aligned_to_color",
    }
    assert robot.observe("camera/head", "frame")["depth"] == b"depth"
    robot.disconnect()


def test_camera_rejects_invalid_alignment():
    with pytest.raises(ValueError, match="depth alignment"):
        RealsenseCameraComponent(
            "camera/head",
            {
                "serial": "camera-123",
                "stream": {
                    "color": {"width": 640, "height": 480, "fps": 30},
                    "depth": {"width": 640, "height": 480, "fps": 30, "alignment": "unknown"},
                },
            },
            driver=Driver(),
        )
