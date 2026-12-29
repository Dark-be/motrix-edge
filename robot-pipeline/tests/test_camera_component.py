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

"""Camera stream settings are applied by its component."""

import cv2
import numpy as np
import pytest
from robot.base_robot import BaseRobot
from robot.sensor.drivers.cv2 import Cv2Sensor
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor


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
    camera = RealsenseCameraSensor(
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
    robot = BaseRobot("camera-only")
    robot.sensors.__setitem__("camera/head", camera)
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


def test_camera_exposes_driver_intrinsics():
    payload = {
        "color": {
            "width": 640,
            "height": 480,
            "fx": 600.0,
            "fy": 601.0,
            "cx": 320.0,
            "cy": 240.0,
            "model": "brown_conrady",
            "coeffs": [0.0] * 5,
        },
        "depth": {
            "width": 640,
            "height": 480,
            "fx": 600.0,
            "fy": 601.0,
            "cx": 320.0,
            "cy": 240.0,
            "model": "brown_conrady",
            "coeffs": [0.0] * 5,
        },
        "depth_alignment": "aligned_to_color",
        "depth_intrinsics_source": "color",
    }

    class IntrinsicsDriver(Driver):
        def get_intrinsics(self):
            return payload

    camera = RealsenseCameraSensor(
        "camera/head",
        {
            "serial": "camera-123",
            "stream": {
                "color": {"width": 640, "height": 480, "fps": 30},
                "depth": {"width": 640, "height": 480, "fps": 30, "alignment": "aligned_to_color"},
            },
        },
        driver=IntrinsicsDriver(),
    )
    robot = BaseRobot("camera-only")
    robot.sensors.__setitem__("camera/head", camera)
    robot.connect()
    assert robot.observe("camera/head", "intrinsics") == payload
    robot.disconnect()


def test_camera_rejects_invalid_alignment():
    with pytest.raises(ValueError, match="depth alignment"):
        RealsenseCameraSensor(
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


def test_camera_stream_encodes_color_and_depth_with_metadata():
    class FrameDriver(Driver):
        def get_information(self):
            return {
                "color": np.full((2, 2, 3), [255, 0, 0], dtype=np.uint8),
                "depth": np.full((2, 2), 1234, dtype=np.uint16),
                "depth_scale_m": 0.0001,
                "timestamps_ns": {"color": 11, "depth": 12},
            }

    camera = RealsenseCameraSensor(
        "camera/head",
        {
            "serial": "camera-123",
            "stream": {
                "color": {"width": 2, "height": 2, "fps": 30},
                "depth": {"width": 2, "height": 2, "fps": 30, "alignment": "aligned_to_color"},
            },
        },
        driver=FrameDriver(),
    )
    robot = BaseRobot("camera-only")
    robot.sensors.__setitem__("camera/head", camera)
    robot.connect()
    color, color_type, color_headers = robot.observe_stream("camera/head", "frame", "color")
    depth, depth_type, depth_headers = robot.observe_stream("camera/head", "frame", "depth")
    assert color_type == "image/jpeg"
    assert color_headers["X-Timestamp-Ns"] == "11"
    assert cv2.imdecode(np.frombuffer(color, dtype=np.uint8), cv2.IMREAD_COLOR).shape == (2, 2, 3)
    assert depth_type == "image/png"
    assert depth_headers == {
        "X-Timestamp-Ns": "12",
        "X-Depth-Alignment": "aligned_to_color",
        "X-Depth-Encoding": "16UC1",
        "X-Depth-Scale-M": "0.0001",
        "X-Depth-Invalid-Value": "0",
    }
    assert np.all(cv2.imdecode(np.frombuffer(depth, dtype=np.uint8), cv2.IMREAD_UNCHANGED) == 1234)
    robot.disconnect()


def test_cv2_fallback_releases_first_capture_and_keeps_fractional_fps(monkeypatch):
    captures = []

    class Capture:
        def __init__(self, opened):
            self.opened = opened
            self.released = False
            self.settings = {}

        def isOpened(self):
            return self.opened

        def release(self):
            self.released = True

        def set(self, key, value):
            self.settings[key] = value

    def open_capture(*args):
        capture = Capture(opened=len(captures) > 0)
        captures.append(capture)
        return capture

    monkeypatch.setattr(cv2, "VideoCapture", open_capture)
    sensor = Cv2Sensor("camera")
    sensor.connect("/dev/video0", fps=0.5)
    assert captures[0].released
    assert captures[1].settings[cv2.CAP_PROP_FPS] == 0.5
    sensor.disconnect()


def test_realsense_encoding_failure_is_reported(monkeypatch):
    class FrameDriver(Driver):
        def get_information(self):
            return {"color": np.zeros((2, 2, 3), dtype=np.uint8)}

    camera = RealsenseCameraSensor(
        "camera/head",
        {"serial": "camera-123", "stream": {"color": {"width": 2, "height": 2, "fps": 30}}},
        driver=FrameDriver(),
    )
    monkeypatch.setattr(cv2, "imencode", lambda *args: (False, None))
    with pytest.raises(RuntimeError, match="encoding failed"):
        camera.read_stream("frame", "color")


def test_realsense_driver_reads_actual_device_depth_scale():
    rs = pytest.importorskip("pyrealsense2")
    from types import SimpleNamespace

    from robot.sensor.drivers.realsense import RealsenseSensor

    intr = SimpleNamespace(width=4, height=4, fx=4, fy=4, ppx=2, ppy=2, model=rs.distortion.none, coeffs=[0] * 5)
    stream = SimpleNamespace(get_intrinsics=lambda: intr)
    stream.as_video_stream_profile = lambda: stream
    sensor = SimpleNamespace(get_depth_scale=lambda: 0.0001)
    profile = SimpleNamespace(
        get_stream=lambda _: stream, get_device=lambda: SimpleNamespace(first_depth_sensor=lambda: sensor)
    )
    driver = RealsenseSensor("fake")
    driver.enable_depth = True
    driver.depth_alignment = "aligned_to_color"
    result = driver._read_intrinsics(profile)
    assert result["depth_scale_m"] == 0.0001
    assert result["depth"] == result["color"]
