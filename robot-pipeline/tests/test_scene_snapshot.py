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

"""Synchronized scene snapshots, hand-eye calibration, and coordinate transforms."""

import base64
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from config import deep_merge
from robot import build_robot
from robot.calibration.frames import load_frames
from robot.composition.scene_snapshot import SceneSnapshot
from robot.kinematics.transforms import (
    back_project_pixel,
    pose7_to_transform,
    rpy_to_matrix,
    transform_point,
)
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor

ROOT = Path(__file__).resolve().parents[1]
CALIBRATION = ROOT / "src" / "config" / "calibration" / "single_rm_mobile_frames.json"


def _intrinsics():
    return {
        "color": {
            "width": 4,
            "height": 4,
            "fx": 4.0,
            "fy": 4.0,
            "cx": 2.0,
            "cy": 2.0,
            "model": "brown_conrady",
            "coeffs": [0.0] * 5,
        },
        "depth": {
            "width": 4,
            "height": 4,
            "fx": 4.0,
            "fy": 4.0,
            "cx": 2.0,
            "cy": 2.0,
            "model": "brown_conrady",
            "coeffs": [0.0] * 5,
        },
        "depth_alignment": "aligned_to_color",
        "depth_intrinsics_source": "color",
        "depth_scale_m": 0.001,
    }


class SnapshotCameraDriver:
    def __init__(self):
        self.options = None
        self.information_calls = 0

    def connect(self, **kwargs):
        self.options = kwargs

    def disconnect(self):
        pass

    def get_intrinsics(self):
        return _intrinsics()

    def get_information(self):
        self.information_calls += 1
        color = np.zeros((4, 4, 3), dtype=np.uint8)
        color[..., 0] = 255
        depth = np.full((4, 4), 1000, dtype=np.uint16)
        return {
            "color": color,
            "depth": depth,
            "timestamps_ns": {"color": 1_000_000_000, "depth": 1_001_000_000},
        }


class FakeArm:
    name = "arm"

    def __init__(self, transform=None):
        self.joint = np.zeros(6, dtype=np.float64)
        self.transform = np.eye(4) if transform is None else np.asarray(transform, dtype=np.float64)

    def read(self, observation):
        if observation == "joint":
            return self.joint.copy()
        if observation == "pose":
            return np.zeros(6, dtype=np.float64)
        raise AssertionError(observation)

    def flange_transform(self, joint=None):
        if joint is not None:
            assert np.allclose(joint, self.joint)
        return self.transform.copy()

    def tcp_offset_transform(self):
        offset = np.eye(4)
        offset[2, 3] = 0.20
        return offset


class FakeBase:
    name = "base"

    def __init__(self):
        self.map_pose = {
            "frame_id": "map",
            "pose": {"x": 1.0, "y": 2.0, "theta": 0.25},
            "valid": True,
            "move_status": "succeeded",
            "estop_state": False,
        }

    def read(self, observation):
        if observation == "map_pose":
            return dict(self.map_pose)
        raise AssertionError(observation)


def _camera(driver=None):
    driver = driver or SnapshotCameraDriver()
    camera = RealsenseCameraSensor(
        "camera/wrist",
        {
            "serial": "camera-123",
            "stream": {
                "color": {"width": 4, "height": 4, "fps": 30},
                "depth": {"width": 4, "height": 4, "fps": 30, "alignment": "aligned_to_color"},
            },
        },
        driver=driver,
    )
    camera.connect()
    return camera, driver


def test_shipped_calibration_loads_and_exposes_wrist_transform():
    calibration = load_frames(CALIBRATION)
    assert calibration.version == 1
    assert calibration.world == "arm_base"
    assert calibration.rpy_order == "zyx"
    assert calibration.length_unit == "m"
    assert calibration.angle_unit == "rad"
    assert calibration.calibrated_at == "2026-12-17T12:43:54"
    assert calibration.tool == "handeye_playback_20261217_124354"
    assert np.array_equal(calibration.arm_transform("arm"), np.eye(4))
    T_flange_cam = calibration.flange_camera("cam_wrist")
    assert T_flange_cam.shape == (4, 4)
    assert np.allclose(T_flange_cam[:3, 3], [-0.100261, 0.011051, 0.029909], atol=1e-6)
    assert calibration.camera_metadata("cam_wrist")["mount"] == "wrist"


@pytest.mark.parametrize(
    ("field", "value", "match"),
    [
        ("rpy_order", "xyz", "rpy_order"),
        ("length_unit", "mm", "length_unit"),
        ("angle_unit", "deg", "angle_unit"),
    ],
)
def test_frames_rejects_unsupported_units_or_rpy_order(tmp_path, field, value, match):
    payload = json.loads(CALIBRATION.read_text(encoding="utf-8"))
    payload[field] = value
    path = tmp_path / "frames.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError, match=match):
        load_frames(path)


def test_frames_rejects_bad_transform_shape(tmp_path):
    payload = json.loads(CALIBRATION.read_text(encoding="utf-8"))
    payload["cameras"]["cam_wrist"]["T_flange_cam"] = [1.0, 0.0, 0.0]
    path = tmp_path / "frames.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError, match="16 values"):
        load_frames(path)


def test_transform_helpers_and_pixel_backprojection():
    T = pose7_to_transform(np.array([1.0, 2.0, 3.0, 0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)]))
    assert np.allclose(T[:3, 3], [1.0, 2.0, 3.0])
    assert np.allclose(T[:3, :3], rpy_to_matrix(np.array([0.0, 0.0, np.pi / 2])))
    point = transform_point(T, np.array([1.0, 0.0, 0.0]))
    assert np.allclose(point, [1.0, 3.0, 3.0], atol=1e-9)
    point_camera = back_project_pixel(4.0, 2.0, 2.0, {"fx": 4.0, "fy": 4.0, "cx": 2.0, "cy": 2.0})
    assert np.allclose(point_camera, [1.0, 0.0, 2.0])
    with pytest.raises(ValueError, match="depth_m"):
        back_project_pixel(1.0, 1.0, 0.0, {"fx": 4.0, "fy": 4.0, "cx": 2.0, "cy": 2.0})


def test_scene_snapshot_contains_one_frame_handeye_and_base_pose():
    camera, driver = _camera()
    calibration = load_frames(CALIBRATION)
    T_arm_flange = np.eye(4)
    T_arm_flange[:3, 3] = [0.2, 0.3, 0.4]
    scene = SceneSnapshot(
        "scene",
        arm=FakeArm(T_arm_flange),
        base=FakeBase(),
        camera=camera,
        calibration=calibration,
        camera_name="cam_wrist",
    )
    scene.connect()
    snapshot = scene.read("snapshot")
    assert driver.information_calls == 1

    color = cv2.imdecode(
        np.frombuffer(base64.b64decode(snapshot["images"]["color"]["data_base64"]), dtype=np.uint8),
        cv2.IMREAD_COLOR,
    )
    depth = cv2.imdecode(
        np.frombuffer(base64.b64decode(snapshot["images"]["depth"]["data_base64"]), dtype=np.uint8),
        cv2.IMREAD_UNCHANGED,
    )
    assert color.shape == (4, 4, 3)
    assert depth.dtype == np.uint16 and depth.shape == (4, 4)
    assert np.all(depth == 1000)
    assert snapshot["camera"]["intrinsics"] == _intrinsics()
    assert snapshot["images"]["depth"]["depth_alignment"] == "aligned_to_color"
    assert snapshot["sync"]["color_depth_delta_ns"] == 1_000_000
    assert snapshot["sync"]["arm_moved_during_capture"] is False
    assert snapshot["base"]["map_pose"]["pose"]["x"] == 1.0
    expected_arm_cam = T_arm_flange @ calibration.flange_camera("cam_wrist")
    expected_flange_tcp = np.eye(4)
    expected_flange_tcp[2, 3] = 0.20
    assert np.allclose(np.asarray(snapshot["calibration"]["T_flange_cam"]), calibration.flange_camera("cam_wrist"))
    assert np.allclose(np.asarray(snapshot["calibration"]["T_arm_cam"]), expected_arm_cam)
    assert np.allclose(np.asarray(snapshot["arm"]["T_arm_flange"]), T_arm_flange)
    assert np.allclose(np.asarray(snapshot["arm"]["T_flange_tcp"]), expected_flange_tcp)
    assert np.allclose(np.asarray(snapshot["arm"]["T_arm_tcp"]), T_arm_flange @ expected_flange_tcp)


def test_single_rm_mobile_wires_scene_sensor_from_config():
    model = yaml.safe_load((ROOT / "src" / "config" / "single_rm_mobile.yml").read_text(encoding="utf-8"))["robot"]
    profile = {
        "controllers": {
            "arm": {"host": "192.0.2.10"},
            "base": {"host": "192.0.2.11"},
        },
        "sensors": {
            "camera/wrist": {
                "serial": "camera-123",
                "stream": {
                    "color": {"width": 4, "height": 4, "fps": 30},
                    "depth": {"width": 4, "height": 4, "fps": 30, "alignment": "aligned_to_color"},
                },
            }
        },
        "scene": {
            "camera": "camera/wrist",
            "camera_name": "cam_wrist",
            "frames": "calibration/single_rm_mobile_frames.json",
        },
    }
    robot = build_robot(deep_merge(model, profile))
    manifest = robot.manifest()
    assert "scene" in robot.sensors
    assert manifest["components"]["scene"]["observations"] == [{"name": "snapshot"}]
    assert manifest["components"]["camera/wrist"]["observations"][0]["name"] == "intrinsics"
    assert manifest["components"]["camera/wrist"]["observations"][1]["channels"] == ["color", "depth"]
    assert robot.sensors["scene"].calibration.world == "arm_base"


def _model_with_calibration():
    model = yaml.safe_load((ROOT / "src" / "config" / "single_rm_mobile.yml").read_text())["robot"]
    model["controllers"]["arm"]["host"] = "192.0.2.10"
    model["controllers"]["base"]["host"] = "192.0.2.11"
    return model


def test_static_tool_camera_calibration_does_not_require_live_camera_or_scene():
    model = _model_with_calibration()
    robot = build_robot(model)
    arm = robot.controllers["arm"]
    assert set(robot.sensors) == {"map_tracking"}
    assert np.allclose(arm._tool_camera_transform, load_frames(CALIBRATION).flange_camera("cam_wrist"))
    assert np.allclose(arm._gravity_down_arm, [-1, 0, 0])
    assert arm._target_joint is None  # Loading static geometry never starts motion.


def test_tool_camera_calibration_uses_local_flange_transform_in_any_world(tmp_path, monkeypatch):
    payload = json.loads(CALIBRATION.read_text())
    payload["world"] = "base"
    transform = np.eye(4)
    transform[:3, :3] = rpy_to_matrix([0.3, 0.5, -0.2])
    transform[:3, 3] = [0.1, 0.2, 0.3]
    payload["arms"]["arm"]["T_world_base"] = transform.tolist()
    path = tmp_path / "frames.json"
    path.write_text(json.dumps(payload))
    model = _model_with_calibration()
    (tmp_path / "config").mkdir()
    path.rename(tmp_path / "config" / path.name)
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    model["calibration"]["frames"] = path.name
    model["calibration"]["gravity_down_arm"] = [0, 0, -2]
    arm = build_robot(model).controllers["arm"]
    assert np.allclose(arm._tool_camera_transform, load_frames(CALIBRATION).flange_camera("cam_wrist"))
    assert np.allclose(arm._gravity_down_arm, [0, 0, -1])


def test_tool_camera_calibration_rejects_another_arm(tmp_path, monkeypatch):
    payload = json.loads(CALIBRATION.read_text())
    payload["arms"]["other"] = payload["arms"]["arm"]
    payload["cameras"]["cam_wrist"]["arm"] = "other"
    path = tmp_path / "frames.json"
    path.write_text(json.dumps(payload))
    model = _model_with_calibration()
    (tmp_path / "config").mkdir()
    path.rename(tmp_path / "config" / path.name)
    monkeypatch.setenv("MOTRIX_ROBOT_PIPELINE_DIR", str(tmp_path))
    model["calibration"]["frames"] = path.name
    with pytest.raises(ValueError, match="mounted on arm"):
        build_robot(model)


@pytest.mark.parametrize("gravity", [None, [0, 0, 0], [0, 1], [float("nan"), 0, 1]])
def test_static_calibration_rejects_missing_or_invalid_gravity(gravity):
    model = _model_with_calibration()
    model["calibration"]["gravity_down_arm"] = gravity
    with pytest.raises(ValueError, match="gravity_down_arm"):
        build_robot(model)


def test_scene_and_arm_reject_conflicting_calibration_sources():
    model = _model_with_calibration()
    model["scene"] = {"frames": "another_camera.json"}
    with pytest.raises(ValueError, match="calibration sources disagree"):
        build_robot(model)


def test_static_calibration_can_be_disabled_but_scene_needs_it():
    model = _model_with_calibration()
    model["calibration"] = None
    robot = build_robot(model)
    assert robot.controllers["arm"]._tool_camera_transform is None
    model["scene"] = {"camera": "camera/wrist"}
    with pytest.raises(ValueError, match="requires robot.calibration"):
        build_robot(model)


def _scene_for_pixels():
    camera, driver = _camera()
    scene = SceneSnapshot(
        "scene",
        arm=FakeArm(),
        base=FakeBase(),
        camera=camera,
        calibration=load_frames(CALIBRATION),
        camera_name="cam_wrist",
    )
    scene.connect()
    return scene, driver


def test_pixel_query_uses_cached_depth_scale_and_pose():
    scene, driver = _scene_for_pixels()
    snapshot = scene.read("snapshot")
    request = {"snapshot_id": snapshot["snapshot_id"], "u": 3, "v": 2, "frame": "camera"}
    result = scene.pixel_to_point(request)
    np.testing.assert_allclose(result["point"], [0.25, 0, 1])
    expected = transform_point(np.array(snapshot["calibration"]["T_arm_cam"]), result["point"])
    scene.arm.transform[:3, 3] = [10, 20, 30]
    # Mutating the public result cannot alter the stored frame calibration.
    snapshot["calibration"]["T_arm_cam"][0][3] = -999
    snapshot["camera"]["intrinsics"]["depth_scale_m"] = 10
    np.testing.assert_allclose(scene.pixel_to_point({**request, "frame": "arm_base"})["point"], expected)
    assert driver.information_calls == 1
    scene.disconnect()
    scene.connect()
    with pytest.raises(ValueError, match="expired"):
        scene.pixel_to_point(request)


@pytest.mark.parametrize(
    "change,error",
    [
        ({"u": -1}, "outside"),
        ({"v": 4}, "outside"),
        ({"u": True}, "integer"),
        ({"frame": "map"}, "frame"),
        ({"snapshot_id": "missing"}, "expired"),
    ],
)
def test_pixel_query_rejects_bad_requests(change, error):
    scene, _ = _scene_for_pixels()
    snapshot = scene.read("snapshot")
    with pytest.raises(ValueError, match=error):
        scene.pixel_to_point({"snapshot_id": snapshot["snapshot_id"], "u": 2, "v": 2, "frame": "camera", **change})


def test_pixel_query_invalid_depth_alignment_expiry_and_eviction(monkeypatch):
    scene, driver = _scene_for_pixels()
    original = driver.get_information

    def invalid():
        frame = original()
        frame["depth"][2, 2] = 0
        return frame

    monkeypatch.setattr(driver, "get_information", invalid)
    snapshot = scene.read("snapshot")
    request = {"snapshot_id": snapshot["snapshot_id"], "u": 2, "v": 2, "frame": "camera"}
    with pytest.raises(ValueError, match="invalid depth"):
        scene.pixel_to_point(request)
    scene.camera.depth_alignment = "raw"
    raw = scene.read("snapshot")
    with pytest.raises(ValueError, match="aligned_to_color"):
        scene.pixel_to_point({**request, "snapshot_id": raw["snapshot_id"]})
    for _ in range(scene.CACHE_SIZE):
        scene.read("snapshot")
    with pytest.raises(ValueError, match="expired"):
        scene.pixel_to_point(request)
    latest = scene.read("snapshot")
    monkeypatch.setattr("robot.composition.scene_snapshot.time.monotonic", lambda: 1e30)
    with pytest.raises(ValueError, match="expired"):
        scene.pixel_to_point({**request, "snapshot_id": latest["snapshot_id"]})


@pytest.mark.parametrize(
    "field,value,error",
    [
        ("depth_scale_m", None, "depth_scale"),
        ("depth_scale_m", float("nan"), "depth_scale"),
        ("model", "ftheta", "unsupported distortion"),
    ],
)
def test_pixel_query_rejects_unusable_calibration(monkeypatch, field, value, error):
    scene, driver = _scene_for_pixels()
    intrinsics = _intrinsics()
    if field == "model":
        intrinsics["color"][field] = value
    else:
        intrinsics[field] = value
    monkeypatch.setattr(driver, "get_intrinsics", lambda: intrinsics)
    snapshot = scene.read("snapshot")
    with pytest.raises(ValueError, match=error):
        scene.pixel_to_point({"snapshot_id": snapshot["snapshot_id"], "u": 2, "v": 2, "frame": "camera"})


def test_pixel_query_accepts_inverse_brown_conrady_with_zero_coefficients(monkeypatch):
    scene, driver = _scene_for_pixels()
    intrinsics = _intrinsics()
    intrinsics["color"]["model"] = "inverse_brown_conrady"
    monkeypatch.setattr(driver, "get_intrinsics", lambda: intrinsics)
    snapshot = scene.read("snapshot")
    result = scene.pixel_to_point({"snapshot_id": snapshot["snapshot_id"], "u": 3, "v": 2, "frame": "camera"})
    np.testing.assert_allclose(result["point"], [0.25, 0.0, 1.0])


def test_pixel_query_deprojects_inverse_brown_conrady(monkeypatch):
    scene, driver = _scene_for_pixels()
    intrinsics = _intrinsics()
    intrinsics["color"].update({"model": "inverse_brown_conrady", "coeffs": [0.1, -0.05, 0.002, -0.003, 0.01]})
    monkeypatch.setattr(driver, "get_intrinsics", lambda: intrinsics)
    snapshot = scene.read("snapshot")
    result = scene.pixel_to_point({"snapshot_id": snapshot["snapshot_id"], "u": 3, "v": 2, "frame": "camera"})
    np.testing.assert_allclose(
        result["point"], [0.24906520545482635, -0.00012351115583442152, 1.0], rtol=1e-6, atol=1e-9
    )


def test_hardware_assembly_exposes_same_pixel_command_over_http(monkeypatch):
    from fastapi.testclient import TestClient
    from server.assembly_server import create_assembly_app

    from motrix_edge.adapter.assembly_client import AssemblyClient

    model = _model_with_calibration()
    model["sensors"] = {
        "camera/wrist": {
            "serial": "fake-camera",
            "stream": {
                "color": {"width": 4, "height": 4, "fps": 30},
                "depth": {"width": 4, "height": 4, "fps": 30, "alignment": "aligned_to_color"},
            },
        }
    }
    model["scene"] = {"camera": "camera/wrist"}
    robot = build_robot(model)
    scene, _ = _scene_for_pixels()
    robot.sensors["scene"] = scene
    robot.ready = True
    monkeypatch.setattr(robot, "tick", lambda dt: None)
    monkeypatch.setattr(robot, "disconnect", lambda: scene.disconnect())
    with TestClient(create_assembly_app(robot, control_hz=50)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        snapshot = edge.observe("scene", "snapshot")
        point = edge.execute(
            "robot", "pixel_to_point", {"snapshot_id": snapshot["snapshot_id"], "u": 2, "v": 2, "frame": "camera"}
        )
        assert point["point"] == [0, 0, 1]
        assert {"name": "pixel_to_point"} in robot.manifest()["compositions"]


def test_pixel_query_rejects_arm_motion_and_timestamp_skew(monkeypatch):
    scene, driver = _scene_for_pixels()
    read_frame = driver.get_information

    def moving_frame():
        scene.arm.joint += 0.1
        return read_frame()

    monkeypatch.setattr(driver, "get_information", moving_frame)
    snapshot = scene.read("snapshot")
    request = {"snapshot_id": snapshot["snapshot_id"], "u": 2, "v": 2, "frame": "camera"}
    with pytest.raises(ValueError, match="arm moved"):
        scene.pixel_to_point(request)

    def skewed_frame():
        frame = read_frame()
        frame["timestamps_ns"]["depth"] += 100_000_000
        return frame

    monkeypatch.setattr(driver, "get_information", skewed_frame)
    snapshot = scene.read("snapshot")
    with pytest.raises(ValueError, match="timestamps"):
        scene.pixel_to_point({**request, "snapshot_id": snapshot["snapshot_id"]})


def test_pixel_query_uses_nonmillimetre_device_scale(monkeypatch):
    scene, driver = _scene_for_pixels()
    intrinsics = _intrinsics()
    intrinsics["depth_scale_m"] = 0.0001
    monkeypatch.setattr(driver, "get_intrinsics", lambda: intrinsics)
    snapshot = scene.read("snapshot")
    result = scene.pixel_to_point({"snapshot_id": snapshot["snapshot_id"], "u": 2, "v": 2, "frame": "camera"})
    assert result["point"] == [0, 0, 0.1]


@pytest.mark.parametrize("sparse", [False, True])
def test_batch_pixels_share_snapshot_and_invalid_depth_is_local(sparse):
    from robot.sensor.depth_samples import DepthSamples

    scene, driver = _scene_for_pixels()
    frame = driver.get_information()
    frame["depth"][1, 1] = 0
    queries = []
    if sparse:
        depth = frame["depth"].copy()

        def sample(u, v):
            queries.append((u, v))
            return depth[v, u]

        frame["depth"] = DepthSamples((4, 4), sample)
        scene.camera.read_snapshot = lambda: frame
    else:
        driver.get_information = lambda: frame
    snapshot = scene.read("snapshot")
    assert queries == []
    assert ("depth" in snapshot["images"]) is not sparse
    result = scene.pixels_to_points(
        {"snapshot_id": snapshot["snapshot_id"], "pixels": [[2, 2], [1, 1]], "frame": "camera"}
    )
    assert result["samples"][0]["point"] == [0, 0, 1]
    assert result["samples"][1]["error"] == "pixel has invalid depth"
    if sparse:
        assert queries == [(2, 2), (1, 1)]
    scene.disconnect()
    assert not scene._snapshots
