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
