# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.

from pathlib import Path

import numpy as np
import pytest
import yaml
from collector.mcap_collector import ActMcapCollector
from env.base_env import BaseEnv
from robot.base_robot import BaseRobot
from server import contract_server
from server.contract_server import _ShmPublisher

from motrix_edge.adapter.http_contract import VALUE_MOUNT_WRIST


class _DepthRobot(BaseRobot):
    NAME = "depth-test"
    JOINT = 1
    GRIPPER = 1
    IMAGE_NAMES = ["head"]
    IMAGES = {"head": (4, 3)}
    DEPTH_CAMERAS = ("head",)

    def get_observation_joint(self):
        return np.zeros(1)

    def get_observation_gripper(self):
        return np.ones(1)

    def get_observation_images(self):
        return [np.zeros((3, 4, 3), dtype=np.uint8)]

    def get_observation_frames(self):
        return [
            {
                "color": np.zeros((3, 4, 3), dtype=np.uint8),
                "depth": np.full((3, 4), 1234, dtype=np.uint16),
            }
        ]


class _MultiDepthRobot(_DepthRobot):
    IMAGE_NAMES = ["head", "left", "right"]
    IMAGES = {name: (4, 3) for name in IMAGE_NAMES}
    DEPTH_CAMERAS = tuple(IMAGE_NAMES)


class _ColorRobot(_DepthRobot):
    DEPTH_CAMERAS = ()


_UNSET = object()


def _robot(depth=_UNSET, cls=_DepthRobot):
    config = {"init_joint": [0.0]}
    if depth is not _UNSET:
        config["depth"] = depth
    return cls(config)


def _configure(robot, modes=None):
    modes = modes or {}
    robot.configure_camera_profiles(
        {
            name: {
                "width": 4,
                "height": 3,
                "stream_fps": 30,
                "read_hz": 30,
                **({"depth_mode": modes[name]} if name in modes else {}),
            }
            for name in robot.IMAGE_NAMES
        }
    )
    return robot


def test_depth_is_disabled_by_default():
    robot = _robot()

    assert robot.depth_modes == {"head": "off"}
    assert robot.depth_stream_camera_names() == []
    assert robot.depth_camera_names() == []


@pytest.mark.parametrize(
    ("mode", "streams", "published"),
    [
        ("off", [], []),
        ("stream_only", ["head"], []),
        ("aligned", ["head"], ["head"]),
    ],
)
def test_per_camera_depth_modes(mode, streams, published):
    robot = _configure(_robot(), {"head": mode})

    assert robot.depth_modes == {"head": mode}
    assert robot.depth_stream_camera_names() == streams
    assert robot.depth_camera_names() == published


def test_depth_camera_subset_uses_machine_order():
    robot = _configure(
        _robot(cls=_MultiDepthRobot),
        {"head": "aligned", "left": "off", "right": "aligned"},
    )

    assert robot.depth_stream_camera_names() == ["head", "right"]
    assert robot.depth_camera_names() == ["head", "right"]


def test_stream_only_never_publishes_depth_observation():
    robot = _configure(_robot(), {"head": "stream_only"})
    robot.sample_state()

    observation = robot.build_observation({"head": robot.get_observation_frames()[0]})

    assert not any(key.startswith(robot.DEPTH_PREFIX) for key in observation)


def test_aligned_depth_is_online_observation_only():
    robot = _configure(_robot(), {"head": "aligned"})
    robot.sample_state()

    observation = robot.build_observation({"head": robot.get_observation_frames()[0]})

    np.testing.assert_array_equal(observation["observations/depth/head"], np.full((3, 4), 1234, dtype=np.uint16))
    recorded_state = robot.state_observation(observation)
    assert "observations/depth/head" not in recorded_state
    assert "observations/images/head" not in recorded_state


@pytest.mark.parametrize(("mode", "depth_count"), [("off", 0), ("stream_only", 0), ("aligned", 1)])
def test_shared_memory_depth_layout_only_tracks_aligned_publication(monkeypatch, mode, depth_count):
    robot = _configure(_robot(), {"head": mode})
    created = {}

    class Writer:
        def __init__(self, **kwargs):
            created.update(kwargs)

        def set_flags(self, **_kwargs):
            pass

    monkeypatch.setattr(contract_server, "ObsShmWriter", Writer)

    _ShmPublisher(robot)._create_writer()

    assert created["depth_count"] == depth_count


def test_missing_aligned_depth_publishes_current_invalid_pixels_instead_of_previous_frame():
    robot = _configure(_robot(), {"head": "aligned"})
    robot.sample_state()
    publisher = _ShmPublisher(robot)

    class Writer:
        def __init__(self):
            self.calls = []

        def write(self, **kwargs):
            self.calls.append(kwargs)

    writer = Writer()
    publisher._writer = writer
    color = np.zeros((3, 4, 3), dtype=np.uint8)
    publisher.publish(
        {
            robot.KEY_QPOS: np.zeros(2),
            robot.KEY_ACTION: np.zeros(2),
            "observations/images/head": color,
            "observations/depth/head": np.full((3, 4), 1234, dtype=np.uint16),
        }
    )
    publisher.publish(
        {
            robot.KEY_QPOS: np.zeros(2),
            robot.KEY_ACTION: np.zeros(2),
            "observations/images/head": color,
        }
    )

    assert np.all(writer.calls[0]["depths"][0] == 1234)
    assert np.all(writer.calls[1]["depths"][0] == 0)
    assert np.all(publisher.last_obs["observations/depth/head"] == 0)


@pytest.mark.parametrize(
    "value",
    [
        None,
        {},
        [],
        "false",
        {"enabled": False},
        {"enabled": True},
        {"enabled": "false"},
        {"mode": "aligned"},
        {"enabled": True, "unknown": True},
    ],
)
def test_robot_depth_section_is_always_rejected(value):
    with pytest.raises(ValueError, match="robot.depth is no longer supported"):
        _robot(value)


@pytest.mark.parametrize("mode", ["raw", True])
def test_camera_profile_rejects_invalid_depth_mode(mode):
    robot = _robot()
    with pytest.raises(ValueError, match="one of"):
        _configure(robot, {"head": mode})


def test_camera_without_depth_hardware_rejects_enabled_depth_mode():
    robot = _robot(cls=_ColorRobot)
    with pytest.raises(ValueError, match="without depth support"):
        _configure(robot, {"head": "aligned"})


@pytest.mark.parametrize("mode", ["raw", True, None, [], {}])
def test_stream_schema_rejects_invalid_camera_depth_mode(mode):
    with pytest.raises(ValueError, match="depth_mode must be one of"):
        BaseEnv.validate_stream_config(
            {
                "cameras": {
                    "profiles": {
                        "head": {
                            "width": 4,
                            "height": 3,
                            "stream_fps": 30,
                            "read_hz": 30,
                            "depth_mode": mode,
                        }
                    }
                }
            }
        )


def test_packaged_capture_profiles_explicitly_select_stream_only():
    config_dir = Path(__file__).resolve().parents[1] / "src" / "config"
    expected = {
        "dual_piper.yml": {
            "cam_head": "stream_only",
            "cam_left_wrist": "stream_only",
            "cam_right_wrist": "stream_only",
        },
        "dual_alicia_piper.yml": {
            "cam_head": "stream_only",
            "cam_left_wrist": "stream_only",
            "cam_right_wrist": "stream_only",
        },
        "single_piper.yml": {"cam_head": "stream_only", "cam_right_wrist": "stream_only"},
        "test_robot.yml": {"cam_head": "off", "cam_left_wrist": "off", "cam_right_wrist": "off"},
    }
    for name, modes in expected.items():
        config = yaml.safe_load((config_dir / name).read_text(encoding="utf-8"))
        assert "depth" not in config["robot"]
        profiles = config["streams"]["cameras"]["profiles"]
        assert {camera: profile["depth_mode"] for camera, profile in profiles.items()} == modes


def test_collector_does_not_treat_depth_as_recordable_image():
    observation = {
        "observations/images/head": np.zeros((3, 4, 3), dtype=np.uint8),
        "observations/depth/head": np.zeros((3, 4), dtype=np.uint16),
    }

    images = ActMcapCollector._images_from(observation)

    assert [key for key, _value in images] == ["observations/images/head"]


class _CameraInfoSensor:
    """相机元数据替身：`GET /v1/cameras` 的数据源（不需要硬件）。"""

    def __init__(self, name: str):
        self.name = name

    def camera_information(self) -> dict:
        return {
            "name": self.name,
            "width": 4,
            "height": 3,
            "intrinsics": {"fx": 600.0, "fy": 600.0, "cx": 2.0, "cy": 1.5},
            "depth": {"scale": 0.001, "aligned_to_color": True},
        }


def test_camera_meta_reports_intrinsics_depth_scale_and_mount():
    """深度换算依赖：彩色内参 + 深度比例 + 安装方式随 ``GET /v1/cameras`` 上报。"""
    robot = _configure(_robot(), {"head": "aligned"})
    robot.sensors = {"head": _CameraInfoSensor("head")}

    payload = contract_server._camera_payload(robot.camera_meta()[0])

    assert payload[contract_server.FIELD_INTRINSICS] == {"fx": 600.0, "fy": 600.0, "cx": 2.0, "cy": 1.5}
    assert payload[contract_server.FIELD_DEPTH][contract_server.FIELD_DEPTH_SCALE] == 0.001
    assert payload[contract_server.FIELD_MOUNT] == contract_server.VALUE_MOUNT_FIXED
    assert payload[contract_server.FIELD_ARM] is None


def test_camera_meta_marks_wrist_mount():
    robot = _configure(_robot(), {"head": "aligned"})
    robot.WRIST_CAMERAS = {"head": "right"}
    robot.sensors = {"head": _CameraInfoSensor("head")}

    payload = contract_server._camera_payload(robot.camera_meta()[0])

    assert payload[contract_server.FIELD_MOUNT] == VALUE_MOUNT_WRIST
    assert payload[contract_server.FIELD_ARM] == "right"
