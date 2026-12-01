# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.

from pathlib import Path

import numpy as np
import pytest
import yaml
from collector.mcap_collector import ActMcapCollector
from robot.base_robot import BaseRobot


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


def _robot(depth=None):
    config = {"init_joint": [0.0]}
    if depth is not None:
        config["depth"] = depth
    return _DepthRobot(config)


def test_depth_is_disabled_by_default():
    robot = _robot()
    robot.sample_state()

    observation = robot.build_observation({"head": robot.get_observation_frames()[0]})

    assert robot.depth_camera_names() == []
    assert observation is not None
    assert not any(key.startswith(robot.DEPTH_PREFIX) for key in observation)


def test_enabled_depth_is_online_observation_only():
    robot = _robot({"enabled": True})
    robot.sample_state()

    observation = robot.build_observation({"head": robot.get_observation_frames()[0]})

    assert robot.depth_camera_names() == ["head"]
    assert observation is not None
    np.testing.assert_array_equal(observation["observations/depth/head"], np.full((3, 4), 1234, dtype=np.uint16))
    recorded_state = robot.state_observation(observation)
    assert "observations/depth/head" not in recorded_state
    assert "observations/images/head" not in recorded_state


def test_depth_config_rejects_unknown_controls():
    with pytest.raises(ValueError, match="未知键"):
        _robot({"enabled": True, "cameras": ["head"]})


@pytest.mark.parametrize("value", [[], "false", {"enabled": "false"}])
def test_depth_config_rejects_ambiguous_types(value):
    with pytest.raises(ValueError, match="mapping|boolean"):
        config = {"init_joint": [0.0], "depth": value}
        _DepthRobot(config)


def test_all_packaged_robot_profiles_disable_depth():
    config_dir = Path(__file__).resolve().parents[1] / "src" / "config"
    for path in sorted(config_dir.glob("*.yml")):
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        assert config["robot"]["depth"] == {"enabled": False}, path.name


def test_collector_does_not_treat_depth_as_recordable_image():
    observation = {
        "observations/images/head": np.zeros((3, 4, 3), dtype=np.uint8),
        "observations/depth/head": np.zeros((3, 4), dtype=np.uint16),
    }

    images = ActMcapCollector._images_from(observation)

    assert [key for key, _value in images] == ["observations/images/head"]
