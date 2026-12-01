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

"""Per-topic capture timestamps remain attached through MCAP serialization."""

import json
import time
from unittest.mock import Mock

import numpy as np
import pytest
import robot.sensor.realsense_sensor as realsense_module
from collector.mcap_collector import ActMcapCollector
from robot.base_robot import BaseRobot


class _Writer:
    def __init__(self):
        self.messages = []

    def write_message(self, **message):
        self.messages.append(message)


def test_realsense_fallback_is_captured_before_wait(monkeypatch):
    sensor = realsense_module.RealsenseSensor("head")
    order = []
    stamp = 1_790_000_000_123_456_789
    color = Mock(
        get_data=lambda: np.zeros((2, 3, 3), dtype=np.uint8),
        get_frame_timestamp_domain=Mock(side_effect=RuntimeError("unavailable")),
    )

    def now():
        order.append("clock")
        return stamp

    def wait():
        order.append("wait")
        return Mock(get_color_frame=lambda: color)

    sensor.pipeline = Mock(wait_for_frames=wait)
    monkeypatch.setattr(realsense_module.time, "time_ns", now)

    info = sensor.get_information()

    assert order == ["clock", "wait"]
    assert info["timestamp_ns"] == stamp
    assert info["timestamps_ns"] == {"color": stamp}
    assert info["timestamp_metadata"]["color"]["source"] == "host_capture_start"


def test_realsense_pipeline_reuses_context_where_global_time_is_enabled(monkeypatch):
    option_sensor = Mock()
    option_sensor.supports.return_value = True
    device = Mock()
    device.get_info.return_value = "serial"
    device.query_sensors.return_value = [option_sensor]
    context = Mock()
    context.query_devices.return_value = [device]
    pipeline = Mock()
    config = Mock()
    pipeline_factory = Mock(return_value=pipeline)
    monkeypatch.setattr(realsense_module.rs, "context", lambda: context)
    monkeypatch.setattr(realsense_module.rs, "pipeline", pipeline_factory)
    monkeypatch.setattr(realsense_module.rs, "config", lambda: config)

    sensor = realsense_module.RealsenseSensor("head")
    sensor.connect("serial")

    pipeline_factory.assert_called_once_with(context)
    option_sensor.set_option.assert_called_once_with(realsense_module.rs.option.global_time_enabled, 1)
    pipeline.start.assert_called_once_with(config)


def test_realsense_stream_only_enables_depth_without_creating_alignment(monkeypatch):
    option_sensor = Mock()
    option_sensor.supports.return_value = False
    device = Mock()
    device.get_info.return_value = "serial"
    device.query_sensors.return_value = [option_sensor]
    context = Mock()
    context.query_devices.return_value = [device]
    pipeline = Mock()
    config = Mock()
    align = Mock()
    monkeypatch.setattr(realsense_module.rs, "context", lambda: context)
    monkeypatch.setattr(realsense_module.rs, "pipeline", lambda _context: pipeline)
    monkeypatch.setattr(realsense_module.rs, "config", lambda: config)
    monkeypatch.setattr(realsense_module.rs, "align", align)

    sensor = realsense_module.RealsenseSensor("head")
    sensor.connect("serial", enable_depth=True, align_depth=False)

    assert sensor.enable_depth is True
    assert sensor.align_depth is False
    assert sensor.align is None
    assert config.enable_stream.call_count == 2
    align.assert_not_called()


def test_realsense_stream_only_does_not_touch_depth_frame_or_pixels():
    sensor = realsense_module.RealsenseSensor("head")
    sensor.enable_depth = True
    sensor.align_depth = False
    color = Mock(
        get_data=lambda: np.zeros((2, 3, 3), dtype=np.uint8),
        get_frame_timestamp_domain=Mock(side_effect=RuntimeError("unavailable")),
    )
    depth = Mock()
    frames = Mock(get_color_frame=lambda: color, get_depth_frame=Mock(return_value=depth))
    sensor.pipeline = Mock(wait_for_frames=lambda: frames)

    info = sensor.get_information()

    frames.get_depth_frame.assert_not_called()
    depth.get_data.assert_not_called()
    assert "depth" not in info
    assert info["timestamps_ns"].keys() == {"color"}


def test_realsense_aligned_missing_depth_returns_current_color_without_depth():
    sensor = realsense_module.RealsenseSensor("head")
    sensor.enable_depth = True
    sensor.align_depth = True
    color = Mock(
        get_data=lambda: np.zeros((2, 3, 3), dtype=np.uint8),
        get_frame_timestamp_domain=Mock(side_effect=RuntimeError("unavailable")),
    )
    aligned = Mock(get_color_frame=lambda: color, get_depth_frame=lambda: None)
    sensor.pipeline = Mock(wait_for_frames=lambda: object())
    sensor.align = Mock(process=lambda _frames: aligned)

    info = sensor.get_information()

    assert "depth" not in info
    assert info["timestamps_ns"].keys() == {"color"}


def test_realsense_global_time_is_preserved_as_unix_nanoseconds():
    stamp_ms = 1_790_000_000_123.25
    frame = Mock(
        get_frame_timestamp_domain=lambda: realsense_module.rs.timestamp_domain.global_time,
        get_timestamp=lambda: stamp_ms,
    )

    expected = round(stamp_ms * 1_000_000)
    stamp, metadata = realsense_module.RealsenseSensor._frame_time(frame, expected + 1_000)

    assert stamp == expected
    assert metadata["source"] == "global_time"


def test_realsense_system_time_is_accepted_only_near_capture_start():
    fallback_ns = 1_790_000_000_123_000_000
    frame = Mock(
        get_frame_timestamp_domain=lambda: realsense_module.rs.timestamp_domain.system_time,
        get_timestamp=lambda: fallback_ns / 1_000_000,
    )

    stamp, metadata = realsense_module.RealsenseSensor._frame_time(frame, fallback_ns)

    assert stamp == round((fallback_ns / 1_000_000) * 1_000_000)
    assert metadata["source"] == "system_time"


@pytest.mark.parametrize(
    ("domain", "stamp_ms"),
    [
        (realsense_module.rs.timestamp_domain.hardware_clock, 123.0),
        (realsense_module.rs.timestamp_domain.global_time, float("nan")),
        (realsense_module.rs.timestamp_domain.global_time, 1.0),
        (realsense_module.rs.timestamp_domain.system_time, 1.0),
    ],
)
def test_realsense_unusable_device_time_falls_back_to_capture_start(domain, stamp_ms):
    fallback_ns = 1_790_000_000_123_000_000
    frame = Mock(
        get_frame_timestamp_domain=lambda: domain,
        get_timestamp=lambda: stamp_ms,
    )

    stamp, metadata = realsense_module.RealsenseSensor._frame_time(frame, fallback_ns)

    assert stamp == fallback_ns
    assert metadata["source"] == "host_capture_start"


def _collector(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector._writer = _Writer()
    collector._schema_qpos = "state-schema"
    collector._schema_img = "image-schema"
    return collector


def test_state_and_camera_topics_use_their_source_timestamps(tmp_path):
    collector = _collector(tmp_path)
    state_time = time.time_ns()
    # The image is written after state but was sampled earlier. Duration must use chronological
    # min/max timestamps rather than first/last writer order.
    image_time = state_time - 1_000_000_020
    collector.collect_state(
        {
            "observations/qpos": [1.0],
            "action": [2.0],
            "timestamps_ns": {"observations/qpos": state_time, "action": state_time},
        }
    )
    collector.collect_images(
        {
            "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
            "timestamps_ns": {"observations/images/head": image_time},
            "timestamp_metadata": {"observations/images/head": {"source": "global_time"}},
        }
    )

    messages = collector._writer.messages
    assert [message["log_time"] for message in messages] == [state_time, state_time, image_time]
    assert [message["publish_time"] for message in messages] == [
        state_time,
        state_time,
        image_time,
    ]
    sec, nanosec = divmod(image_time, 1_000_000_000)
    assert messages[-1]["message"]["header"]["stamp"] == {"sec": sec, "nanosec": nanosec}
    assert collector._duration_seconds() == pytest.approx(1.00000002)
    assert collector.meta["timestamp_sources"] == {"observations/images/head": {"global_time": 1}}


def test_motor_telemetry_topics_share_state_timestamp(tmp_path):
    collector = _collector(tmp_path)
    dims = [{"index": index, "arm": "right", "kind": "joint", "name": f"j{index + 1}"} for index in range(2)]
    collector.set_state_layout(
        {
            "signal_layouts": {
                topic: {"space": topic.rsplit("/", 1)[-1], "unit": "test", "dims": dims}
                for topic in ("observations/joint_velocity", "observations/torque", "observations/tau_ff")
            }
        }
    )
    timestamp_ns = time.time_ns()
    collector.collect_state(
        {
            "observations/qpos": [1.0, 2.0, 0.5],
            "action": [1.0, 2.0, 0.5],
            "observations/joint_velocity": [0.1, 0.2],
            "observations/torque": [1.1, 1.2],
            "observations/tau_ff": [0.3, 0.4],
            "timestamps_ns": {"observations/qpos": timestamp_ns, "action": timestamp_ns},
        }
    )

    assert [message["topic"] for message in collector._writer.messages] == [
        "observations/qpos",
        "action",
        "observations/joint_velocity",
        "observations/torque",
        "observations/tau_ff",
    ]
    assert {message["log_time"] for message in collector._writer.messages} == {timestamp_ns}


def test_state_event_rejects_different_qpos_and_action_timestamps(tmp_path):
    collector = _collector(tmp_path)
    timestamp_ns = time.time_ns()

    with pytest.raises(ValueError, match="must match"):
        collector.collect_state(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "timestamps_ns": {"observations/qpos": timestamp_ns, "action": timestamp_ns + 1},
            }
        )

    assert collector._writer.messages == []


@pytest.mark.parametrize("value", [True, -1, 2**64, 1.5, "100"])
def test_invalid_topic_timestamp_is_rejected(tmp_path, value):
    collector = _collector(tmp_path)

    with pytest.raises(ValueError, match="invalid timestamp_ns"):
        collector.collect_state(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "timestamps_ns": {"observations/qpos": time.time_ns(), "action": value},
            }
        )
    assert collector._writer.messages == []


def test_state_event_rejects_half_present_explicit_timestamps(tmp_path):
    collector = _collector(tmp_path)

    with pytest.raises(ValueError, match="provided together"):
        collector.collect_state(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "timestamps_ns": {"action": time.time_ns()},
            }
        )

    assert collector._writer.messages == []


def test_collector_rejects_non_mapping_and_implausible_timestamps_before_writing(tmp_path):
    collector = _collector(tmp_path)

    with pytest.raises(ValueError, match="must map topic names"):
        collector.collect_state({"observations/qpos": [1.0], "action": [2.0], "timestamps_ns": []})
    with pytest.raises(ValueError, match="must map topic names"):
        collector.collect_images(
            {
                "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": [],
            }
        )
    with pytest.raises(ValueError, match="implausible Unix"):
        collector.collect_images(
            {
                "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {"observations/images/head": 1_000_000_000},
            }
        )

    assert collector._writer.messages == []


def test_collector_rejects_non_mapping_timestamp_metadata_before_writing(tmp_path):
    collector = _collector(tmp_path)

    with pytest.raises(ValueError, match="timestamp_metadata must map"):
        collector.collect_images(
            {
                "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {"observations/images/head": time.time_ns()},
                "timestamp_metadata": [],
            }
        )

    assert collector._writer.messages == []


def test_collect_rejects_invalid_frame_fallback_before_writing(tmp_path):
    collector = _collector(tmp_path)

    with pytest.raises(ValueError, match="invalid fallback timestamp"):
        collector.collect(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamp": float("nan"),
            }
        )

    assert collector._writer.messages == []


def test_collect_preflights_image_timestamp_before_state_write(tmp_path):
    collector = _collector(tmp_path)
    now_ns = time.time_ns()

    with pytest.raises(ValueError, match="implausible Unix"):
        collector.collect(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {
                    "observations/qpos": now_ns,
                    "action": now_ns,
                    "observations/images/head": 1_000_000_000,
                },
            }
        )

    assert collector._writer.messages == []


def test_camera_frame_keeps_hardware_time_and_provenance():
    robot = object.__new__(BaseRobot)
    frame = {
        "color": np.zeros((2, 3, 3), dtype=np.uint8),
        "timestamp_ns": 100,
        "timestamps_ns": {"color": 123},
        "timestamp_metadata": {"color": {"source": "global_time"}},
    }

    observation = robot.frames_observation({"head": frame})

    topic = "observations/images/head"
    assert observation["timestamps_ns"][topic] == 123
    assert observation["timestamp_metadata"][topic] == {"source": "global_time"}


def test_default_camera_frame_marks_host_capture_start(monkeypatch):
    robot = object.__new__(BaseRobot)
    robot.IMAGE_NAMES = ("head",)
    robot.get_observation_image = lambda _name: np.zeros((2, 3, 3), dtype=np.uint8)
    monkeypatch.setattr("robot.base_robot.time.time_ns", lambda: 123)

    frame = robot.get_observation_frame("head")

    assert frame["timestamp_ns"] == 123
    assert frame["timestamp_metadata"] == {"color": {"source": "host_capture_start"}}


def test_camera_frame_without_source_timestamp_is_rejected():
    robot = object.__new__(BaseRobot)

    with pytest.raises(ValueError, match="missing a source timestamp"):
        robot.frames_observation({"head": {"color": np.zeros((2, 3, 3), dtype=np.uint8)}})


def test_timestamp_source_counts_are_written_to_episode_json(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    topic = "observations/images/head"
    collector.collect_images(
        {
            topic: np.zeros((2, 2, 3), dtype=np.uint8),
            "timestamps_ns": {topic: time.time_ns()},
            "timestamp_metadata": {topic: {"source": "host_capture_start"}},
        }
    )

    path = collector.finish()
    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))

    assert metadata["timestamp_sources"] == {topic: {"host_capture_start": 1}}
