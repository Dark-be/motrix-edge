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
from types import MappingProxyType, SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import robot.sensor.cv2_sensor as cv2_sensor_module
import robot.sensor.realsense_sensor as realsense_module
import robot.sensor.sensor as sensor_module
import robot.sensor.test_vision_sensor as test_vision_sensor_module
import robot.sensor.v4l2_sensor as v4l2_sensor_module
from collector.mcap_collector import ActMcapCollector
from mcap_ros2.reader import read_ros2_messages
from robot.base_robot import BaseRobot
from robot.sensor.test_vision_sensor import TestVisionSensor as _TestVisionSensor
from utils.observation_time import MAX_TIMESTAMP_SKEW_NS


class _Writer:
    def __init__(self):
        self.messages = []

    def write_message(self, **message):
        self.messages.append(message)


def test_capture_reference_survives_queue_delay_and_clock_adjustment(tmp_path, monkeypatch):
    capture_ns = time.time_ns()
    frame = Mock(
        get_frame_timestamp_domain=lambda: realsense_module.rs.timestamp_domain.global_time,
        get_timestamp=lambda: (capture_ns - MAX_TIMESTAMP_SKEW_NS + 1_000_000) / 1_000_000,
    )
    stamp, metadata = realsense_module.RealsenseSensor._frame_time(frame, capture_ns)
    assert metadata == {"capture_start_ns": capture_ns}
    robot = object.__new__(BaseRobot)
    event = robot.frames_observation(
        {
            "head": {
                "color": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {"color": stamp},
                "timestamp_metadata": {"color": metadata},
            }
        }
    )
    collector = _collector(tmp_path)
    monkeypatch.setattr("collector.mcap_collector.time.time_ns", lambda: capture_ns + 2 * MAX_TIMESTAMP_SKEW_NS)
    collector.collect_images(event)
    assert collector._writer.messages[0]["log_time"] == stamp


def test_aggregate_resolves_times_before_any_write(tmp_path, monkeypatch):
    now = time.time_ns()
    collector = _collector(tmp_path)
    clock = [now]
    monkeypatch.setattr("collector.mcap_collector.time.time_ns", lambda: clock[0])
    write = collector._writer.write_message

    def write_and_advance(**message):
        write(**message)
        clock[0] += MAX_TIMESTAMP_SKEW_NS * 2

    collector._writer.write_message = write_and_advance
    topics = {"observations/images/head": now - MAX_TIMESTAMP_SKEW_NS, "observations/images/wrist": now - 1000}
    collector.collect(
        {
            "observations/qpos": [1.0],
            "action": [2.0],
            **{topic: np.zeros((2, 2, 3), dtype=np.uint8) for topic in topics},
            "timestamps_ns": {"observations/qpos": now, "action": now, **topics},
        }
    )
    assert len(collector._writer.messages) == 4
    for message in collector._writer.messages[2:]:
        stamp = topics[message["topic"]]
        assert message["log_time"] == message["publish_time"] == stamp
        sec, ns = divmod(stamp, 1_000_000_000)
        assert message["message"]["header"]["stamp"] == {"sec": sec, "nanosec": ns}


@pytest.mark.parametrize("value", [True, "1790000000000000000", 1_790_000_000_000_000_000.0])
def test_camera_assembly_rejects_invalid_timestamp_types(value):
    robot = object.__new__(BaseRobot)
    with pytest.raises(ValueError, match="invalid timestamp_ns"):
        robot.frames_observation(
            {
                "head": {
                    "color": np.zeros((2, 2, 3), dtype=np.uint8),
                    "timestamps_ns": {"color": value},
                }
            }
        )


@pytest.mark.parametrize("reference", [True, "123", 1.5, -1, 2**64])
def test_camera_assembly_rejects_invalid_capture_reference(reference):
    robot = object.__new__(BaseRobot)
    with pytest.raises(ValueError, match="invalid capture_start_ns"):
        robot.frames_observation(
            {
                "head": {
                    "color": np.zeros((2, 2, 3), dtype=np.uint8),
                    "timestamp_ns": time.time_ns(),
                    "timestamp_metadata": {"color": {"capture_start_ns": reference}},
                }
            }
        )


def test_camera_assembly_rejects_implausible_source_time():
    robot = object.__new__(BaseRobot)
    reference = time.time_ns()
    with pytest.raises(ValueError, match="implausible Unix"):
        robot.frames_observation(
            {
                "head": {
                    "color": np.zeros((2, 2, 3), dtype=np.uint8),
                    "timestamp_ns": reference - MAX_TIMESTAMP_SKEW_NS - 1,
                    "timestamp_metadata": {"color": {"capture_start_ns": reference}},
                }
            }
        )


def test_camera_assembly_rejects_time_outside_image_header_range():
    robot = object.__new__(BaseRobot)
    timestamp_ns = 2**31 * 1_000_000_000
    with pytest.raises(ValueError, match="header.stamp range"):
        robot.frames_observation(
            {
                "head": {
                    "color": np.zeros((2, 2, 3), dtype=np.uint8),
                    "timestamp_ns": timestamp_ns,
                    "timestamp_metadata": {"color": {"capture_start_ns": timestamp_ns}},
                }
            }
        )


def test_camera_event_validation_requires_exactly_one_non_empty_image_topic():
    topic = f"{BaseRobot.CAMERA_PREFIX}head"
    timestamp_ns = time.time_ns()
    metadata = {topic: {"capture_start_ns": timestamp_ns}}

    for event in (
        {
            topic: None,
            "timestamps_ns": {topic: timestamp_ns},
            "timestamp_metadata": metadata,
        },
        {
            topic: object(),
            f"{BaseRobot.CAMERA_PREFIX}extra": object(),
            "timestamps_ns": {topic: timestamp_ns},
            "timestamp_metadata": metadata,
        },
    ):
        with pytest.raises(ValueError, match="only one non-empty image topic"):
            BaseRobot.validate_camera_event(event, "head")


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("timestamps_ns", [], "timestamps_ns must map stream names"),
        ("timestamp_metadata", [], "timestamp_metadata must map stream names"),
    ],
)
def test_camera_assembly_rejects_non_mapping_time_fields(field, value, message):
    robot = object.__new__(BaseRobot)
    frame = {"color": np.zeros((2, 2, 3), dtype=np.uint8), "timestamp_ns": time.time_ns(), field: value}

    with pytest.raises(ValueError, match=message):
        robot.frames_observation({"head": frame})


def test_camera_assembly_rejects_explicit_null_stream_time_instead_of_using_frame_time():
    robot = object.__new__(BaseRobot)
    with pytest.raises(ValueError, match="invalid timestamp_ns"):
        robot.frames_observation(
            {
                "head": {
                    "color": np.zeros((2, 2, 3), dtype=np.uint8),
                    "timestamp_ns": time.time_ns(),
                    "timestamps_ns": {"color": None},
                }
            }
        )


def test_camera_assembly_rejects_explicit_malformed_stream_metadata():
    robot = object.__new__(BaseRobot)
    with pytest.raises(ValueError, match="timestamp_metadata for color must be a mapping"):
        robot.frames_observation(
            {
                "head": {
                    "color": np.zeros((2, 2, 3), dtype=np.uint8),
                    "timestamp_ns": time.time_ns(),
                    "timestamp_metadata": {"color": []},
                }
            }
        )


def _state_event(timestamp_ns: int) -> dict:
    return {
        BaseRobot.KEY_QPOS: [1.0],
        BaseRobot.KEY_ACTION: [2.0],
        "timestamps_ns": {BaseRobot.KEY_QPOS: timestamp_ns, BaseRobot.KEY_ACTION: timestamp_ns},
        "timestamp_metadata": {
            BaseRobot.KEY_QPOS: {"capture_start_ns": timestamp_ns},
            BaseRobot.KEY_ACTION: {"capture_start_ns": timestamp_ns},
        },
    }


@pytest.mark.parametrize(
    ("mutate", "message"),
    [
        (lambda event: event.update(timestamp_metadata=[]), "timestamp_metadata must map"),
        (
            lambda event: event.update(timestamps_ns=MappingProxyType(event["timestamps_ns"])),
            "multirate state event must provide timestamps_ns",
        ),
        (
            lambda event: event["timestamp_metadata"].update(
                {BaseRobot.KEY_QPOS: MappingProxyType({"capture_start_ns": event["timestamps_ns"][BaseRobot.KEY_QPOS]})}
            ),
            "multirate state timestamp_metadata entries must be dicts",
        ),
        (
            lambda event: event["timestamps_ns"].pop(BaseRobot.KEY_ACTION),
            "qpos and action timestamps_ns must be provided together",
        ),
        (
            lambda event: event.pop(BaseRobot.KEY_QPOS),
            "must provide qpos and action payloads",
        ),
        (
            lambda event: event.update({BaseRobot.KEY_ACTION: None}),
            "must provide qpos and action payloads",
        ),
        (
            lambda event: event["timestamp_metadata"][BaseRobot.KEY_QPOS].update(capture_start_ns=True),
            "invalid capture_start_ns",
        ),
        (
            lambda event: event["timestamps_ns"].update(
                {BaseRobot.KEY_ACTION: event["timestamps_ns"][BaseRobot.KEY_QPOS] + 1}
            ),
            "qpos and action timestamps_ns must match",
        ),
    ],
)
def test_state_event_validation_rejects_each_contract_violation(mutate, message):
    event = _state_event(time.time_ns())
    mutate(event)

    with pytest.raises(ValueError, match=message):
        BaseRobot.validate_state_event(event)


@pytest.mark.parametrize("reference", [True, "123", 1.5, -1, 2**64])
def test_invalid_capture_reference_is_rejected_before_writing(tmp_path, reference):
    collector = _collector(tmp_path)
    topic = "observations/images/head"
    with pytest.raises(ValueError, match="invalid capture_start_ns"):
        collector.collect_images(
            {
                topic: np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {topic: time.time_ns()},
                "timestamp_metadata": {topic: {"capture_start_ns": reference}},
            }
        )
    assert collector._writer.messages == []


def test_fixed_reference_still_rejects_implausible_source_time(tmp_path):
    collector = _collector(tmp_path)
    topic = "observations/images/head"
    reference = time.time_ns()
    with pytest.raises(ValueError, match="implausible Unix"):
        collector.collect_images(
            {
                topic: np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {topic: reference - MAX_TIMESTAMP_SKEW_NS - 1},
                "timestamp_metadata": {topic: {"capture_start_ns": reference}},
            }
        )
    assert collector._writer.messages == []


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
    assert info["timestamp_metadata"]["color"] == {"capture_start_ns": stamp}


def test_realsense_get_information_preserves_device_times_for_color_and_depth(monkeypatch):
    capture_start_ns = 1_790_000_000_123_000_000
    color_ns = capture_start_ns + 1_000_000
    depth_ns = capture_start_ns + 2_000_000

    def frame(timestamp_ns, data):
        return Mock(
            get_data=lambda: data,
            get_frame_timestamp_domain=lambda: realsense_module.rs.timestamp_domain.global_time,
            get_timestamp=lambda: timestamp_ns / 1_000_000,
        )

    color = frame(color_ns, np.zeros((2, 3, 3), dtype=np.uint8))
    depth = frame(depth_ns, np.zeros((2, 3), dtype=np.uint16))
    sensor = realsense_module.RealsenseSensor("head")
    sensor.enable_depth = True
    sensor.pipeline = Mock(wait_for_frames=lambda: Mock(get_color_frame=lambda: color, get_depth_frame=lambda: depth))
    monkeypatch.setattr(sensor_module.time, "time_ns", lambda: capture_start_ns)

    info = sensor.get_information()

    assert info["timestamp_ns"] == color_ns
    assert info["timestamps_ns"] == {"color": color_ns, "depth": depth_ns}
    assert info["timestamp_metadata"] == {
        "color": {"capture_start_ns": capture_start_ns},
        "depth": {"capture_start_ns": capture_start_ns},
    }
    assert info["color"].shape == (2, 3, 3)
    assert info["depth"].shape == (2, 3)


@pytest.mark.parametrize("sensor_kind", ["cv2", "v4l2", "test"])
def test_sensors_without_hardware_time_use_common_host_timestamp(monkeypatch, sensor_kind):
    order = []
    stamp = 1_790_000_000_123_456_789

    def now():
        order.append("clock")
        return stamp

    monkeypatch.setattr(sensor_module.time, "time_ns", now)
    if sensor_kind == "cv2":
        sensor = cv2_sensor_module.Cv2Sensor("head")
        sensor.cap = Mock(isOpened=lambda: True)
        frame = np.arange(12, dtype=np.uint8).reshape(2, 2, 3)

        def read():
            order.append("read")
            return True, frame

        sensor.cap.read = read
    elif sensor_kind == "v4l2":
        sensor = v4l2_sensor_module.V4l2Sensor("head")
        sensor.fd = 1
        sensor.buffers = [bytes([0xFF, 0xD8, 0, 0, 0xFF, 0xD9])]

        def select(*_args):
            order.append("read")
            return [sensor.fd], [], []

        monkeypatch.setattr(v4l2_sensor_module.select, "select", select)
        monkeypatch.setattr(
            v4l2_sensor_module.v4l2,
            "v4l2_buffer",
            lambda: SimpleNamespace(index=0, bytesused=len(sensor.buffers[0])),
        )
        monkeypatch.setattr(v4l2_sensor_module.fcntl, "ioctl", lambda *_args: None)
    else:
        sensor = _TestVisionSensor("head")
        sensor.connect(seed=0)
        sensor.width = sensor.height = 1
        zeros = test_vision_sensor_module.np.zeros

        def generate(*args, **kwargs):
            order.append("generate")
            return zeros(*args, **kwargs)

        monkeypatch.setattr(test_vision_sensor_module.np, "zeros", generate)

    info = sensor.get_information()

    assert order[:2] == (["clock", "generate"] if sensor_kind == "test" else ["clock", "read"])
    assert info["color"] is not None
    assert info["timestamp_ns"] == stamp
    assert info["timestamp_metadata"] == {"color": {"capture_start_ns": stamp}}


@pytest.mark.parametrize("failure", [None, "query", "supports", "set"])
def test_realsense_pipeline_reuses_context_where_global_time_is_enabled(monkeypatch, failure):
    option_sensor = Mock()
    option_sensor.supports.return_value = True
    device = Mock()
    device.get_info.return_value = "serial"
    later_sensor = Mock()
    later_sensor.supports.return_value = True
    device.query_sensors.return_value = [option_sensor, later_sensor]
    context = Mock()
    context.query_devices.return_value = [device]
    pipeline = Mock()
    config = Mock()
    if failure is None:
        pipeline.start.side_effect = lambda _config: option_sensor.set_option.assert_called_once_with(
            realsense_module.rs.option.global_time_enabled, 1
        )
    elif failure == "query":
        device.query_sensors.side_effect = RuntimeError("clock unavailable")
    elif failure == "supports":
        option_sensor.supports.side_effect = RuntimeError("clock unavailable")
    else:
        option_sensor.set_option.side_effect = RuntimeError("clock unavailable")
    pipeline_factory = Mock(return_value=pipeline)
    monkeypatch.setattr(realsense_module.rs, "context", lambda: context)
    monkeypatch.setattr(realsense_module.rs, "pipeline", pipeline_factory)
    monkeypatch.setattr(realsense_module.rs, "config", lambda: config)

    sensor = realsense_module.RealsenseSensor("head")
    sensor.connect("serial")

    pipeline_factory.assert_called_once_with(context)
    if failure in (None, "set"):
        option_sensor.set_option.assert_called_once_with(realsense_module.rs.option.global_time_enabled, 1)
    pipeline.start.assert_called_once_with(config)
    if failure == "query":
        later_sensor.set_option.assert_not_called()
    else:
        later_sensor.set_option.assert_called_once_with(realsense_module.rs.option.global_time_enabled, 1)


@pytest.mark.parametrize("entry", ["collect", "collect_images"])
@pytest.mark.parametrize("explicit", [False, True])
@pytest.mark.parametrize("offset", [-1, 0])
def test_image_time_must_fit_ros_header_before_writing(tmp_path, entry, explicit, offset):
    stamp = (2**31) * 1_000_000_000 + offset
    topic = "observations/images/head"
    event = {
        "observations/qpos": [1.0],
        "action": [2.0],
        topic: np.zeros((2, 2, 3), dtype=np.uint8),
    }
    if explicit:
        event["timestamps_ns"] = {topic: stamp}
        event["timestamp_metadata"] = {topic: {"capture_start_ns": stamp}}
    else:
        # Use a whole second below the limit: float seconds cannot represent its final nanosecond.
        event["timestamp"] = 2**31 + offset
    collector = _collector(tmp_path)
    if offset == 0:
        with pytest.raises(ValueError, match="header.stamp range"):
            getattr(collector, entry)(event)
        assert collector._writer.messages == []
    else:
        getattr(collector, entry)(event)
        assert collector._writer.messages[-1]["message"]["header"]["stamp"]["sec"] == 2**31 - 1


def test_realsense_global_time_is_preserved_as_unix_nanoseconds():
    stamp_ms = 1_790_000_000_123.25
    frame = Mock(
        get_frame_timestamp_domain=lambda: realsense_module.rs.timestamp_domain.global_time,
        get_timestamp=lambda: stamp_ms,
    )

    expected = 1_790_000_000_123_250_000
    stamp, metadata = realsense_module.RealsenseSensor._frame_time(frame, expected + 1_000)

    assert stamp == expected
    assert metadata == {"capture_start_ns": expected + 1_000}


def test_realsense_system_time_is_accepted_only_near_capture_start():
    fallback_ns = 1_790_000_000_123_000_000
    frame = Mock(
        get_frame_timestamp_domain=lambda: realsense_module.rs.timestamp_domain.system_time,
        get_timestamp=lambda: fallback_ns / 1_000_000,
    )

    stamp, metadata = realsense_module.RealsenseSensor._frame_time(frame, fallback_ns)

    assert stamp == fallback_ns
    assert metadata == {"capture_start_ns": fallback_ns}


@pytest.mark.parametrize(
    ("domain", "stamp_ms"),
    [
        (realsense_module.rs.timestamp_domain.hardware_clock, 1_790_000_000_124.0),
        (realsense_module.rs.timestamp_domain.global_time, float("nan")),
        (realsense_module.rs.timestamp_domain.global_time, 1.0),
        (realsense_module.rs.timestamp_domain.system_time, 1.0),
        (realsense_module.rs.timestamp_domain.global_time, 1e308),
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
    assert metadata == {"capture_start_ns": fallback_ns}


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
    assert collector._duration_seconds() == 1.00000002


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


def test_collector_rejects_explicit_malformed_topic_metadata_before_writing(tmp_path):
    collector = _collector(tmp_path)
    topic = "observations/images/head"

    with pytest.raises(ValueError, match=f"timestamp_metadata for {topic} must be a mapping"):
        collector.collect_images(
            {
                topic: np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {topic: time.time_ns()},
                "timestamp_metadata": {topic: []},
            }
        )

    assert collector._writer.messages == []


@pytest.mark.parametrize("timestamp", [float("nan"), -1.0, 1e30, "123", [1], True, np.int64(2**40)])
def test_collect_rejects_invalid_frame_fallback_before_writing(tmp_path, timestamp):
    collector = _collector(tmp_path)

    with pytest.raises(ValueError, match="invalid fallback timestamp"):
        collector.collect(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "observations/images/head": np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamp": timestamp,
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


def test_camera_frame_keeps_hardware_time_and_capture_reference():
    robot = object.__new__(BaseRobot)
    frame = {
        "color": np.zeros((2, 3, 3), dtype=np.uint8),
        "timestamp_ns": 100,
        "timestamps_ns": {"color": 123},
        "timestamp_metadata": {"color": {"capture_start_ns": 100, "source": "ignored"}},
    }

    observation = robot.frames_observation({"head": frame})

    topic = "observations/images/head"
    assert observation["timestamps_ns"][topic] == 123
    assert observation["timestamp_metadata"][topic] == {"capture_start_ns": 100}


def test_default_camera_frame_keeps_capture_start(monkeypatch):
    robot = object.__new__(BaseRobot)
    robot.IMAGE_NAMES = ("head",)
    order = []

    def now():
        order.append("clock")
        return 123

    def read(_name):
        order.append("read")
        return np.zeros((2, 3, 3), dtype=np.uint8)

    robot.get_observation_image = read
    monkeypatch.setattr("robot.base_robot.time.time_ns", now)

    frame = robot.get_observation_frame("head")

    assert order == ["clock", "read"]
    assert frame["timestamp_ns"] == 123
    assert frame["timestamp_metadata"] == {"color": {"capture_start_ns": 123}}


def test_camera_frame_without_capture_timestamp_is_rejected():
    robot = object.__new__(BaseRobot)

    with pytest.raises(ValueError, match="missing a capture timestamp"):
        robot.frames_observation({"head": {"color": np.zeros((2, 3, 3), dtype=np.uint8)}})


def test_episode_json_does_not_persist_timestamp_provenance(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    topic = "observations/images/head"
    timestamp_ns = time.time_ns()
    capture_references = []
    for index in range(4):
        source_time = timestamp_ns + index
        capture_reference = source_time + 10_000
        capture_references.append(capture_reference)
        collector.collect_images(
            {
                topic: np.zeros((2, 2, 3), dtype=np.uint8),
                "timestamps_ns": {topic: source_time},
                "timestamp_metadata": {topic: {"capture_start_ns": capture_reference, "source": f"dynamic-{index}"}},
            }
        )

    path = collector.finish()
    metadata_text = path.with_suffix(".json").read_text(encoding="utf-8")
    metadata = json.loads(metadata_text)

    assert path.is_file()
    messages = list(read_ros2_messages(path))
    assert [message.log_time_ns for message in messages] == [timestamp_ns + index for index in range(4)]
    for index, message in enumerate(messages):
        sec, nanosec = divmod(timestamp_ns + index, 1_000_000_000)
        assert message.ros_msg.header.stamp.sec == sec
        assert message.ros_msg.header.stamp.nanosec == nanosec
    assert all(str(reference) not in metadata_text for reference in capture_references)
    assert "timestamp_metadata" not in metadata
    assert "timestamp_sources" not in metadata


def test_empty_episode_duration_is_zero(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()

    path = collector.finish()

    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["duration_s"] == 0.0
    assert list(read_ros2_messages(path)) == []
