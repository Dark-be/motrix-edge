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

"""Offline checks for map-anchored tracking on the single RM mobile robot."""

import math
import time

import numpy as np
import pytest
from robot.composition.map_tracking import (
    MapTargetTracker,
    MapTrackingSensor,
    arm_point_to_map,
    map_point_to_arm,
    map_pose_floor,
    map_pose_xytheta,
)
from robot.controller.controller import Controller
from robot.controller.rm_controller import RmController
from robot.single_rm_mobile_robot import SingleRmMobileRobot


def _map_pose(x=1.0, y=2.0, theta=math.pi / 2, floor=1, valid=True):
    return {
        "frame_id": "map",
        "pose": {"x": x, "y": y, "theta": theta},
        "valid": valid,
        "pose_source": "test",
        "received_at_ns": 1,
        "current_floor": floor,
        "move_status": "idle",
        "estop_state": False,
        "error_code": 0,
    }


class FakeBase(Controller):
    KIND = "base"
    OBSERVATIONS = ("map_pose",)

    def __init__(self, pose):
        super().__init__("base")
        self.pose = pose

    def connect(self):
        pass

    def disconnect(self):
        pass

    def read(self, observation):
        if observation != "map_pose":
            raise ValueError(f"unknown observation {observation!r}")
        return dict(self.pose)

    def execute(self, operation, target):
        return {"state": "accepted"}

    def stop(self):
        pass


class ArmChannel:
    healthy = True

    def __init__(self):
        self.sent = []

    def send_json(self, packet):
        self.sent.append(packet)


class JointStream:
    def __init__(self, joint):
        self.joint = np.asarray(joint, dtype=np.float64)

    def snapshot(self):
        return {"joint_rad": self.joint.copy(), "age": 0.01}


RM_CONFIG = {
    "driver": "rm65",
    "host": "192.0.2.10",
    "port": 8080,
    "udp_port": 8089,
    "tcp_offset_m": [0.0, 0.0, 0.20],
    "control": {"max_joint_speed_rad_s": 1.0},
}
INITIAL_JOINT = np.array([0.0, -1.5708, 0.0, 0.0, 0.0, 0.0])


def test_map_point_conversion_round_trip_preserves_z_and_floor_label():
    state = _map_pose(1.0, 2.0, math.pi / 2, floor=1)
    point_arm = np.array([0.5, 0.2, 0.3])
    point_map = arm_point_to_map(point_arm, state, np.eye(4))
    assert np.allclose(point_map, [0.8, 2.5, 0.3])
    assert np.allclose(map_point_to_arm(point_map, state, np.eye(4)), point_arm)
    assert map_pose_floor(state) == "1"


def test_side_mount_conversion_uses_rotation_and_offset_when_base_turns():
    base_arm = np.array([[0.0, 1.0, 0.0, 0.25], [0.0, 0.0, 1.0, -0.1], [1.0, 0.0, 0.0, 0.7], [0.0, 0.0, 0.0, 1.0]])
    # Arm -X is gravity down, but the full mounting rotation and offset still matter.
    arm_point = np.array([1.0, 0.0, 0.0])
    turned = _map_pose(0.0, 0.0, math.pi / 2)
    map_point = arm_point_to_map(arm_point, turned, base_arm)
    assert np.allclose(map_point, [0.1, 0.25, 1.7])
    assert np.allclose(map_point_to_arm(map_point, turned, base_arm), arm_point)
    assert not np.allclose(map_point_to_arm(map_point, _map_pose(0.0, 0.0, 0.0), base_arm), arm_point)
    pose = {"value": _map_pose(0.0, 0.0, 0.0)}
    targets = []
    tracker = MapTargetTracker(
        read_map_pose=lambda: pose["value"],
        set_arm_target=lambda point: targets.append(point.copy()),
        base_arm_transform=base_arm,
        poll_hz=None,
    )
    tracker.execute({"frame": "arm_base", "point": arm_point.tolist()})
    pose["value"] = turned
    tracker.refresh_pose()
    tracker.tick()
    assert not np.allclose(targets[-1], arm_point)
    assert np.allclose(
        targets[-1], map_point_to_arm(arm_point_to_map(arm_point, _map_pose(0, 0, 0), base_arm), turned, base_arm)
    )


def test_map_tracking_requires_mount_calibration():
    tracker = MapTargetTracker(read_map_pose=lambda: _map_pose(), set_arm_target=lambda point: None, poll_hz=None)
    assert tracker.status()["reason"] == "mount_transform_unconfigured"
    with pytest.raises(RuntimeError, match="calibrated T_base_arm"):
        tracker.execute({"frame": "map", "point": [1.0, 2.0, 0.3]})


@pytest.mark.parametrize(
    "state",
    [
        _map_pose(valid=False),
        {"frame_id": "map", "pose": {"x": 0.0, "y": 0.0}, "valid": True},
        {"frame_id": "map", "pose": {"x": float("nan"), "y": 0.0, "theta": 0.0}, "valid": True},
        {"frame_id": "odom", "pose": {"x": 0.0, "y": 0.0, "theta": 0.0}, "valid": True},
    ],
)
def test_map_pose_validation_rejects_invalid_state(state):
    with pytest.raises(ValueError):
        map_pose_xytheta(state)


def test_tracker_anchors_updates_and_cancels():
    now = [0.0]
    pose = {"value": _map_pose(1.0, 2.0, math.pi / 2, floor=1)}
    targets = []
    tracker = MapTargetTracker(
        read_map_pose=lambda: pose["value"],
        set_arm_target=lambda point: targets.append(None if point is None else point.copy()),
        base_arm_transform=np.eye(4),
        poll_hz=None,
        max_age_s=1.0,
        clock=lambda: now[0],
    )
    result = tracker.execute({"frame": "arm_base", "point": [0.5, 0.2, 0.3]})
    assert result["state"] == "accepted"
    assert np.allclose(result["target_map"], [0.8, 2.5, 0.3])
    assert np.allclose(targets[-1], [0.5, 0.2, 0.3])
    status = tracker.status()
    assert status["enabled"] is True
    assert status["map_pose_valid"] is True
    assert np.allclose(status["target_map"], [0.8, 2.5, 0.3])

    pose["value"] = _map_pose(1.2, 2.1, 0.0, floor=1)
    tracker.refresh_pose()
    now[0] = 0.1
    tracker.tick()
    assert np.allclose(targets[-1], [-0.4, 0.4, 0.3])
    assert np.allclose(tracker.status()["target_arm_base"], [-0.4, 0.4, 0.3])

    tracker.cancel(clear_arm=True)
    assert targets[-1] is None
    assert tracker.status()["enabled"] is False
    calls = len(targets)
    tracker.cancel(clear_arm=True)
    assert len(targets) == calls


def test_tracker_holds_on_floor_change_and_stale_pose():
    now = [0.0]
    pose = {"value": _map_pose(1.0, 2.0, 0.0, floor=1)}
    targets = []
    tracker = MapTargetTracker(
        read_map_pose=lambda: pose["value"],
        set_arm_target=lambda point: targets.append(point),
        base_arm_transform=np.eye(4),
        poll_hz=None,
        max_age_s=1.0,
        clock=lambda: now[0],
    )
    tracker.execute({"frame": "arm_base", "point": [0.5, 0.0, 0.3]})
    targets.clear()

    pose["value"] = _map_pose(1.0, 2.0, 0.0, floor=2)
    tracker.refresh_pose()
    now[0] = 0.1
    tracker.tick()
    assert targets == []
    status = tracker.status()
    assert status["reason"] == "floor_changed"
    assert status["map_pose_valid"] is False

    pose["value"] = _map_pose(1.0, 2.0, 0.0, floor=1)
    tracker.refresh_pose()
    now[0] = 2.1
    tracker.tick()
    assert targets == []
    status = tracker.status()
    assert status["reason"] == "map_pose_stale"
    assert status["map_pose_age_s"] == pytest.approx(2.0)


def test_tracker_rejects_bad_payload_and_invalid_pose():
    tracker = MapTargetTracker(
        read_map_pose=lambda: _map_pose(valid=False),
        set_arm_target=lambda point: None,
        base_arm_transform=np.eye(4),
        poll_hz=None,
    )
    with pytest.raises(RuntimeError, match="map pose unavailable"):
        tracker.execute({"frame": "map", "point": [1.0, 2.0, 0.3]})
    for target in (
        [1.0, 2.0, 0.3],
        {"frame": "world", "point": [1.0, 2.0, 0.3]},
        {"frame": "map", "point": [1.0, 2.0]},
    ):
        with pytest.raises(ValueError):
            tracker.execute(target)
    tracker.close()


def test_tracker_background_poller_refreshes_cached_pose():
    pose = {"value": _map_pose(1.0, 2.0, 0.0, floor=1)}
    tracker = MapTargetTracker(
        read_map_pose=lambda: pose["value"],
        set_arm_target=lambda point: None,
        base_arm_transform=np.eye(4),
        poll_hz=100.0,
        max_age_s=1.0,
    )
    try:
        tracker.execute({"frame": "map", "point": [1.0, 2.0, 0.3]})
        pose["value"] = _map_pose(3.0, 2.0, 0.0, floor=1)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            status = tracker.status()
            if status["map_pose"] is not None and status["map_pose"]["pose"]["x"] == 3.0:
                break
            time.sleep(0.01)
        assert tracker.status()["map_pose"]["pose"]["x"] == 3.0
    finally:
        tracker.close()


def test_single_rm_mobile_track_map_target_updates_arm_and_yields_to_manual_control():
    config = {
        "name": "rm01",
        "controllers": {
            "arm": RM_CONFIG,
            "base": {"driver": "water", "host": "192.0.2.11", "port": 31001},
        },
        "map_tracking": {"T_base_arm": np.eye(4).tolist()},
    }
    robot = SingleRmMobileRobot(config)
    arm = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(INITIAL_JOINT))
    base = FakeBase(_map_pose(1.0, 2.0, math.pi / 2, floor=1))
    robot.controllers["arm"] = arm
    robot.controllers["base"] = base
    robot.ready = True
    try:
        result = robot.execute("robot", "track_map_target", {"frame": "arm_base", "point": [0.5, 0.0, 0.2]})
        assert result["state"] == "accepted"
        assert np.allclose(result["target_map"], [1.0, 2.5, 0.2])
        assert np.allclose(arm._tracking_target, [0.5, 0.0, 0.2])
        status = robot.observe("map_tracking", "status")
        assert status["enabled"] is True
        assert status["map_pose_valid"] is True
        assert np.allclose(status["target_arm_base"], [0.5, 0.0, 0.2])

        base.pose = _map_pose(1.2, 2.1, 0.0, floor=1)
        robot._map_tracker.refresh_pose()
        robot.tick(1.0 / 30.0)
        assert np.allclose(arm._tracking_target, [-0.2, 0.4, 0.2])
        assert np.allclose(robot.observe("map_tracking", "status")["target_arm_base"], [-0.2, 0.4, 0.2])

        robot.execute("arm", "gripper_target", 0.5)
        assert robot.observe("map_tracking", "status")["enabled"] is True

        robot.execute("arm", "joint_target", INITIAL_JOINT.tolist())
        assert robot.observe("map_tracking", "status")["enabled"] is False
        assert arm._tracking_target is None

        robot.execute("robot", "track_map_target", {"frame": "map", "point": [1.0, 2.5, 0.2]})
        assert robot.observe("map_tracking", "status")["enabled"] is True
        robot.execute("robot", "track_map_target", None)
        assert robot.observe("map_tracking", "status")["enabled"] is False
        assert arm._tracking_target is None

        robot.execute("robot", "track_map_target", {"frame": "map", "point": [1.0, 2.5, 0.2]})
        robot.reset()
        assert robot.observe("map_tracking", "status")["enabled"] is False
        assert arm._tracking_target is None

        robot.execute("robot", "track_map_target", {"frame": "map", "point": [1.0, 2.5, 0.2]})
        robot.safe_stop()
        assert robot.observe("map_tracking", "status")["enabled"] is False
    finally:
        robot.safe_stop()


def test_map_tracking_sensor_reads_tracker_status():
    tracker = MapTargetTracker(
        read_map_pose=lambda: _map_pose(),
        set_arm_target=lambda point: None,
        poll_hz=None,
    )
    sensor = MapTrackingSensor("map_tracking", tracker)
    assert sensor.read("status")["enabled"] is False
    with pytest.raises(ValueError, match="unknown tracking observation"):
        sensor.read("map_pose")


def test_map_tracking_updates_target_when_arm_mount_moves():
    mount = np.eye(4)
    targets = []
    tracker = MapTargetTracker(
        read_map_pose=lambda: _map_pose(0, 0, 0),
        set_arm_target=lambda point: targets.append(point.copy()),
        base_arm_transform=lambda: mount.copy(),
        poll_hz=None,
    )
    tracker.execute({"frame": "arm_base", "point": [0.4, 0, 0.3]})
    mount[2, 3] = 0.2
    tracker.refresh_pose()
    tracker.tick()
    assert np.allclose(targets[-1], [0.4, 0, 0.1])
    assert tracker.status()["reason"] is None
