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

"""Exercise the actual MotrixSim world through existing robot and Edge contracts."""

import json
import os
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import TimeoutError as FutureTimeoutError
from pathlib import Path
from threading import Event

import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient
from robot import build_robot
from robot.kinematics.transforms import pose7_to_transform
from server.assembly_server import create_assembly_app

from motrix_edge.adapter.assembly_client import AssemblyClient

ROOT = Path(__file__).resolve().parents[1]


def stl_vertices(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * count
    return np.array([struct.unpack_from("<9f", data, 96 + 50 * i) for i in range(count)]).reshape(-1, 3)


def config(*, camera=False, viewer=False):
    cfg = yaml.safe_load((ROOT / "src/config/sim_single_rm_mobile.yml").read_text())["robot"]
    cfg["simulation"]["viewer"] = viewer
    cfg["simulation"]["scene_seed"] = 148
    if not camera:
        cfg["sensors"] = {}
        cfg.pop("scene")
    return cfg


@pytest.fixture
def robot(request):
    pytest.importorskip("motrixsim")
    cfg = config()
    cfg["simulation"]["product_jitter_m"] = getattr(request, "param", 0.05)
    result = build_robot(cfg)
    result.connect()
    try:
        yield result
    finally:
        result.disconnect()


def test_shared_clock_reads_and_reconnect(robot):
    assert robot.observe("base", "map_pose")["pose"]["x"] == pytest.approx(-1.81, abs=1e-5)
    for _ in range(3):
        robot.tick(0.003)
    assert robot.world.steps == 4
    assert robot.world.time == pytest.approx(0.008)
    for _ in range(10):
        robot.observe("arm", "joint")
        robot.observe("base", "map_pose")
        robot.observe("lift", "position")
    assert robot.world.steps == 4
    robot.tick(0.001)
    assert robot.world.steps == 5
    robot.disconnect()
    assert robot.world.model is None
    robot.connect()
    assert robot.world.time == 0
    assert robot.observe("base", "map_pose")["pose"]["x"] == pytest.approx(-1.81, abs=1e-5)
    assert robot.observe("lift", "position") == pytest.approx(robot.world.initial_lift, abs=1e-6)


def test_targets_are_physics_driven_and_stop_holds(robot):
    before = robot.observe("arm", "joint").copy()
    initial_x = robot.observe("base", "map_pose")["pose"]["x"]
    robot.execute("arm", "joint_target", [0.2, 0, 0, 0, 0, 0])
    np.testing.assert_array_equal(robot.observe("arm", "joint"), before)
    robot.execute("lift", "position_target", 0.4)
    robot.execute("base", "move_delta", {"forward_m": 0.1})
    for _ in range(200):
        robot.tick(0.02)
    assert robot.observe("arm", "joint")[0] == pytest.approx(0.2, abs=0.01)
    assert robot.observe("lift", "position") == pytest.approx(0.4, abs=0.015)
    assert robot.observe("base", "map_pose")["pose"]["x"] == pytest.approx(initial_x + 0.1, abs=0.035)
    assert robot.observe("base", "move_delta_status")["state"] == "succeeded"
    robot.execute("arm", "joint_target", [1, 0, 0, 0, 0, 0])
    robot.safe_stop()
    stopped = robot.observe("arm", "joint")[0]
    for _ in range(30):
        robot.tick(0.02)
    assert robot.observe("arm", "joint")[0] == pytest.approx(stopped, abs=0.03)
    assert robot.reset()["components"] == ["arm"]


def test_sim_arm_move_completion_and_reconnect(robot):
    receipt = robot.execute("arm", "joint_target", [0.2, -1.3, 0, 0, 0, 0])
    assert robot.observe("arm", "move_status")["state"] == "accepted"
    for _ in range(100):
        robot.tick(0.02)
    status = robot.observe("arm", "move_status")
    assert status["move_id"] == receipt["move_id"]
    assert status["state"] == "succeeded"
    assert status["max_joint_error_rad"] < status["joint_tolerance_rad"]
    robot.disconnect()
    robot.connect()
    assert robot.observe("arm", "move_status")["state"] == "idle"


def test_grasp_posture_retracts_for_logged_neck_height(robot):
    """A high neck is reachable if the arm need not keep its observation reach."""
    from robot.composition.tool_alignment import base_tool_delta

    arm = robot.controllers["arm"]
    observed_joint = [-0.0339047, -1.4961483, 0.5092759, 0.0148086, 1.0082659, -0.0198168]
    for name, value in zip(arm.JOINTS, observed_joint):
        robot.world.initialize_joint(name, value)
    point = [0.468, -0.0205, 0.722]
    posture = arm.plan_level_tool(point)
    assert posture["planar_retraction_m"] >= 0.08
    assert abs(posture["planned_grip_center"][0] - point[0]) <= 0.005
    joint = np.asarray(posture["joint"])
    center, _, _ = arm.grip_center(joint)
    alignment = base_tool_delta(point, center, arm.tcp_transform(joint)[:3, 2], robot._read_mount_transform())
    assert alignment["state"] == "move"
    assert 0 < alignment["delta"]["forward_m"] <= 0.2


def test_sim_gravity_error_within_tolerance_can_settle(robot):
    robot.controllers["arm"].move_timeout_s = 1.5
    robot.execute("arm", "joint_target", [0.2, 0, 0, 0, 0, 0])
    for _ in range(80):
        robot.tick(0.02)
    status = robot.observe("arm", "move_status")
    assert status["state"] == "succeeded"
    assert 0.01 < status["max_joint_error_rad"] < status["joint_tolerance_rad"]


def test_dynamic_scene_arm_matches_existing_fk(robot):
    q = [0.2, -0.3, 0.4, -0.1, 0.3, 0.2]
    for name, value in zip(robot.controllers["arm"].JOINTS, q):
        robot.world.initialize_joint(name, value)
    arm_base = pose7_to_transform(robot.world.link_pose("arm_base"))
    actual = pose7_to_transform(robot.world.link_pose("Link6"))
    expected = arm_base @ robot.controllers["arm"].flange_transform()
    np.testing.assert_allclose(actual, expected, atol=2e-6)
    mount = robot._read_mount_transform()
    robot.world.initialize_joint("lift", robot.world.initial_lift + 0.2)
    assert robot._read_mount_transform()[2, 3] - mount[2, 3] == pytest.approx(0.2, abs=1e-6)


def test_forward_approach_keeps_observed_target_in_front_of_arm(robot):
    # Reproduce the reported bottle-cap observation at the initial base pose.
    mount = robot._read_mount_transform()
    np.testing.assert_allclose(mount[:3, 2], [1, 0, 0], atol=1e-5)
    for i in range(50):
        assert robot.world.link_pose(f"product_{i:02d}")[0] > 1.2
    robot.execute("robot", "track_map_target", {"frame": "arm_base", "point": [0.466, -0.179, 1.257]})
    initial = robot.observe("map_tracking", "status")
    initial_x = robot.observe("base", "map_pose")["pose"]["x"]
    assert initial["target_map"][0] == pytest.approx(initial_x + 1.29505, abs=1e-4)
    robot.execute("base", "move_delta", {"forward_m": 0.25})
    for _ in range(250):
        robot.tick(0.02)
        target = robot.observe("map_tracking", "status")
        np.testing.assert_allclose(target["target_map"], initial["target_map"])
        assert target["target_arm_base"][2] > 0.9
        assert abs(robot.observe("base", "map_pose")["pose"]["theta"]) < 0.01
        joints = robot.observe("arm", "joint")
        limits = robot.controllers["arm"].kinematics.joint_limits
        assert np.min(np.minimum(joints - limits[:, 0], limits[:, 1] - joints)) > 0.2
    assert robot.observe("base", "move_delta_status")["state"] == "succeeded"
    assert robot.observe("base", "map_pose")["pose"]["x"] == pytest.approx(initial_x + 0.25, abs=0.035)
    assert target["target_arm_base"][2] < initial["target_arm_base"][2] - 0.2


def test_stocked_shelves_keep_all_products_supported(robot):
    def positions():
        return np.array([robot.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])

    before = positions()
    for _ in range(100):
        robot.tick(0.02)
    after = positions()
    assert np.all(np.isfinite(after))
    assert np.max(np.linalg.norm(after[:, :2] - before[:, :2], axis=1)) < 0.02
    assert np.max(np.abs(after[:, 2] - before[:, 2])) < 0.03


def test_market_start_distance_and_seeded_product_jitter(robot):
    source = ET.parse(ROOT / "assets/objects/market/mjcf/market/market.xml")
    nominal = np.array(
        [
            [float(value) for value in source.find(f"./worldbody/body[@name='product_{i:02d}']").get("pos").split()]
            for i in range(50)
        ]
    )
    actual = np.array([robot.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])
    offsets = actual - nominal
    assert np.max(np.linalg.norm(offsets[:, :2], axis=1)) <= 0.05 + 1e-6
    np.testing.assert_allclose(offsets[:, 2], 0, atol=1e-6)
    assert np.count_nonzero(np.linalg.norm(offsets[:, :2], axis=1) > 0.01) > 25
    # Shelf metadata gives a 0.1592 m half-depth along world X.
    shelf_front_x = robot.world.link_pose("shelf_2")[0] - 0.1592
    base_x = robot.observe("base", "map_pose")["pose"]["x"]
    assert shelf_front_x - base_x == pytest.approx(3.0, abs=0.01)
    assert robot.world.scene_seed == 148

    same = build_robot(config())
    changed_config = config()
    changed_config["simulation"]["scene_seed"] = 149
    changed = build_robot(changed_config)
    try:
        same.connect()
        changed.connect()
        repeated = np.array([same.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])
        different = np.array([changed.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])
        np.testing.assert_array_equal(actual, repeated)
        assert not np.array_equal(actual, different)
    finally:
        same.disconnect()
        changed.disconnect()


def test_reset_scene_restores_robot_and_replays_product_layout(robot):
    assert "reset_scene" in {entry["name"] for entry in robot.manifest()["compositions"]}
    initial = np.array([robot.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])
    robot.execute("arm", "joint_target", [0.2, 0, 0, 0, 0, 0])
    robot.execute("lift", "position_target", 0.4)
    robot.execute("base", "move_delta", {"forward_m": 0.2})
    for _ in range(80):
        robot.tick(0.02)
    assert robot.world.time > 0
    assert robot.observe("base", "map_pose")["pose"]["x"] > -1.81

    with pytest.raises(ValueError):
        robot.execute("robot", "reset_scene", {"seed": True})
    assert robot.world.time > 0
    result = robot.execute("robot", "reset_scene", {"seed": 148})
    assert result["state"] == "succeeded"
    assert result["scene_seed"] == 148
    assert result["base_pose"]["x"] == pytest.approx(-1.81, abs=1e-5)
    assert robot.world.time == 0
    assert robot.observe("base", "move_delta_status")["state"] == "idle"
    assert robot.observe("lift", "position") == pytest.approx(robot.world.initial_lift, abs=1e-6)
    np.testing.assert_allclose(robot.observe("arm", "joint"), robot.controllers["arm"].init_joint, atol=1e-6)
    np.testing.assert_array_equal(initial, [robot.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])

    robot.execute("robot", "reset_scene", {"seed": 149})
    changed = np.array([robot.world.link_pose(f"product_{i:02d}")[:3] for i in range(50)])
    assert not np.array_equal(initial, changed)
    assert robot.execute("robot", "reset_scene", None)["scene_seed"] == 148


def test_reset_scene_drops_old_camera_snapshot():
    pytest.importorskip("motrixsim")
    robot = build_robot(config(camera=True))
    try:
        robot.connect()
        old_id = robot.observe("scene", "snapshot")["snapshot_id"]
        result = robot.execute("robot", "reset_scene", {"seed": 7})
        assert result["scene_seed"] == 7
        with pytest.raises(ValueError, match="snapshot"):
            robot.execute("robot", "pixel_to_point", {"snapshot_id": old_id, "u": 160, "v": 120, "frame": "camera"})
        assert robot.observe("scene", "snapshot")["snapshot_id"] != old_id
    finally:
        robot.disconnect()


def test_requests_wait_for_scene_reset(monkeypatch):
    pytest.importorskip("motrixsim")
    robot = build_robot(config(camera=True))
    paused = Event()
    resume = Event()
    robot.connect()
    original_connect = robot.connect

    def paused_connect():
        paused.set()
        assert resume.wait(5)
        original_connect()

    monkeypatch.setattr(robot, "connect", paused_connect)
    try:
        with ThreadPoolExecutor(max_workers=4) as executor:
            reset = executor.submit(robot.execute, "robot", "reset_scene", {"seed": 7})
            assert paused.wait(5)
            stream = executor.submit(robot.observe_stream, "camera/wrist", "frame", "color")
            observation = executor.submit(robot.observe, "base", "map_pose")
            command = executor.submit(robot.execute, "arm", "joint_target", [0.1, 0, 0, 0, 0, 0])
            with pytest.raises(FutureTimeoutError):
                stream.result(timeout=0.1)
            resume.set()
            assert reset.result(timeout=5)["scene_seed"] == 7
            assert stream.result(timeout=5)[1] == "image/jpeg"
            assert observation.result(timeout=5)["pose"]["x"] == pytest.approx(-1.81, abs=1e-5)
            assert command.result(timeout=5)["state"] == "accepted"
    finally:
        resume.set()
        robot.disconnect()


def test_reset_scene_samples_fresh_seed_without_configured_seed():
    pytest.importorskip("motrixsim")
    cfg = config()
    del cfg["simulation"]["scene_seed"]
    robot = build_robot(cfg)
    try:
        robot.connect()
        first = robot.world.scene_seed
        second = robot.execute("robot", "reset_scene", None)["scene_seed"]
        assert second != first
        assert robot.execute("robot", "reset_scene", {"seed": 148})["scene_seed"] == 148
        assert robot.execute("robot", "reset_scene", None)["scene_seed"] != 148
    finally:
        robot.disconnect()


def test_initial_arm_base_underside_is_618mm_above_chassis(robot):
    resources = ROOT / "assets/robots/rm_mobile/mjcf/robot/resources/src"
    arm = stl_vertices(resources / "rm_description/meshes/rm_65_arm/rm65_base_link.STL")
    chassis = stl_vertices(resources / "rm_Lifting_robot_65B_jaw_description/meshes/base_link.STL")

    def height_gap():
        arm_frame = pose7_to_transform(robot.world.link_pose("arm_base"))
        chassis_frame = pose7_to_transform(robot.world.link_pose("base_link"))
        arm_world = arm @ arm_frame[:3, :3].T + arm_frame[:3, 3]
        chassis_world = chassis @ chassis_frame[:3, :3].T + chassis_frame[:3, 3]
        return arm_world[:, 2].min() - chassis_world[:, 2].max()

    assert height_gap() == pytest.approx(0.618, abs=1e-5)
    for _ in range(50):
        robot.tick(0.02)
    assert height_gap() == pytest.approx(0.618, abs=0.001)
    robot.world.initialize_joint("lift", robot.world.initial_lift + 0.1)
    assert height_gap() == pytest.approx(0.718, abs=1e-5)


def test_gripper_linkage_open_close_and_stop(robot):
    names = [f"4C2_Joint{i}" for i in range(1, 7)]

    def finger_distance():
        return np.linalg.norm(robot.world.link_pose("4C2_Link5")[:3] - robot.world.link_pose("4C2_Link6")[:3])

    opened_distance = finger_distance()
    assert robot.observe("arm", "gripper") == pytest.approx(1)
    for target in (0, 0.5, 1):
        before = robot.world.positions(names)
        robot.execute("arm", "gripper_target", target)
        np.testing.assert_array_equal(robot.world.positions(names), before)
        for _ in range(75):
            robot.tick(0.02)
        angles = robot.world.positions(names)
        assert robot.observe("arm", "gripper") == pytest.approx(target, abs=0.02)
        np.testing.assert_allclose(angles, angles[0] * np.array([1, 1, -1, -1, 1, 1]), atol=0.01)
        if target == 0:
            assert finger_distance() < opened_distance * 0.4
        if target == 1:
            assert finger_distance() == pytest.approx(opened_distance, abs=0.002)
    robot.execute("arm", "gripper_target", 0)
    robot.tick(0.02)
    robot.safe_stop()
    stopped = robot.observe("arm", "gripper")
    for _ in range(50):
        robot.tick(0.02)
    assert robot.observe("arm", "gripper") == pytest.approx(stopped, abs=0.03)
    robot.execute("arm", "gripper_target", 0)
    for _ in range(75):
        robot.tick(0.02)
    assert robot.observe("arm", "gripper") == pytest.approx(0, abs=0.02)
    robot.disconnect()
    robot.connect()
    np.testing.assert_allclose(robot.world.positions(names), 0.82 * np.array([1, 1, -1, -1, 1, 1]), atol=1e-6)


def test_gripper_geometry_matches_mesh_faces_and_tcp(robot):
    resources = ROOT / "assets/robots/rm_mobile/mjcf/robot/resources/src/rm_Lifting_robot_65B_jaw_description/meshes"
    for i in (5, 6):
        vertices = stl_vertices(resources / f"4C2_Link{i}.STL")
        inner_x = (max if i == 5 else min)(vertices[:, 0])
        face = vertices[np.abs(vertices[:, 0] - inner_x) < 1e-7]
        expected = (face.min(axis=0) + face.max(axis=0)) / 2
        np.testing.assert_allclose(robot.world.model.get_site(f"4C2_Link{i}_pad_center").local_pos, expected, atol=1e-7)
    for q in ([0] * 6, [0.2, -0.3, 0.4, -0.1, 0.3, 0.2]):
        for name, angle in zip(robot.controllers["arm"].JOINTS, q):
            robot.world.initialize_joint(name, angle)
        for opening in np.linspace(0, 0.82, 9):
            for i in range(1, 7):
                robot.world.initialize_joint(f"4C2_Joint{i}", (-1 if i in (3, 4) else 1) * opening, actuated=i == 1)
            state = robot.observe("arm", "gripper_geometry")
            center = np.array(state["T_flange_grip_center"])[:3, 3]
            assert 0.126 < center[2] < 0.133
            assert np.linalg.norm(state["tcp_to_grip_center_m"]) < 0.004
            assert np.linalg.norm(center - [0, 0, 0.20]) > 0.067
    assert robot.world.steps == 0


def test_wahaha_neck_holds_gripper_without_linkage_distortion(robot):
    arm = robot.controllers["arm"]
    for i in range(1, 7):
        robot.world.initialize_joint(f"4C2_Joint{i}", (-1 if i in (3, 4) else 1) * 0.38, actuated=i == 1)
    pads = [robot.world.site_pose(f"4C2_Link{i}_pad_center")[:3] for i in (5, 6)]
    # Put the pinned Wahaha neck cylinder (z=.1982) between the fingers.
    bottle = robot.world.model.get_body("product_20").floatingbase
    bottle.set_translation(robot.world.data, np.mean(pads, axis=0) - [0, 0, 0.1982])
    robot.world.model.forward_kinematic(robot.world.data)
    arm.execute("gripper_target", 0)
    for _ in range(50):
        robot.tick(0.02)
    joints = robot.world.positions(tuple(f"4C2_Joint{i}" for i in range(1, 7)))
    expected = joints[0] * np.array([1, 1, -1, -1, 1, 1])
    assert np.max(np.abs(joints - expected)) < 0.03
    assert arm.read("gripper") > 0.3
    bottle_z = robot.world.link_pose("product_20")[2]
    lift = robot.observe("lift", "position")
    robot.execute("lift", "position_target", lift + 0.05)
    for _ in range(65):
        robot.tick(0.02)
    lift_delta = robot.observe("lift", "position") - lift
    bottle_delta = robot.world.link_pose("product_20")[2] - bottle_z
    assert lift_delta > 0.045
    assert bottle_delta >= lift_delta - 0.005
    for _ in range(50):
        robot.tick(0.02)
    assert robot.world.link_pose("product_20")[2] - bottle_z >= lift_delta - 0.005
    assert arm.read("gripper") > 0.3
    assert "gripper_contacts" not in arm.OBSERVATIONS
    with pytest.raises(ValueError, match="unsupported observation"):
        robot.observe("arm", "gripper_contacts")


def test_gripper_mounting_faces_meet_at_standard_flange(robot):
    resources = ROOT / "assets/robots/rm_mobile/mjcf/robot/resources/src"

    flange_vertices = stl_vertices(resources / "rm_description/meshes/rm_65_arm/rm65_link6.STL")
    gripper_vertices = stl_vertices(resources / "rm_Lifting_robot_65B_jaw_description/meshes/4C2_baselink.STL")
    for q in ([0] * 6, [0.2, -0.3, 0.4, -0.1, 0.3, 0.2]):
        for name, angle in zip(robot.controllers["arm"].JOINTS, q):
            robot.world.initialize_joint(name, angle)
        flange = pose7_to_transform(robot.world.link_pose("Link6"))
        gripper = pose7_to_transform(robot.world.link_pose("4C2_baselink"))
        relative = np.linalg.inv(flange) @ gripper
        np.testing.assert_allclose(relative[:3, 3], 0, atol=1e-6)
        np.testing.assert_allclose(relative[:3, 2], [0, 0, 1], atol=1e-6)
        mounted_vertices = gripper_vertices @ relative[:3, :3].T + relative[:3, 3]
        assert mounted_vertices[:, 2].min() == pytest.approx(flange_vertices[:, 2].max(), abs=1e-6)


def test_wrist_optical_pose_matches_real_handeye_calibration(robot):
    real = yaml.safe_load((ROOT / "src/config/single_rm_mobile.yml").read_text())["robot"]
    assert config()["calibration"]["frames"] == real["calibration"]["frames"]
    frames = json.loads((ROOT / "src/config" / real["calibration"]["frames"]).read_text())
    mount = np.array(frames["cameras"]["cam_wrist"]["T_flange_cam"]).reshape(4, 4)
    render_to_optical = np.diag([1, -1, -1, 1])
    for q in ([0] * 6, [0.2, -0.3, 0.4, -0.1, 0.3, 0.2]):
        for name, angle in zip(robot.controllers["arm"].JOINTS, q):
            robot.world.initialize_joint(name, angle)
        flange = pose7_to_transform(robot.world.link_pose("Link6"))
        camera = pose7_to_transform(robot.world.model.cameras["wrist_color"].get_pose(robot.world.data))
        optical = camera @ render_to_optical
        np.testing.assert_allclose(optical, flange @ mount, atol=2e-6)


def test_map_target_tracks_lift_without_background_clock(robot):
    robot.execute("robot", "track_map_target", {"frame": "arm_base", "point": [0.5, 0.1, 0.3]})
    first = robot.observe("map_tracking", "status")
    robot.world.initialize_joint("lift", 0.5)
    robot.prepare_tick(0.02)
    second = robot.observe("map_tracking", "status")
    np.testing.assert_allclose(first["target_map"], second["target_map"])
    assert not np.allclose(first["target_arm_base"], second["target_arm_base"])
    robot.execute("arm", "joint_target", [0] * 6)
    assert robot.observe("map_tracking", "status")["enabled"] is False


def test_navigation_timeout_cancel_and_validation(robot):
    with pytest.raises(ValueError):
        robot.execute(
            "base", "navigate_to_pose", {"map_id": "other", "floor": 0, "x": 0, "y": 0, "yaw": 0, "timeout_s": 1}
        )
    target = {"map_id": "simulation", "floor": 0, "x": 2, "y": 0, "yaw": 0, "timeout_s": 0.1}
    robot.execute("base", "navigate_to_pose", target)
    with pytest.raises(RuntimeError):
        robot.execute("base", "move_delta", {"forward_m": 0.1})
    for _ in range(8):
        robot.tick(0.02)
    assert robot.observe("base", "navigation_status")["reason"] == "timeout"
    robot.execute("base", "navigate_to_pose", target)
    robot.execute("base", "stop", None)
    assert robot.observe("base", "navigation_status")["state"] == "canceled"
    for dt in (0, -1, float("nan"), 2):
        with pytest.raises(ValueError):
            robot.tick(dt)


def test_http_uses_unchanged_edge_client():
    pytest.importorskip("motrixsim")
    robot = build_robot(config())
    with TestClient(create_assembly_app(robot, control_hz=50)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        assert edge.health()["ready"]
        assert edge.observe("base", "map_pose")["pose_source"] == "motrixsim/ground_truth"
        receipt = edge.execute("arm", "joint_target", [0.1, 0, 0, 0, 0, 0])
        assert receipt["state"] == "accepted"
        assert edge.observe("arm", "move_status")["move_id"] == receipt["move_id"]
        assert len(edge.observe("arm", "joint")) == 6
        assert edge.observe("arm", "gripper_geometry")["frame"] == "flange"
        assert "gripper_contacts" not in robot.controllers["arm"].OBSERVATIONS
        assert http.get("/v2/observations", params={"component": "arm", "name": "gripper_contacts"}).status_code == 422
        assert {"name": "reset_scene"} in http.post("/v2/discover").json()["compositions"]
        reset = edge.execute("robot", "reset_scene", {"seed": 17})
        assert reset["state"] == "succeeded"
        assert reset["scene_seed"] == 17
        assert edge.observe("base", "map_pose")["pose"]["x"] == pytest.approx(-1.81, abs=1e-5)
    assert robot.world.model is None


def test_sim_tool_center_reports_measured_pad_geometry(robot):
    center = robot.observe("arm", "grip_center")
    geometry = robot.observe("arm", "gripper_geometry")
    assert center["source"] == "simulation_mesh_pad_centers"
    assert center["finger_spacing_m"] == pytest.approx(geometry["pad_center_distance_m"])
    assert len(center["point"]) == 3
    assert len(center["axis"]) == 3


def test_failed_connect_releases_world(monkeypatch):
    robot = build_robot(config())

    def fail():
        raise RuntimeError("device failure")

    monkeypatch.setattr(robot.controllers["base"], "connect", fail)
    with pytest.raises(RuntimeError, match="device failure"):
        robot.connect()
    assert not robot.ready
    assert robot.world.model is None
    robot.disconnect()


def test_viewer_config_and_startup_failure_cleanup(monkeypatch):
    from robot.simulation.world import SimulationWorld

    with pytest.raises(ValueError, match="viewer must be a boolean"):
        SimulationWorld({"viewer": "true"})
    robot = build_robot(config(viewer=True))

    def fail():
        assert robot.ready  # The viewer also starts when there are no camera sensors.
        raise RuntimeError("display unavailable")

    monkeypatch.setattr(robot.world, "start_renderer", fail)
    with pytest.raises(RuntimeError, match="display unavailable"):
        robot.connect()
    assert not robot.ready
    assert robot.world.model is None


@pytest.mark.skipif(os.environ.get("MOTRIX_TEST_VIEWER") != "1", reason="requires a desktop display and Vulkan")
def test_native_viewer_camera_independence_and_close():
    robot = build_robot(config(camera=True, viewer=True))
    try:
        robot.connect()
        world = robot.world
        wrist_pose = world.model.cameras["wrist_color"].get_pose(world.data).copy()
        intrinsics = robot.observe("camera/wrist", "intrinsics")
        assert robot.observe("camera/wrist", "frame")["color"].shape == (240, 320, 3)

        def move_view():
            original = world._renderer.system_camera.pose.copy()
            world._renderer.system_camera.set_view(lookat=[-0.5, 0, 0.8], distance=2.5, elevation=-35, azimuth=45)
            world._renderer.sync(world.data, wait=True)
            assert not np.allclose(original, world._renderer.system_camera.pose)

        world._render_executor.submit(move_view).result()
        np.testing.assert_array_equal(wrist_pose, world.model.cameras["wrist_color"].get_pose(world.data))
        assert intrinsics == robot.observe("camera/wrist", "intrinsics")
        assert robot.observe("camera/wrist", "frame")["color"].shape == (240, 320, 3)
        assert world.steps == 0
        robot.execute("arm", "joint_target", [0.2, 0, 0, 0, 0, 0])
        for _ in range(5):
            robot.tick(0.02)
        assert world.time == pytest.approx(0.1)
        assert robot.observe("arm", "joint")[0] > 0
        world._render_executor.submit(world._renderer.close).result()
        for _ in range(2):
            with pytest.raises(RuntimeError, match="viewer was closed"):
                robot.tick(0.02)
        assert world.time == pytest.approx(0.1)
    finally:
        robot.disconnect()
    assert robot.world._render_executor is None


def test_hardware_kinematics_import_and_joint_limits_do_not_load_engine():
    script = """
import sys
class Block:
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'motrixsim' or fullname.startswith('motrixsim.'):
            raise ImportError('engine intentionally unavailable')
sys.meta_path.insert(0, Block())
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.piper import PiperKinematics
for cls in (Rm65Kinematics, PiperKinematics):
    backend = cls()
    assert backend.within_limits(backend.joint_limits.mean(axis=1))
    try:
        backend.pose(backend.joint_limits.mean(axis=1))
    except RuntimeError as exc:
        assert 'kinematics' in str(exc)
    else:
        raise AssertionError('missing dependency must fail explicitly')
"""
    subprocess.run([sys.executable, "-c", script], check=True)


@pytest.mark.skipif(
    os.environ.get("MOTRIX_TEST_RENDER") != "1", reason="requires Vulkan; opt in with MOTRIX_TEST_RENDER=1"
)
def test_actual_renderer_camera_and_snapshot(monkeypatch):
    robot = build_robot(config(camera=True))
    try:
        robot.connect()
        frame = robot.observe("camera/wrist", "frame")
        assert frame["color"].shape == (240, 320, 3)
        assert frame["color"].dtype == np.uint8
        assert robot.world.steps == 0

        def reject_full_depth(name):
            raise AssertionError("RGB and snapshots must not compute full depth")

        monkeypatch.setattr(robot.world, "_capture_depth", reject_full_depth)
        jpeg, mime, headers = robot.observe_stream("camera/wrist", "frame", "color")
        assert jpeg.startswith(b"\xff\xd8") and mime == "image/jpeg"
        assert int(headers["X-Timestamp-Ns"]) > 0
        snapshot = robot.observe("scene", "snapshot")
        assert set(snapshot["images"]) == {"color"}
        assert snapshot["camera"]["depth_query"]["mode"] == "on_demand"
        assert robot.world.steps == 0
    finally:
        robot.disconnect()
    assert robot.world._render_executor is None


def test_level_tool_and_base_alignment_are_generic_components(robot):
    robot.execute("arm", "joint_target", [0, -1.5, 0.5, 0, 1, 0])
    for _ in range(300):
        robot.tick(0.02)
        if robot.observe("arm", "move_status")["state"] == "succeeded":
            break
    assert robot.observe("arm", "move_status")["state"] == "succeeded"
    center = robot.observe("arm", "grip_center")["point"]
    point = (np.asarray(center) + [0.01, 0, 0.12]).tolist()
    prepared = robot.execute("robot", "prepare_level_tool", {"point": point})
    assert prepared["move_id"]
    for _ in range(300):
        robot.tick(0.02)
        if robot.observe("arm", "move_status")["state"] == "succeeded":
            break
    assert robot.observe("arm", "move_status")["state"] == "succeeded"
    aligned = robot.execute("robot", "align_base_to_tool", {"point": point})
    assert aligned["state"] in {"move", "ready"}
    if aligned["state"] == "move":
        for _ in range(500):
            robot.tick(0.02)
            if robot.observe("base", "move_delta_status")["state"] == "succeeded":
                break
        assert robot.observe("base", "move_delta_status")["state"] == "succeeded"
    assert "grasp" not in robot.manifest()["components"]
    assert "grasp" not in {item["name"] for item in robot.manifest()["compositions"]}
