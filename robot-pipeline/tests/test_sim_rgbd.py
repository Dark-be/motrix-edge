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

"""Metric depth and the shared RGB-D/point contract on an actual MotrixSim world."""

import json
import os
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from fastapi.testclient import TestClient
from robot import build_robot
from robot.simulation.world import SimulationWorld
from server.assembly_server import create_assembly_app

from motrix_edge.adapter.assembly_client import AssemblyClient

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("distance", [1.0, 2.0, 5.0])
def test_depth_is_optical_z_not_radial_distance(tmp_path, distance):
    pytest.importorskip("motrixsim")
    scene = tmp_path / "depth.xml"
    scene.write_text(f"""<mujoco><worldbody>
      <body><joint name="lift" type="slide" axis="0 1 0"/><geom type="sphere" size=".01" mass="1" pos="10 0 0"/></body>
      <geom name="wall" type="box" pos="0 0 {distance + 0.1}" size="10 10 .1"/>
      <camera name="camera" pos="0 0 0" quat="0 1 0 0" fovy="60"/>
      </worldbody><actuator><position name="lift" joint="lift" kp="10"/></actuator></mujoco>""")
    world = SimulationWorld({"scene": str(scene)})
    world.register_camera("camera", 16, 12, depth=True)
    world.open()
    try:
        with world.lock:
            depth = world._capture_depth("camera")
        assert depth.dtype == np.uint16 and depth.shape == (12, 16)
        np.testing.assert_allclose(depth, distance * 1000, atol=1)
        assert world.time == 0
    finally:
        world.close()


def test_depth_misses_are_zero(tmp_path):
    pytest.importorskip("motrixsim")
    scene = tmp_path / "empty.xml"
    scene.write_text("""<mujoco><worldbody>
      <body><joint name="lift" type="slide"/><geom type="sphere" size=".01" mass="1" pos="10 0 0"/></body>
      <camera name="camera" quat="0 1 0 0"/>
      </worldbody><actuator><position name="lift" joint="lift" kp="10"/></actuator></mujoco>""")
    world = SimulationWorld({"scene": str(scene)})
    world.register_camera("camera", 16, 12, depth=True)
    world.open()
    try:
        np.testing.assert_array_equal(world._capture_depth("camera"), 0)
    finally:
        world.close()


@pytest.mark.skipif(os.environ.get("MOTRIX_TEST_RENDER") != "1", reason="requires Vulkan")
def test_rgbd_snapshot_and_pixel_query_through_same_edge_client():
    cfg = yaml.safe_load((ROOT / "src/config/sim_single_rm_mobile.yml").read_text())["robot"]
    cfg["simulation"]["viewer"] = False
    cfg["sensors"]["camera/wrist"].update(width=32, height=24)
    robot = build_robot(cfg)
    with TestClient(create_assembly_app(robot, control_hz=50)) as http:
        edge = AssemblyClient("http://testserver", client=http)
        snapshot = edge.observe("scene", "snapshot")
        intrinsics = edge.observe("camera/wrist", "intrinsics")
        assert intrinsics["depth_scale_m"] == 0.001
        assert intrinsics["depth_alignment"] == "aligned_to_color"
        assert set(snapshot["images"]) == {"color"}
        assert snapshot["camera"]["depth_query"]["mode"] == "on_demand"
        selected = edge.execute(
            "robot",
            "pixels_to_points",
            {
                "snapshot_id": snapshot["snapshot_id"],
                "pixels": [[16, 12], [8, 18], [24, 18], [16, 22]],
                "frame": "camera",
            },
        )
        point = next(sample for sample in selected["samples"] if "point" in sample)
        u, v = point["pixel"]
        target = {"snapshot_id": snapshot["snapshot_id"], "u": u, "v": v, "frame": "camera"}
        assert edge.execute("robot", "pixel_to_point", target) == point
        assert point["point"][2] == point["depth_m"]
        frames = json.loads((ROOT / "src/config/calibration/single_rm_mobile_frames.json").read_text())
        measured = np.array(frames["cameras"]["cam_wrist"]["T_flange_cam"]).reshape(4, 4)
        np.testing.assert_allclose(snapshot["calibration"]["T_flange_cam"], measured)
        arm_point = edge.execute("robot", "pixel_to_point", {**target, "frame": "arm_base"})
        transform = np.array(snapshot["calibration"]["T_arm_cam"])
        expected = transform @ np.r_[point["point"], 1]
        np.testing.assert_allclose(arm_point["point"], expected[:3], atol=1e-6)
        payload, mime, headers = edge.read_stream("camera/wrist", "frame", "depth")
        assert mime == "image/png" and headers["x-depth-scale-m"] == "0.001"
        assert headers["x-depth-invalid-value"] == "0"
        assert cv2.imdecode(np.frombuffer(payload, np.uint8), -1).dtype == np.uint16


def test_sparse_depth_matches_full_frame_and_freezes_scene():
    pytest.importorskip("motrixsim")
    cfg = yaml.safe_load((ROOT / "src/config/sim_single_rm_mobile.yml").read_text())["robot"]
    cfg["simulation"]["viewer"] = False
    robot = build_robot(cfg)
    try:
        robot.connect()
        world = robot.world
        name = next(iter(world._depth_cameras))
        with world.lock:
            frozen = world._freeze_depth(name)
            full = world._capture_depth(name)
        pixels = [(160, 120), (80, 180), (240, 180), (160, 220)]
        before = [frozen.sample(u, v) for u, v in pixels]
        assert any(before)
        np.testing.assert_allclose(before, [full[v, u] for u, v in pixels], atol=1)
        world.initialize_joint("base_x", 1.0)
        state = world.data.dof_pos.copy()
        assert [frozen.sample(u, v) for u, v in pixels] == before
        np.testing.assert_array_equal(world.data.dof_pos, state)
        assert world.steps == 0
    finally:
        robot.disconnect()
