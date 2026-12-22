"""Feasible, level RM grasp search without moving the robot."""

import numpy as np
import pytest
from robot.calibration.frames import load_frames
from robot.controller.rm_controller import RmController
from robot.controller.rm_grasp_planning import parse_grasp_target, plan_rm_grasp
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.transforms import quat_xyzw_to_matrix
from test_rm_tracking import RM_CONFIG, ArmChannel, JointStream


def _calibration():
    return load_frames("src/config/calibration/single_rm_mobile_frames.json").flange_camera("cam_wrist")


def _reachable_target(kinematics, joint):
    pose = kinematics.pose(joint)
    rotation = quat_xyzw_to_matrix(pose[3:])
    return {
        "point": (pose[:3] + rotation @ np.array([0.0, 0.0, 0.2])).tolist(),
        "approach": rotation[:, 2].tolist(),
    }


def test_grasp_planner_searches_level_orientation_and_reachable_pregrasp():
    kinematics = Rm65Kinematics()
    current = np.array([0.4, -1.1, 0.4, 0.0, 0.0, -0.6])
    target = _reachable_target(kinematics, current)
    calibration = _calibration()
    down = np.array([-1.0, 0.0, 0.0])
    result = plan_rm_grasp(kinematics, target, current, np.array([0.0, 0.0, 0.2]), calibration, down)
    assert result["state"] == "feasible"
    assert result["attempted_ik"] > 1
    assert result["collision_checked"] is False
    assert result["path_checked"] is False
    assert np.array_equal(down, [-1.0, 0.0, 0.0])
    for candidate in result["candidates"]:
        joint = np.asarray(candidate["joint"])
        pregrasp_joint = np.asarray(candidate["pregrasp_joint"])
        assert kinematics.within_limits(joint)
        assert kinematics.within_limits(pregrasp_joint)
        flange_pose = kinematics.pose(joint)
        flange_rotation = quat_xyzw_to_matrix(flange_pose[3:])
        tcp = flange_pose[:3] + flange_rotation @ np.array([0.0, 0.0, 0.2])
        camera = flange_rotation @ calibration[:3, :3]
        assert np.linalg.norm(tcp - target["point"]) <= 1e-4
        assert abs(np.arctan2(down @ camera[:, 0], down @ camera[:, 1])) < 0.02
        assert np.linalg.norm(np.asarray(candidate["pregrasp_pose"][:3]) - target["point"]) == pytest.approx(0.08)


def test_grasp_plan_operation_does_not_submit_motion_and_reports_unreachable():
    current = np.array([0.4, -1.1, 0.4, 0.0, 0.0, -0.6])
    channel = ArmChannel()
    controller = RmController("arm", RM_CONFIG, arm=channel, udp=JointStream(current))
    controller.set_tracking_camera_transform(_calibration(), gravity_down_arm=np.array([-1.0, 0.0, 0.0]))
    target = _reachable_target(controller.kinematics, current)
    controller.execute("track_target", target["point"])
    assert controller.execute("plan_grasp", target)["state"] == "feasible"
    assert controller.read("tracking")["enabled"]
    assert channel.sent == []
    impossible = {"point": [20.0, 0.0, 0.0], "approach": [1.0, 0.0, 0.0]}
    assert controller.execute("plan_grasp", impossible)["state"] == "unreachable"
    assert channel.sent == []


def test_grasp_plan_requires_calibration_and_valid_target():
    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(np.zeros(6)))
    with pytest.raises(ValueError, match="calibrated wrist camera"):
        controller.execute("plan_grasp", {"point": [0, 0, 0], "approach": [1, 0, 0]})
    with pytest.raises(ValueError, match="nonzero"):
        parse_grasp_target({"point": [0, 0, 0], "approach": [0, 0, 0]})
    with pytest.raises(ValueError, match="cone_angle_rad"):
        parse_grasp_target({"point": [0, 0, 0], "approach": [1, 0, 0], "cone_angle_rad": 1.0})
