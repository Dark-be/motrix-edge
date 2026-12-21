"""Offline regression checks for calibrated image leveling with tool-axis pointing."""

import numpy as np
from robot.calibration.frames import load_frames
from robot.controller.rm_controller import RmController
from robot.controller.rm_tool_camera_tracking import (
    _camera_distance_goals,
    camera_tracking_metrics,
    camera_tracking_step,
)
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.transforms import quat_xyzw_to_matrix
from test_rm_tracking import RM_CONFIG, ArmChannel, JointStream


def _calibration():
    return load_frames("src/config/calibration/single_rm_mobile_frames.json").flange_camera("cam_wrist")


def test_fixed_target_aims_tool_levels_image_and_reaches_steady_state():
    kinematics = Rm65Kinematics()
    transform = _calibration()
    target = np.array([1.0, 0.0, 0.6])
    joint = np.array([0.0, -1.5708, 0.0, 0.0, 0.0, 0.0])
    for _ in range(200):
        result = camera_tracking_step(
            kinematics, joint, target, transform, wrist_ref=None, max_joint_speed_rad_s=1.5, dt=1 / 30
        )
        assert np.max(np.abs(result.joint - joint)) <= 1.5 / 30 + 1e-9
        joint = result.joint
    metrics = camera_tracking_metrics(kinematics, joint, target, transform)
    assert metrics.pointing_error_rad < 0.01
    assert abs(metrics.horizon_error_rad) < 0.01
    assert np.array_equal(
        camera_tracking_step(
            kinematics, joint, target, transform, wrist_ref=None, max_joint_speed_rad_s=1.5, dt=1 / 30
        ).joint,
        joint,
    )
    flange = quat_xyzw_to_matrix(kinematics.pose(joint)[3:])
    camera = flange @ transform[:3, :3]
    assert float(flange[:, 2] @ camera[:, 2]) < 0.99  # Calibrated optical axis is not the tool axis.


def test_controller_stops_sending_motion_after_convergence():
    arm = ArmChannel()
    start = np.array([0.0, -1.5708, 0.0, 0.0, 0.0, 0.0])
    stream = JointStream(start)
    controller = RmController("arm", RM_CONFIG, arm=arm, udp=stream)
    controller.set_tracking_camera_transform(_calibration())
    controller.execute("track_target", [1.0, 0.0, 0.6])
    for _ in range(200):
        controller.tick(1 / 30)
        if arm.sent:
            stream.joint = np.deg2rad(np.asarray(arm.sent[-1]["joint"]) / 1000.0)
    count = len(arm.sent)
    for _ in range(30):
        controller.tick(1 / 30)
    assert len(arm.sent) == count
    status = controller.read("tracking")
    assert status["aim_frame"] == "tool"
    assert status["converged"]
    assert status["horizon_error_rad"] is not None


def test_too_close_target_does_not_move():
    kinematics = Rm65Kinematics()
    joint = np.zeros(6)
    pose = kinematics.pose(joint)
    axis = quat_xyzw_to_matrix(pose[3:])[:, 2]
    center = pose[:3] - 0.144 * axis
    result = camera_tracking_step(
        kinematics, joint, center, _calibration(), wrist_ref=None, max_joint_speed_rad_s=1.0, dt=1 / 30
    )
    assert result.reason == "target_too_close"
    assert np.array_equal(result.joint, joint)


def test_camera_distance_goals_relax_as_target_approaches_arm_base():
    assert _camera_distance_goals(np.array([0.7, 0.0, 0.6])) == (0.1, 0.05)
    middle_standoff, middle_clearance = _camera_distance_goals(np.array([1.2, 0.0, 0.0]))
    assert 0.1 < middle_standoff < 0.5
    assert 0.05 < middle_clearance < 0.25
    assert _camera_distance_goals(np.array([1.5, 0.0, 0.0])) == (0.5, 0.25)


def test_side_mounted_camera_levels_and_can_approach_near_target():
    kinematics = Rm65Kinematics()
    transform = _calibration()
    down_arm = np.array([-1.0, 0.0, 0.0])
    target = np.array([0.7, 0.0, 0.6])
    joint = np.array([0.4, -1.1, 0.4, 0.0, 0.0, -0.6])
    initial = camera_tracking_metrics(kinematics, joint, target, transform, gravity_down_arm=down_arm)
    assert initial.camera_distance_m < 0.25
    for _ in range(250):
        step = camera_tracking_step(
            kinematics,
            joint,
            target,
            transform,
            wrist_ref=None,
            max_joint_speed_rad_s=1.5,
            dt=1 / 30,
            gravity_down_arm=down_arm,
        )
        assert np.max(np.abs(step.joint - joint)) <= 1.5 / 30 + 1e-9
        joint = step.joint
    metrics = camera_tracking_metrics(kinematics, joint, target, transform, gravity_down_arm=down_arm)
    assert 0.05 < metrics.camera_distance_m < initial.camera_distance_m
    assert metrics.pointing_error_rad < 0.02
    assert abs(metrics.horizon_error_rad) < 0.02
    assert np.array_equal(
        camera_tracking_step(
            kinematics,
            joint,
            target,
            transform,
            wrist_ref=None,
            max_joint_speed_rad_s=1.5,
            dt=1 / 30,
            gravity_down_arm=down_arm,
        ).joint,
        joint,
    )


def test_controller_reports_level_error_in_configured_gravity_frame():
    start = np.array([0.4, -1.1, 0.4, 0.0, 0.0, -0.6])
    controller = RmController("arm", RM_CONFIG, arm=ArmChannel(), udp=JointStream(start))
    controller.set_tracking_camera_transform(_calibration(), gravity_down_arm=np.array([-1.0, 0.0, 0.0]))
    target = np.array([1.0, 0.0, 0.6])
    controller.execute("track_target", target.tolist())
    status = controller.read("tracking")
    expected = camera_tracking_metrics(
        controller.kinematics, start, target, _calibration(), gravity_down_arm=np.array([-1.0, 0.0, 0.0])
    )
    assert status["horizon_error_rad"] == expected.horizon_error_rad
    assert status["camera_distance_m"] == expected.camera_distance_m
