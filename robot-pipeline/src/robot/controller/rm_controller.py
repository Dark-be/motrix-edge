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

"""RM65 arm controller: JSON motion commands over TCP and UDP measured joint state.

FK/IK stay on Link6; reported and accepted poses use the TCP defined by ``tcp_offset_m``.
"""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

from robot.kinematics.ik import IK_CONFIG_KEYS, solve_ik
from robot.kinematics.rm65 import Rm65Kinematics
from robot.kinematics.transforms import (
    pose6_to_pose7,
    pose7_to_pose6,
    pose7_to_transform,
    quat_xyzw_multiply,
    quat_xyzw_to_matrix,
    rpy_to_quat_xyzw,
    wrap_angles,
)

from .controller import Controller
from .rm.level_tool import plan_level_tool
from .rm.move_feedback import JointMoveFeedback
from .rm.protocol import RmArmChannel, RmUdpMonitor, build_gripper_position, build_movej_canfd
from .rm.tool_camera_tracking import TRACK_MAX_OPTICAL_ERROR_RAD, camera_tracking_metrics, camera_tracking_step
from .rm.tracking import TRACK_CONVERGED_RAD, tracking_metrics, tracking_step, wrist_center


class RmController(Controller):
    DRIVER = "rm65"
    KIND = "arm"
    REQUIRES_TICK = True
    OPERATIONS = (
        "joint_target",
        "joint_delta",
        "gripper_target",
        "pose_target",
        "pose_delta",
        "tcp_delta",
        "track_target",
    )
    OBSERVATIONS = ("joint", "gripper", "pose", "grip_center", "control", "tracking", "move_status")
    FRAMES = {"pose": "arm_base", "grip_center": "arm_base", "tracking": "arm_base"}

    def __init__(self, name: str, config: dict[str, Any], *, arm=None, udp=None, kinematics=None):
        super().__init__(name)
        if not isinstance(config, dict) or set(config) - {
            "driver",
            "host",
            "port",
            "udp_port",
            "tcp_offset_m",
            "control",
        }:
            raise ValueError(f"controller {name!r} has invalid RM config")
        if config.get("driver", self.DRIVER) != self.DRIVER:
            raise ValueError(f"controller {name!r} requires driver {self.DRIVER}")
        if "tcp_offset_m" not in config:
            raise ValueError(f"controller {name!r} requires tcp_offset_m with three finite values")
        self._tcp_offset = self._offset(config["tcp_offset_m"])
        self._tcp_offset_transform = np.eye(4, dtype=np.float64)
        self._tcp_offset_transform[:3, 3] = self._tcp_offset
        control = config.get("control", {})
        if not isinstance(control, dict) or set(control) - {
            "max_joint_speed_rad_s",
            "init_joint",
            "joint_limits_rad",
            "ik",
            "move_timeout_s",
        }:
            raise ValueError(f"controller {name!r} has invalid control config")
        speed = control.get("max_joint_speed_rad_s")
        if type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0:
            raise ValueError(f"controller {name!r} requires positive max_joint_speed_rad_s")
        self.max_joint_speed_rad_s = float(speed)
        timeout = control.get("move_timeout_s", 30.0)
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("move_timeout_s must be finite and positive")
        self.move_timeout_s = float(timeout)
        self._move = JointMoveFeedback()
        self.init_joint = self._vector(control["init_joint"], "init_joint") if "init_joint" in control else None
        self.ik_config = control.get("ik", {})
        if not isinstance(self.ik_config, dict) or set(self.ik_config) - IK_CONFIG_KEYS:
            raise ValueError(f"controller {name!r} has invalid IK config")
        self.kinematics = kinematics or Rm65Kinematics(control.get("joint_limits_rad"))
        if self.init_joint is not None and not self.kinematics.within_limits(self.init_joint):
            raise ValueError(f"controller {name!r} init_joint exceeds configured limits")
        self._arm_state_at = 0.0
        self._configure_transport(config, arm=arm, udp=udp)
        self._target_joint: np.ndarray | None = None
        self._commanded_joint: np.ndarray | None = None
        self._target_gripper: float | None = None
        self._gripper_position = 1
        self._tracking_target: np.ndarray | None = None
        self._tracking_ref_wrist: np.ndarray | None = None
        self._tracking_yaw: float | None = None
        self._tool_camera_transform: np.ndarray | None = None
        self._gravity_down_arm = np.array([0.0, 0.0, -1.0])
        self._tracking_reason: str | None = None

    def _configure_transport(self, config: dict, *, arm=None, udp=None) -> None:
        host, port, udp_port = config.get("host"), config.get("port"), config.get("udp_port")
        if not isinstance(host, str) or not host.strip() or type(port) is not int or not 0 < port < 65536:
            raise ValueError(f"controller {self.name!r} requires RM TCP host and port")
        if type(udp_port) is not int or not 0 < udp_port < 65536:
            raise ValueError(f"controller {self.name!r} requires local UDP port")
        self.arm = arm or RmArmChannel(host, port, name=f"{self.name}.tcp", on_state=self._on_arm_state)
        self.udp = udp or RmUdpMonitor(udp_port, name=f"{self.name}.udp")

    def _write_joint_target(self, joint: np.ndarray) -> None:
        self.arm.send_json(build_movej_canfd(joint))

    def _write_gripper_target(self, frame: dict) -> None:
        self.arm.send_json(frame)

    def set_tool_camera_calibration(self, transform: np.ndarray, *, gravity_down_arm: np.ndarray | None = None) -> None:
        """Configure static tool-camera geometry for pointing and level tool positioning."""
        matrix = np.asarray(transform, dtype=np.float64)
        if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
            raise ValueError("tracking camera transform must be a finite 4x4 matrix")
        rotation = matrix[:3, :3]
        if (
            not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-3)
        ):
            raise ValueError("tracking camera transform has an invalid rotation")
        gravity = None
        if gravity_down_arm is not None:
            gravity = np.asarray(gravity_down_arm, dtype=np.float64).reshape(-1)
            if gravity.shape != (3,) or not np.all(np.isfinite(gravity)) or np.linalg.norm(gravity) < 1e-9:
                raise ValueError("tracking gravity_down_arm must contain three finite nonzero values")
        self._tool_camera_transform = matrix.copy()
        if gravity is not None:
            self._gravity_down_arm = gravity / np.linalg.norm(gravity)

    @staticmethod
    def _vector(value: Any, label: str) -> np.ndarray:
        vector = np.asarray(value, dtype=np.float64)
        if vector.shape != (6,) or not np.all(np.isfinite(vector)):
            raise ValueError(f"{label} requires six finite values")
        return vector.copy()

    @staticmethod
    def _offset(value: Any) -> np.ndarray:
        offset = np.asarray(value, dtype=np.float64)
        if offset.shape != (3,) or not np.all(np.isfinite(offset)):
            raise ValueError("tcp_offset_m requires three finite values")
        return offset.copy()

    @staticmethod
    def _point(value: Any, label: str) -> np.ndarray:
        try:
            point = np.asarray(value, dtype=np.float64)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} requires three finite values") from exc
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError(f"{label} requires three finite values")
        return point.copy()

    def _clear_tracking(self) -> None:
        self._tracking_target = None
        self._tracking_ref_wrist = None
        self._tracking_yaw = None
        self._tracking_reason = None

    def connect(self) -> None:
        self._move = JointMoveFeedback()
        self.arm.connect()
        self.udp.start()
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            if self.arm.healthy and time.monotonic() - self._arm_state_at < 3.0 and self._joint_snapshot() is not None:
                return
            time.sleep(0.1)
        raise RuntimeError(f"{self.name}: RM TCP heartbeat or UDP joint stream unavailable")

    def disconnect(self) -> None:
        self.stop()
        try:
            self.arm.close()
        finally:
            self.udp.stop()

    def _joint_snapshot(self) -> np.ndarray | None:
        snapshot = self.udp.snapshot()
        if snapshot["joint_rad"] is None or snapshot["age"] is None or snapshot["age"] > 0.5:
            return None
        return snapshot["joint_rad"].copy()

    def _on_arm_state(self, state: dict) -> None:
        self._arm_state_at = time.monotonic()

    def _motion_time(self):
        return time.monotonic()

    def _motion_feedback(self):
        snapshot = self.udp.snapshot()
        joint, age = snapshot["joint_rad"], snapshot["age"]
        if joint is None or age is None or not 0 <= age <= 0.5:
            return None, None
        joint = np.asarray(joint, dtype=float)
        if joint.shape != (6,) or not np.all(np.isfinite(joint)):
            return None, None
        return joint.copy(), snapshot.get("timestamp")

    def read(self, observation: str) -> Any:
        if observation == "move_status":
            return self._move.snapshot()
        if observation == "joint":
            joint = self._joint_snapshot()
            if joint is None:
                raise RuntimeError(f"{self.name}: UDP joint state unavailable")
            return joint
        if observation == "gripper":
            return (self._gripper_position - 1) / 999.0
        if observation == "pose":
            return pose7_to_pose6(self._tcp_pose7(self.read("joint")))
        if observation == "grip_center":
            joint = self.read("joint")
            point, source, spacing = self.grip_center(joint)
            return {
                "point": point.tolist(),
                "axis": self.tcp_transform(joint)[:3, 2].tolist(),
                "source": source,
                "finger_spacing_m": spacing,
            }
        if observation == "control":
            return {
                "max_joint_speed_rad_s": self.max_joint_speed_rad_s,
                "joint_limits_rad": self.kinematics.joint_limits.tolist(),
                "gripper_source": "last_command",
                "pose_frame": "tcp",
                "tcp_offset_m": self._tcp_offset.tolist(),
            }
        if observation == "tracking":
            if self._tracking_target is None:
                return {
                    "enabled": False,
                    "frame": "arm_base",
                    "aim_frame": "tool",
                    "target": None,
                    "desired_rpy": None,
                    "target_distance_m": None,
                    "camera_distance_m": None,
                    "pointing_error_rad": None,
                    "target_pointing_error_rad": None,
                    "tool_vertical_deviation_rad": None,
                    "optical_error_rad": None,
                    "horizon_error_rad": None,
                    "orientation_error_rad": None,
                    "converged": False,
                    "reason": None,
                }
            if self._tool_camera_transform is None:
                metrics = tracking_metrics(
                    self.kinematics, self.read("joint"), self._tracking_target, previous_yaw=self._tracking_yaw
                )
                horizon_error = None
                camera_distance = None
                desired_rpy = None if metrics.desired_rpy is None else metrics.desired_rpy.tolist()
                orientation_error = metrics.orientation_error_rad
                target_pointing_error = None
                tool_vertical_deviation = None
                optical_error = None
                converged = orientation_error is not None and orientation_error <= TRACK_CONVERGED_RAD
            else:
                metrics = camera_tracking_metrics(
                    self.kinematics,
                    self.read("joint"),
                    self._tracking_target,
                    self._tool_camera_transform,
                    gravity_down_arm=self._gravity_down_arm,
                )
                horizon_error = metrics.horizon_error_rad
                camera_distance = metrics.camera_distance_m
                desired_rpy = None
                orientation_error = metrics.orientation_error_rad
                target_pointing_error = metrics.target_pointing_error_rad
                tool_vertical_deviation = metrics.tool_vertical_deviation_rad
                optical_error = metrics.optical_error_rad
                converged = (
                    metrics.pointing_error_rad is not None
                    and metrics.pointing_error_rad <= TRACK_CONVERGED_RAD
                    and metrics.optical_error_rad is not None
                    and metrics.optical_error_rad <= TRACK_MAX_OPTICAL_ERROR_RAD
                    and horizon_error is not None
                    and abs(horizon_error) <= TRACK_CONVERGED_RAD
                )
            return {
                "enabled": True,
                "frame": "arm_base",
                "aim_frame": "tool",
                "target": self._tracking_target.tolist(),
                "desired_rpy": desired_rpy,
                "target_distance_m": metrics.target_distance_m,
                "camera_distance_m": camera_distance,
                "pointing_error_rad": metrics.pointing_error_rad,
                "target_pointing_error_rad": target_pointing_error,
                "tool_vertical_deviation_rad": tool_vertical_deviation,
                "optical_error_rad": optical_error,
                "horizon_error_rad": horizon_error,
                "orientation_error_rad": orientation_error,
                "converged": bool(converged),
                "reason": metrics.reason or self._tracking_reason,
            }
        raise ValueError(f"unknown observation {observation!r}")

    def flange_transform(self, joint: np.ndarray | None = None) -> np.ndarray:
        """Current Link6 flange pose in arm_base as a 4×4 homogeneous transform."""
        q = self.read("joint") if joint is None else self._vector(joint, "joint")
        return pose7_to_transform(self.kinematics.pose(q))

    def tcp_offset_transform(self) -> np.ndarray:
        """Fixed ``T_flange_tcp`` (TCP pose in the flange frame) as a 4×4 homogeneous transform."""
        return self._tcp_offset_transform.copy()

    def tcp_transform(self, joint: np.ndarray | None = None) -> np.ndarray:
        """Current TCP pose in arm_base as a 4×4 homogeneous transform."""
        return self.flange_transform(joint) @ self._tcp_offset_transform

    def _tcp_pose7(self, joint: np.ndarray) -> np.ndarray:
        flange_pose7 = np.asarray(self.kinematics.pose(joint), dtype=np.float64)
        tcp_pose7 = flange_pose7.copy()
        tcp_pose7[:3] += quat_xyzw_to_matrix(flange_pose7[3:]) @ self._tcp_offset
        return tcp_pose7

    def _flange_pose7_from_tcp(self, tcp_pose7: np.ndarray) -> np.ndarray:
        flange_pose7 = np.asarray(tcp_pose7, dtype=np.float64).copy()
        flange_pose7[:3] -= quat_xyzw_to_matrix(flange_pose7[3:]) @ self._tcp_offset
        return flange_pose7

    def _solve_ik(
        self, target_pose7: np.ndarray, seed: np.ndarray, *, tolerance: dict[str, float] | None = None
    ) -> np.ndarray:
        fallback_seeds = tuple(
            candidate
            for candidate in (self.init_joint, self.kinematics.joint_limits.mean(axis=1))
            if candidate is not None and not np.allclose(candidate, seed, atol=1e-6)
        )
        options = {**self.ik_config, **(tolerance or {})}
        result = solve_ik(self.kinematics, target_pose7, seed, fallback_seeds=fallback_seeds, **options)
        if not result.ok or result.q is None:
            raise ValueError(f"RM IK failed: {result.describe()}")
        return self._vector(result.q, "IK result")

    def grip_center(self, joint):
        """Hardware uses the configured TCP until pad geometry is calibrated."""
        return self.tcp_transform(joint)[:3, 3], "calibrated_tcp_proxy", None

    def plan_level_tool(self, point: Any) -> dict[str, Any]:
        """Prepare grip height and level orientation before the base approaches."""
        if self._tool_camera_transform is None:
            raise ValueError("level tool positioning requires calibrated gravity and wrist camera")
        target = self._point(point, "tool target")
        joint = self.read("joint")
        return plan_level_tool(
            self.kinematics,
            target,
            joint,
            self._tcp_pose7(joint),
            self._tcp_offset,
            self._gravity_down_arm,
            self.grip_center,
            self._solve_ik,
        )

    def execute(self, operation: str, target: Any) -> dict[str, Any]:
        if operation == "track_target":
            if target is None:
                self.stop()
                return {"state": "accepted"}
            point = self._point(target, "track_target")
            self._move.finish("canceled", "tracking_started")
            if self._tracking_target is None:
                seed = self._commanded_joint
                if seed is None:
                    try:
                        seed = self.read("joint")
                    except RuntimeError:
                        seed = self._target_joint
                if seed is not None:
                    seed = self._vector(seed, "joint")
                    self._target_joint = seed.copy()
                    self._tracking_ref_wrist = wrist_center(self.kinematics, seed)
                    self._tracking_yaw = float(pose7_to_pose6(self.kinematics.pose(seed))[5])
                else:
                    self._tracking_ref_wrist = None
                    self._tracking_yaw = None
            self._tracking_target = point
            self._tracking_reason = None
            return {"state": "accepted"}
        if operation == "gripper_target":
            if type(target) not in (int, float) or not math.isfinite(target) or not 0 <= target <= 1:
                raise ValueError("gripper target must be within [0, 1]")
            self._target_gripper = float(target)
            return {"state": "accepted"}
        if operation == "joint_target":
            joint = self._vector(target, "joint_target")
        elif operation == "joint_delta":
            start = self._target_joint if self._target_joint is not None else self.read("joint")
            joint = start + self._vector(target, "joint_delta")
        elif operation in {"pose_target", "pose_delta", "tcp_delta"}:
            target_vector = self._vector(target, operation)
            seed = self._target_joint if self._target_joint is not None else self.read("joint")
            if operation == "pose_target":
                flange_target = self._flange_pose7_from_tcp(pose6_to_pose7(target_vector))
            elif operation == "pose_delta":
                tcp_target6 = pose7_to_pose6(self._tcp_pose7(seed)) + target_vector
                tcp_target6[3:] = wrap_angles(tcp_target6[3:])
                flange_target = self._flange_pose7_from_tcp(pose6_to_pose7(tcp_target6))
            else:
                current_tcp = self._tcp_pose7(seed)
                delta_quaternion = rpy_to_quat_xyzw(target_vector[3:])
                tcp_target = current_tcp.copy()
                tcp_target[:3] += quat_xyzw_to_matrix(current_tcp[3:]) @ target_vector[:3]
                tcp_target[3:] = quat_xyzw_multiply(current_tcp[3:], delta_quaternion)
                flange_target = self._flange_pose7_from_tcp(tcp_target)
            joint = self._solve_ik(flange_target, seed)
        else:
            raise ValueError(f"unknown operation {operation!r}")
        if not self.kinematics.within_limits(joint):
            raise ValueError("RM joint target exceeds configured limits")
        self._clear_tracking()
        self._target_joint = joint
        _, sample = self._motion_feedback()
        return self._move.start(joint, operation, self._motion_time(), self.move_timeout_s, sample)

    def _update_tracking_target(self, dt: float) -> None:
        if self._tracking_target is None or dt <= 0.0:
            return
        if self._target_joint is not None:
            seed = self._target_joint
        elif self._commanded_joint is not None:
            seed = self._commanded_joint
        else:
            seed = self.read("joint")
        if self._tool_camera_transform is None:
            step = tracking_step(
                self.kinematics,
                seed,
                self._tracking_target,
                wrist_ref=self._tracking_ref_wrist,
                previous_yaw=self._tracking_yaw,
                max_joint_speed_rad_s=self.max_joint_speed_rad_s,
                dt=dt,
            )
            self._tracking_yaw = step.yaw
        else:
            step = camera_tracking_step(
                self.kinematics,
                seed,
                self._tracking_target,
                self._tool_camera_transform,
                wrist_ref=self._tracking_ref_wrist,
                max_joint_speed_rad_s=self.max_joint_speed_rad_s,
                dt=dt,
                gravity_down_arm=self._gravity_down_arm,
            )
        self._tracking_reason = step.reason
        if step.wrist_ref is not None:
            self._tracking_ref_wrist = step.wrist_ref
        if step.reason is None:
            self._target_joint = step.joint

    def tick(self, dt: float) -> None:
        if self._move.expired(self._motion_time()):
            self._move.update(self._motion_time(), None, None, False)
            self.stop()
            return
        if self._tracking_target is not None:
            self._update_tracking_target(dt)
        if self._target_joint is not None:
            current = self._commanded_joint if self._commanded_joint is not None else self.read("joint")
            candidate = current + np.clip(
                self._target_joint - current,
                -self.max_joint_speed_rad_s * dt,
                self.max_joint_speed_rad_s * dt,
            )
            if self._commanded_joint is None or not np.allclose(candidate, self._commanded_joint, atol=1e-6, rtol=0):
                try:
                    self._write_joint_target(candidate)
                except Exception:
                    self._move.finish("failed", "command_write_failed")
                    self.stop()
                    raise
            self._commanded_joint = candidate
        if self._move.active:
            joint, sample = self._motion_feedback()
            at_target = self._commanded_joint is not None and np.allclose(
                self._commanded_joint, self._target_joint, atol=1e-6, rtol=0
            )
            self._move.update(self._motion_time(), joint, sample, at_target)
        if self._target_gripper is not None:
            frame = build_gripper_position(self._target_gripper)
            if frame["position"] != self._gripper_position:
                self._write_gripper_target(frame)
                self._gripper_position = frame["position"]
            self._target_gripper = None

    def stop(self) -> None:
        self._move.finish("canceled", "stopped")
        self._target_joint = None
        self._target_gripper = None
        self._commanded_joint = None
        self._clear_tracking()

    def reset(self) -> bool:
        if self.init_joint is None:
            return False
        self.stop()
        self.execute("joint_target", self.init_joint)
        return True
