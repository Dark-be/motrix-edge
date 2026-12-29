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

"""RM65 arm and WATER mobile base as peer controllers."""

from __future__ import annotations

from typing import Any

import numpy as np
from config import resolve_config_file

from robot.base_robot import BaseRobot
from robot.calibration.frames import load_frames
from robot.composition.map_tracking import MapTargetTracker, MapTrackingSensor
from robot.composition.scene_snapshot import SceneSnapshot
from robot.composition.tool_alignment import base_tool_delta, target_center_from_surface
from robot.controller.rm_controller import RmController
from robot.controller.water_base_controller import WaterBaseController
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor


class SingleRmMobileRobot(BaseRobot):
    OPERATIONS = ("track_map_target", "prepare_level_tool", "align_base_to_tool")
    _ARM_TAKEOVER_OPERATIONS = frozenset(
        {"joint_target", "joint_delta", "pose_target", "pose_delta", "tcp_delta", "track_target"}
    )

    def __init__(self, config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0):
        if collector is not None:
            raise ValueError("single RM mobile has no capture mapping")
        arm, base, cameras = self._assemble_devices(config)
        sensors: dict[str, Any] = dict(cameras)
        map_tracking = config.get("map_tracking", {})
        if not isinstance(map_tracking, dict) or set(map_tracking) - {"T_base_arm"}:
            raise ValueError("robot.map_tracking only accepts T_base_arm")
        self._base_arm_mount = map_tracking.get("T_base_arm")
        self._map_tracker = MapTargetTracker(
            read_map_pose=self._read_map_pose,
            set_arm_target=self._set_arm_target,
            base_arm_transform=map_tracking.get("T_base_arm"),
        )
        sensors["map_tracking"] = MapTrackingSensor("map_tracking", self._map_tracker)

        calibration_config = config.get("calibration")
        calibration = None
        camera_name = None
        if calibration_config is not None:
            if not isinstance(calibration_config, dict) or set(calibration_config) != {
                "frames",
                "camera_name",
                "gravity_down_arm",
            }:
                raise ValueError("robot.calibration requires frames, camera_name and gravity_down_arm")
            frames_name = calibration_config["frames"]
            camera_name = calibration_config["camera_name"]
            if not all(isinstance(value, str) and value.strip() for value in (frames_name, camera_name)):
                raise ValueError("robot.calibration requires nonempty frames and camera_name")
            calibration = load_frames(resolve_config_file(frames_name))
            if calibration.camera_metadata(camera_name).get("arm") != "arm":
                raise ValueError("robot.calibration camera must be mounted on arm")
            if calibration_config["gravity_down_arm"] is None:
                raise ValueError("robot.calibration requires an explicit gravity_down_arm vector")
            arm.set_tool_camera_calibration(
                calibration.flange_camera(camera_name),
                gravity_down_arm=calibration_config["gravity_down_arm"],
            )

        scene = config.get("scene")
        if scene is not None:
            if not isinstance(scene, dict) or set(scene) - {"camera", "camera_name", "frames"}:
                raise ValueError("robot.scene has invalid config")
            if calibration is None:
                raise ValueError("robot.scene requires robot.calibration for the wrist camera")
            # Existing scene profiles remain valid when they name the shared calibration.
            # Reject conflicting sources instead of silently leveling with another camera.
            for key in ("frames", "camera_name"):
                if key in scene and scene[key] != calibration_config[key]:
                    raise ValueError(f"move scene.{key} to robot.calibration.{key}; calibration sources disagree")
            camera_key = scene.get("camera", "camera/wrist")
            if not isinstance(camera_key, str) or not camera_key.strip():
                raise ValueError("robot.scene requires a nonempty camera")
            if camera_key not in cameras:
                raise ValueError(f"scene camera {camera_key!r} is not configured in robot.sensors")
            sensors["scene"] = SceneSnapshot(
                "scene",
                arm=arm,
                base=base,
                camera=cameras[camera_key],
                calibration=calibration,
                camera_name=camera_name,
            )
            self.OPERATIONS = (*self.OPERATIONS, "pixel_to_point", "pixels_to_points")

        super().__init__(
            config["name"],
            controllers={"arm": arm, "base": base},
            sensors=sensors,
        )

    def _assemble_devices(self, config: dict):
        devices = config["controllers"]
        return (
            RmController("arm", devices["arm"]),
            WaterBaseController("base", devices["base"]),
            {name: RealsenseCameraSensor(name, settings) for name, settings in config.get("sensors", {}).items()},
        )

    def _read_map_pose(self) -> dict[str, Any]:
        """Read the base map pose directly; the map poller is read-only and lock-free."""
        return self.controllers["base"].read("map_pose")

    def _read_mount_transform(self):
        if self._base_arm_mount is None:
            raise RuntimeError("tool alignment requires calibrated T_base_arm")
        return self._base_arm_mount

    def _set_arm_target(self, point: np.ndarray | None) -> None:
        with self._controller_locks["arm"]:
            self.controllers["arm"].execute("track_target", None if point is None else point.tolist())

    def _execute_component(self, component, operation, target):
        if self.ready and component == "arm" and operation in self._ARM_TAKEOVER_OPERATIONS:
            with self._motion_lock:
                self._map_tracker.cancel(clear_arm=True)
                return super().execute(component, operation, target)
        return super().execute(component, operation, target)

    def execute(self, component: str, operation: str, target: Any) -> Any:
        if component == "arm" and operation in self._ARM_TAKEOVER_OPERATIONS:
            return self._execute_component(component, operation, target)
        return super().execute(component, operation, target)

    def execute_robot(self, operation: str, target: Any) -> Any:
        if operation == "prepare_level_tool":
            if not isinstance(target, dict) or set(target) != {"point"}:
                raise ValueError("prepare_level_tool requires an arm_base point")
            base = self.controllers["base"]
            if any(
                base.read(name)["state"] in {"accepted", "running"}
                for name in ("move_delta_status", "navigation_status")
            ):
                raise RuntimeError("stop the base before positioning the tool")
            if "lift" in self.controllers and self.controllers["lift"].read("control").get("moving"):
                raise RuntimeError("stop the lift before positioning the tool")
            arm = self.controllers["arm"]
            with self._controller_locks["arm"]:
                posture = arm.plan_level_tool(target["point"])
                self._map_tracker.cancel(clear_arm=False)
                receipt = arm.execute("joint_target", posture["joint"])
            return {**receipt, "posture": {key: value for key, value in posture.items() if key != "joint"}}
        if operation == "align_base_to_tool":
            if not isinstance(target, dict) or set(target) - {"point", "surface_offset_m"} or "point" not in target:
                raise ValueError("align_base_to_tool requires an arm_base point and optional surface offset")
            base = self.controllers["base"]
            if any(
                base.read(name)["state"] in {"accepted", "running"}
                for name in ("move_delta_status", "navigation_status")
            ):
                raise RuntimeError("stop the base before tool alignment")
            if "lift" in self.controllers and self.controllers["lift"].read("control").get("moving"):
                raise RuntimeError("stop the lift before tool alignment")
            arm = self.controllers["arm"]
            with self._controller_locks["arm"]:
                if arm.read("tracking")["enabled"] or arm.read("move_status")["state"] in {"accepted", "running"}:
                    raise RuntimeError("wait for the arm and stop tracking before tool alignment")
                joint = arm.read("joint")
                center, source, _ = arm.grip_center(joint)
                axis = arm.tcp_transform(joint)[:3, 2]
                target_point = target_center_from_surface(target, axis)
                alignment = base_tool_delta(target_point, center, axis, self._read_mount_transform())
            alignment["grip_center_source"] = source
            alignment["target_point"] = target_point.tolist()
            if alignment["state"] == "move":
                alignment["base_move"] = base.execute("move_delta", {**alignment["delta"], "timeout_s": 20.0})
            return alignment
        if operation == "pixel_to_point":
            return self.sensors["scene"].pixel_to_point(target)
        if operation == "pixels_to_points":
            return self.sensors["scene"].pixels_to_points(target)
        if operation == "track_map_target":
            return self._map_tracker.execute(target)
        raise ValueError(f"unknown robot operation {operation!r}")

    def prepare_tick(self, dt: float) -> None:
        self._map_tracker.tick()

    def reset(self) -> dict[str, Any]:
        with self._motion_lock:
            self._map_tracker.cancel(clear_arm=True)
            return super().reset()

    def safe_stop(self) -> None:
        with self._motion_lock:
            self._map_tracker.close()
            super().safe_stop()
