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
from robot.controller.rm_controller import RmController
from robot.controller.water_base_controller import WaterBaseController
from robot.sensor.realsense_camera_sensor import RealsenseCameraSensor


class SingleRmMobileRobot(BaseRobot):
    OPERATIONS = ("track_map_target",)
    _ARM_TAKEOVER_OPERATIONS = frozenset(
        {"joint_target", "joint_delta", "pose_target", "pose_delta", "tcp_delta", "track_target"}
    )

    def __init__(self, config: dict[str, Any], *, collector: dict | None = None, control_hz: float = 100.0):
        if collector is not None:
            raise ValueError("single RM mobile has no capture mapping")
        devices = config["controllers"]
        arm = RmController("arm", devices["arm"])
        base = WaterBaseController("base", devices["base"])
        cameras = {name: RealsenseCameraSensor(name, settings) for name, settings in config.get("sensors", {}).items()}
        sensors: dict[str, Any] = dict(cameras)
        map_tracking = config.get("map_tracking", {})
        if not isinstance(map_tracking, dict) or set(map_tracking) - {"T_base_arm"}:
            raise ValueError("robot.map_tracking only accepts T_base_arm")
        self._map_tracker = MapTargetTracker(
            read_map_pose=self._read_map_pose,
            set_arm_target=self._set_arm_target,
            base_arm_transform=map_tracking.get("T_base_arm"),
        )
        sensors["map_tracking"] = MapTrackingSensor("map_tracking", self._map_tracker)

        scene = config.get("scene")
        if scene is not None:
            if not isinstance(scene, dict) or set(scene) - {"camera", "camera_name", "frames"}:
                raise ValueError("robot.scene has invalid config")
            camera_key = scene.get("camera", "camera/wrist")
            camera_name = scene.get("camera_name", "cam_wrist")
            frames_name = scene.get("frames", "calibration/single_rm_mobile_frames.json")
            if not all(isinstance(value, str) and value.strip() for value in (camera_key, camera_name, frames_name)):
                raise ValueError("robot.scene requires nonempty camera, camera_name and frames")
            if camera_key not in cameras:
                raise ValueError(f"scene camera {camera_key!r} is not configured in robot.sensors")
            calibration = load_frames(resolve_config_file(frames_name))
            sensors["scene"] = SceneSnapshot(
                "scene",
                arm=arm,
                base=base,
                camera=cameras[camera_key],
                calibration=calibration,
                camera_name=camera_name,
            )
            if calibration.world == "arm_base" and np.allclose(calibration.arm_transform("arm"), np.eye(4)):
                # This RM arm is mounted sideways: arm-base -X points with gravity.
                arm.set_tool_camera_calibration(
                    calibration.flange_camera(camera_name), gravity_down_arm=np.array([-1.0, 0.0, 0.0])
                )

        super().__init__(
            config["name"],
            controllers={"arm": arm, "base": base},
            sensors=sensors,
        )

    def _read_map_pose(self) -> dict[str, Any]:
        """Read the base map pose directly; the map poller is read-only and lock-free."""
        return self.controllers["base"].read("map_pose")

    def _set_arm_target(self, point: np.ndarray | None) -> None:
        with self._controller_locks["arm"]:
            self.controllers["arm"].execute("track_target", None if point is None else point.tolist())

    def execute(self, component: str, operation: str, target: Any) -> Any:
        if self.ready and component == "arm" and operation in self._ARM_TAKEOVER_OPERATIONS:
            with self._motion_lock:
                self._map_tracker.cancel(clear_arm=True)
                return super().execute(component, operation, target)
        return super().execute(component, operation, target)

    def execute_robot(self, operation: str, target: Any) -> Any:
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
