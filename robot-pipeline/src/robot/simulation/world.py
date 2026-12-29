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

"""One locked physics world and one render owner for an entire robot assembly."""

from __future__ import annotations

import math
import secrets
import sysconfig
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from robot.kinematics.transforms import pose7_to_transform
from robot.simulation.market import jitter_products


def asset_path(relative: str) -> Path:
    source = Path(__file__).resolve().parents[3] / "assets" / relative
    if source.is_file():
        return source
    return Path(sysconfig.get_path("data")) / "share/robot-pipeline/assets" / relative


def positive(value, label: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{label} must be finite and positive")
    return float(value)


class SimulationWorld:
    def __init__(self, config: dict):
        if not isinstance(config, dict) or set(config) - {
            "scene",
            "timestep_s",
            "initial_lift_m",
            "initial_base_pose",
            "product_jitter_m",
            "scene_seed",
            "viewer",
        }:
            raise ValueError("invalid robot.simulation config")
        self.viewer = config.get("viewer", False)
        if type(self.viewer) is not bool:
            raise ValueError("simulation.viewer must be a boolean")
        self.path = (
            Path(config["scene"]).expanduser().resolve()
            if "scene" in config
            else asset_path("scenes/single_rm_mobile.xml")
        )
        self.timestep = positive(config.get("timestep_s", 0.002), "timestep_s")
        self.initial_lift = config.get("initial_lift_m", 0.52315)
        if (
            type(self.initial_lift) not in (int, float)
            or not math.isfinite(self.initial_lift)
            or not 0 <= self.initial_lift <= 1.05
        ):
            raise ValueError("initial_lift_m must be in [0, 1.05]")
        pose = config.get("initial_base_pose", {"x_m": 0, "y_m": 0, "yaw_rad": 0})
        if (
            not isinstance(pose, dict)
            or set(pose) != {"x_m", "y_m", "yaw_rad"}
            or any(type(value) not in (int, float) or not math.isfinite(value) for value in pose.values())
        ):
            raise ValueError("initial_base_pose requires finite x_m, y_m and yaw_rad")
        self.initial_base_pose = tuple(float(pose[key]) for key in ("x_m", "y_m", "yaw_rad"))
        self.product_jitter = config.get("product_jitter_m", 0.0)
        if (
            type(self.product_jitter) not in (int, float)
            or not math.isfinite(self.product_jitter)
            or not 0 <= self.product_jitter <= 0.05
        ):
            raise ValueError("product_jitter_m must be in [0, 0.05]")
        seed = config.get("scene_seed")
        if seed is not None and (type(seed) is not int or not 0 <= seed < 2**64):
            raise ValueError("scene_seed must be a nonnegative 64-bit integer or null")
        self.configured_scene_seed = seed
        self.scene_seed = None
        self.lock = threading.RLock()
        self.model = self.data = None
        self.steps = 0
        self._remainder = 0.0
        self._base_velocity = (0.0, 0.0)
        self._cameras = {}
        self._depth_cameras = set()
        self._depth_rays = {}
        self._renderer = None
        self._render_executor = None

    @property
    def time(self) -> float:
        with self.lock:
            return self.steps * self.timestep

    def register_camera(self, name: str, width: int, height: int, *, depth: bool = False) -> None:
        if name in self._cameras:
            raise ValueError(f"duplicate simulation camera {name}")
        self._cameras[name] = (width, height)
        if depth:
            self._depth_cameras.add(name)

    def open(self, *, scene_seed: int | None = None) -> None:
        with self.lock:
            if self.model is not None:
                return
            if scene_seed is not None and (type(scene_seed) is not int or not 0 <= scene_seed < 2**64):
                raise ValueError("scene_seed must be a nonnegative 64-bit integer")
            try:
                import motrixsim
            except ImportError as exc:
                raise RuntimeError("simulation requires robot-pipeline[simulation]") from exc
            model = motrixsim.load_model(str(self.path))
            if self._depth_cameras:
                from motrixsim import low

                low.enable_immediate_raycast(model)
            model.options.timestep = self.timestep
            data = motrixsim.SceneData(model)
            for name, (width, height) in self._cameras.items():
                camera = model.cameras[name]
                camera.set_render_target("image", width, height)
                camera.set_near_far(0.02, 20.0)
            self.model, self.data = model, data
            self.steps = 0
            self._remainder = 0.0
            self._base_velocity = (0.0, 0.0)
            self._depth_rays.clear()
            self.scene_seed = None
            try:
                for name, value in zip(("base_x", "base_y", "base_yaw"), self.initial_base_pose):
                    if value:
                        self.initialize_joint(name, value)
                self.initialize_joint("lift", self.initial_lift)
                if self.product_jitter:
                    self.scene_seed = self.configured_scene_seed if scene_seed is None else scene_seed
                    if self.scene_seed is None:
                        self.scene_seed = secrets.randbits(64)
                    jitter_products(self.model, self.data, self.product_jitter, self.scene_seed)
                self.model.forward_kinematic(self.data)
            except Exception:
                self.model = self.data = None
                self.scene_seed = None
                raise

    def _require_open(self):
        if self.model is None:
            raise RuntimeError("simulation world is not connected")

    def positions(self, names) -> np.ndarray:
        with self.lock:
            self._require_open()
            return np.array([float(self.model.get_joint(n).get_dof_pos(self.data)[0]) for n in names])

    def targets(self, names, values) -> None:
        values = np.asarray(values, dtype=float)
        if values.shape != (len(names),) or not np.all(np.isfinite(values)):
            raise ValueError("actuator targets must be finite and match joint names")
        with self.lock:
            self._require_open()
            for name, value in zip(names, values):
                self.model.get_actuator(name).set_ctrl(self.data, float(value))

    def initialize_joint(self, name: str, value: float, *, actuated: bool = True) -> None:
        with self.lock:
            self._require_open()
            self.model.get_joint(name).set_dof_pos(self.data, [value])
            self.model.get_joint(name).set_dof_vel(self.data, [0.0])
            if actuated:
                self.targets([name], [value])
            self.model.forward_kinematic(self.data)

    def link_pose(self, name: str) -> np.ndarray:
        with self.lock:
            self._require_open()
            return np.array(self.model.get_link(name).get_pose(self.data), copy=True)

    def site_pose(self, name: str) -> np.ndarray:
        with self.lock:
            self._require_open()
            return np.array(self.model.get_site(name).get_pose(self.data), copy=True)

    def base_velocity(self, linear: float, angular: float) -> None:
        if not all(math.isfinite(v) for v in (linear, angular)):
            raise ValueError("base velocity must be finite")
        with self.lock:
            self._require_open()
            self._base_velocity = (linear, angular)
            if linear == angular == 0:
                self.targets(["base_x", "base_y", "base_yaw"], [0, 0, 0])

    def advance(self, dt: float) -> None:
        positive(dt, "control dt")
        if dt > 1.0:
            raise ValueError("control dt must not exceed one second")
        # Publish the previous completed control step and process window events.
        # Do this before stepping so a closed viewer cannot keep advancing physics.
        if self.viewer:
            self.sync_viewer()
        import motrixsim

        with self.lock:
            self._require_open()
            self._remainder += dt
            count = int((self._remainder + 1e-12) / self.timestep)
            for _ in range(count):
                theta = self.positions(["base_yaw"])[0]
                linear, angular = self._base_velocity
                self.targets(
                    ["base_x", "base_y", "base_yaw"], [linear * math.cos(theta), linear * math.sin(theta), angular]
                )
                motrixsim.step(self.model, self.data)
                self.steps += 1
            self._remainder -= count * self.timestep
            if not np.all(np.isfinite(self.data.dof_pos)):
                raise RuntimeError("simulation produced non-finite state")

    def camera_intrinsics(self, name: str) -> dict:
        with self.lock:
            self._require_open()
            width, height = self._cameras[name]
            focal = height / (2 * math.tan(math.radians(self.model.cameras[name].fovy) / 2))
            return {
                "width": width,
                "height": height,
                "fx": focal,
                "fy": focal,
                "cx": width / 2,
                "cy": height / 2,
                "model": "none",
                "coeffs": [0.0] * 5,
            }

    def start_renderer(self) -> None:
        # Creation, capture and disposal all execute on the same dedicated thread.
        with self.lock:
            self._require_open()
            if self._render_executor is None:
                self._render_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="motrix-render")
            executor = self._render_executor
        executor.submit(self._start_renderer).result()

    def _start_renderer(self):
        with self.lock:
            if self._renderer is None:
                from motrixsim.render import RenderApp

                renderer = RenderApp(headless=not self.viewer)
                try:
                    renderer.launch(self.model)
                    if self.viewer:
                        renderer.system_camera.set_view(
                            lookat=[-0.3, 0.0, 0.85], distance=6.5, elevation=-22.0, azimuth=35.0
                        )
                    renderer.sync(self.data)
                except Exception:
                    renderer.close()
                    raise
                self._renderer = renderer

    def sync_viewer(self) -> None:
        with self.lock:
            self._require_open()
            executor = self._render_executor
        if executor is None:
            raise RuntimeError("simulation viewer is not connected")
        executor.submit(self._sync_viewer).result()

    def _sync_viewer(self) -> None:
        with self.lock:
            self._require_open()
            if self._renderer.is_closed:
                raise RuntimeError("simulation viewer was closed; restart the robot service")
            self._renderer.sync(self.data)

    def capture(self, names: list[str], *, depth_mode="full") -> dict:
        if depth_mode not in {"full", "sparse", "none"}:
            raise ValueError("invalid depth capture mode")
        with self.lock:
            self._require_open()
            executor = self._render_executor
        if executor is None:
            raise RuntimeError("simulation renderer is not connected")
        return executor.submit(self._capture, names, depth_mode).result()

    def _capture(self, names, depth_mode="full"):
        with self.lock:
            self._require_open()
            tasks = [self._renderer.get_camera(self.model.cameras.get_index(name)).capture() for name in names]
            timestamp = time.time_ns()
            self._renderer.sync(self.data, wait=True)
            result = {"timestamp_ns": timestamp, "simulation_time_s": self.time}
            for name, task in zip(names, tasks):
                image = task.take_image()
                if image is None:
                    raise RuntimeError(f"camera {name} did not return an image")
                pixels = np.asarray(image.pixels).copy()
                pixels = pixels[:, :, :3].copy()
                result[name] = pixels
                if name in self._depth_cameras and depth_mode != "none":
                    result[name + "_depth"] = (
                        self._freeze_depth(name) if depth_mode == "sparse" else self._capture_depth(name)
                    )
            return result

    def _freeze_depth(self, name):
        """Clone all body coordinates without stepping; querying cannot observe future motion."""
        import motrixsim

        from robot.sensor.depth_samples import DepthSamples

        model = self.model
        data = motrixsim.SceneData(model)
        data.reset(model, self.data.dof_pos.copy(), self.data.dof_vel.copy(), forward_kinematic=True)
        intrinsics = self.camera_intrinsics(name)
        pose = pose7_to_transform(model.cameras[name].get_pose(data))
        rotation = pose[:3, :3] @ np.diag([1, -1, -1])

        def sample(u, v):
            ray = np.array([(u - intrinsics["cx"]) / intrinsics["fx"], (v - intrinsics["cy"]) / intrinsics["fy"], 1.0])
            ray /= np.linalg.norm(ray)
            # Serialize engine queries with live stepping, but retain the frozen data.
            with self.lock:
                return self._ray_depth(model, data, pose[:3, 3], rotation @ ray, ray[2])

        return DepthSamples((intrinsics["height"], intrinsics["width"]), sample)

    @staticmethod
    def _ray_depth(model, data, position, direction, optical_z):
        from motrixsim import low

        near_distance = 0.02 / optical_z
        origin = position + near_distance * direction
        query = low.RaycastInfo(low.Ray(origin.tolist(), direction.tolist()), 19.98 / optical_z, True)
        hit = low.raycast_closest(model, data, query)
        if hit is not None:
            z = (hit.distance + near_distance) * optical_z
            if 0.02 <= z <= 20.0:
                return round(z * 1000)
        return 0

    def _capture_depth(self, name):
        """Optical Z in millimetres, aligned to RGB; caller holds the world lock."""
        if name not in self._depth_rays:
            k = self.camera_intrinsics(name)
            u, v = np.meshgrid(np.arange(k["width"]), np.arange(k["height"]))
            rays = np.stack(((u - k["cx"]) / k["fx"], (v - k["cy"]) / k["fy"], np.ones_like(u)), axis=-1)
            rays = rays.reshape(-1, 3)
            rays /= np.linalg.norm(rays, axis=1, keepdims=True)
            self._depth_rays[name] = rays
        rays = self._depth_rays[name]
        pose = pose7_to_transform(self.model.cameras[name].get_pose(self.data))
        optical_rotation = pose[:3, :3] @ np.diag([1, -1, -1])
        directions = rays @ optical_rotation.T
        depth = np.zeros(len(rays), dtype=np.uint16)
        # Near/far are optical Z planes, whereas raycast returns radial distance.
        for i, direction in enumerate(directions):
            depth[i] = self._ray_depth(self.model, self.data, pose[:3, 3], direction, rays[i, 2])
        width, height = self._cameras[name]
        return depth.reshape(height, width)

    def close(self) -> None:
        executor = self._render_executor
        try:
            if executor is not None:
                try:
                    executor.submit(self._close_renderer).result()
                finally:
                    executor.shutdown(wait=True)
        finally:
            with self.lock:
                self._render_executor = None
                self.model = self.data = None

    def _close_renderer(self):
        with self.lock:
            if self._renderer is not None:
                try:
                    self._renderer.close()
                finally:
                    self._renderer = None
