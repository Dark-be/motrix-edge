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

"""MCAP capture mapping owned by the dual-arm assembly, not the component interface."""

from __future__ import annotations

import math
import threading
import time
from typing import TYPE_CHECKING

import numpy as np
from collector.mcap_collector import ActMcapCollector
from streams.recording import MultiStreamRecorder

from robot.piper_component import PiperArmComponent

if TYPE_CHECKING:
    from robot.dual_arm_teleop import DualArmTeleopRobot


class DualArmMcapCapture:
    """Sample follower arms and color cameras into the existing ACT MCAP contract."""

    def __init__(
        self, robot: DualArmTeleopRobot, config: dict, *, state_hz: float = 100.0, robot_type: str = "dual_arm_teleop"
    ):
        if not isinstance(config, dict) or config.get("type", "act_mcap") != "act_mcap":
            raise ValueError("dual-arm capture requires an act_mcap collector config")
        if not math.isfinite(state_hz) or state_hz <= 0:
            raise ValueError("capture state_hz must be positive and finite")
        self.robot = robot
        self.state_hz = state_hz
        if set(robot.pairs.values()) != {"arm/left", "arm/right"}:
            raise ValueError("dual-arm capture requires arm/left and arm/right followers")
        self.arms = ("arm/left", "arm/right")
        for name in self.arms:
            if not isinstance(robot.controllers[name], PiperArmComponent):
                raise ValueError(f"capture follower {name!r} must be a Piper arm")
        self.cameras = {
            name: sensor
            for name, sensor in robot.sensors.items()
            if any(spec.name == "frame" and "color" in spec.channels for spec in sensor.OBSERVATIONS)
        }
        if set(self.cameras) != {"camera/head", "camera/left_wrist", "camera/right_wrist"}:
            raise ValueError("dual-arm capture requires head, left_wrist and right_wrist color cameras")
        if any(not name.startswith("camera/") or name.count("/") != 1 for name in self.cameras):
            raise ValueError("capture camera names must have the form camera/<name>")
        collector = ActMcapCollector(config)
        collector.set_robot_meta(robot.name, robot_type)
        dims = [
            {
                "index": arm_index * 7 + offset,
                "arm": arm.rsplit("/", 1)[-1],
                "kind": "joint",
                "name": f"joint_{offset + 1}",
            }
            for arm_index, arm in enumerate(self.arms)
            for offset in range(6)
        ]
        dims.extend(
            {"index": arm_index * 7 + 6, "arm": arm.rsplit("/", 1)[-1], "kind": "gripper", "name": "gripper"}
            for arm_index, arm in enumerate(self.arms)
        )
        dims.sort(key=lambda item: item["index"])
        collector.set_state_layout(
            {"state_layout": "joint+gripper", "action_layout": "joint+gripper", "state_dims": dims, "action_dims": dims}
        )
        capacities = {"state": max(1, math.ceil(state_hz))}
        capacities.update(
            {f"image:{name}": max(1, math.ceil(self._camera_fps(sensor))) for name, sensor in self.cameras.items()}
        )
        self.recorder = MultiStreamRecorder(collector, capacities)
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._lock = threading.Lock()
        self._running = False

    @staticmethod
    def _camera_fps(sensor) -> float:
        fps = getattr(sensor, "color_fps", getattr(sensor, "fps", None))
        if type(fps) not in (int, float) or not math.isfinite(fps) or fps <= 0:
            raise ValueError("captured camera must declare a positive fps")
        return float(fps)

    def connected(self) -> None:
        """Snapshot the control mode after Piper drivers have connected."""
        self.recorder.set_control_layout(
            {
                "arms": {
                    name.rsplit("/", 1)[-1]: self.robot.controllers[name].driver.control_detail for name in self.arms
                }
            }
        )

    def start(self) -> None:
        with self._lock:
            if self._running or not self.robot.ready or any(thread.is_alive() for thread in self._threads):
                raise RuntimeError("capture already running or robot not ready")
            self.recorder.start()
            self._stop = threading.Event()
            stop = self._stop
            self._threads = [
                threading.Thread(target=self._sample_state, args=(stop,), name="capture-state", daemon=True)
            ]
            self._threads.extend(
                threading.Thread(target=self._sample_camera, args=(name, stop), name=f"capture-{name}", daemon=True)
                for name in self.cameras
            )
            self._running = True
            try:
                for thread in self._threads:
                    thread.start()
            except Exception:
                self._stop.set()
                for thread in self._threads:
                    if thread.ident is not None:
                        thread.join()
                self.recorder.cancel()
                self._running = False
                raise

    def _sample_state(self, stop: threading.Event) -> None:
        period = 1.0 / self.state_hz
        while not stop.is_set():
            started = time.monotonic()
            token = self.recorder.admission()
            if token is None:
                return
            try:
                states, commands = [], []
                for name in self.arms:
                    with self.robot._controller_locks[name]:
                        state, command = self.robot.controllers[name].capture_sample()
                    states.extend(state)
                    commands.extend(command)
                self.recorder.publish_state(
                    {"observations/qpos": np.asarray(states), "action": np.asarray(commands)}, admission=token
                )
            except Exception:
                self.recorder.record_source_drop("state", admission=token)
            stop.wait(max(0, period - (time.monotonic() - started)))

    def _sample_camera(self, name: str, stop: threading.Event) -> None:
        period = 1.0 / self._camera_fps(self.cameras[name])
        while not stop.is_set():
            started = time.monotonic()
            token = self.recorder.admission()
            if token is None:
                return
            try:
                image, media_type, _ = self.robot.observe_stream(name, "frame", "color")
                if media_type != "image/jpeg":
                    raise ValueError(f"camera {name!r} must return JPEG")
                self.recorder.publish_image(
                    {f"observations/images/cam_{name.rsplit('/', 1)[-1]}": np.frombuffer(image, dtype=np.uint8)},
                    name,
                    admission=token,
                )
            except Exception:
                self.recorder.record_source_drop(f"image:{name}", admission=token)
            stop.wait(max(0, period - (time.monotonic() - started)))

    def _close(self, *, cancel: bool) -> None:
        with self._lock:
            self._stop.set()
            for thread in self._threads:
                thread.join(timeout=2.0)
            if any(thread.is_alive() for thread in self._threads):
                self.recorder.cancel()
                self._running = False
                raise TimeoutError("capture sensor did not stop within 2 seconds")
            self._threads.clear()
            self._running = False
            if cancel:
                self.recorder.cancel()
            elif self.recorder.active or self.recorder.settling:
                self.recorder.finish()
            else:
                raise RuntimeError("no capture episode is running")

    def finish(self) -> None:
        self._close(cancel=False)

    def cancel(self) -> None:
        self._close(cancel=True)

    def sync(self, meta: dict) -> None:
        self.recorder.set_meta(meta)

    def status(self) -> dict:
        meta = self.recorder.meta
        meta.pop("recording", None)
        meta.pop("signal_layouts", None)
        return {
            "running": self._running,
            "meta": meta,
            "data_dir": str(self.recorder.save_dir.resolve()),
            "recording": self.recorder.status(),
            "head_skip": None,
        }
