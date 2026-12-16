# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""Explicit robot-level observation recording; no device-specific schema or automatic nav capture."""

from __future__ import annotations

import json
import math
import shutil
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:
    from robot.assembly import RobotAssembly


@dataclass(frozen=True)
class RecordedStream:
    component: str
    observation: str
    hz: float
    channel: str | None = None


class ObservationRecorder:
    """Sample each selected observation independently into one episode directory."""

    def __init__(self, robot: RobotAssembly, config: dict[str, Any]):
        if not isinstance(config, dict) or set(config) != {"save_dir", "streams"}:
            raise ValueError("robot.recording requires save_dir and streams")
        save_dir = config["save_dir"]
        if not isinstance(save_dir, str) or not save_dir.strip():
            raise ValueError("robot.recording.save_dir must be a nonempty path")
        declarations = config["streams"]
        if not isinstance(declarations, list) or not declarations:
            raise ValueError("robot.recording.streams must be a nonempty list")
        self.robot = robot
        self.save_dir = Path(save_dir).resolve()
        self.streams: list[RecordedStream] = []
        seen: set[tuple[str, str, str | None]] = set()
        for entry in declarations:
            if not isinstance(entry, dict) or set(entry) - {"component", "observation", "channel", "hz"}:
                raise ValueError("recording stream has invalid fields")
            try:
                component, name, channel, hz = (
                    entry["component"],
                    entry["observation"],
                    entry.get("channel"),
                    entry["hz"],
                )
            except KeyError as exc:
                raise ValueError(f"recording stream requires {exc.args[0]}") from exc
            if not isinstance(component, str) or not isinstance(name, str):
                raise ValueError("recording stream component and observation must be strings")
            if type(hz) not in (int, float) or not math.isfinite(hz) or hz <= 0:
                raise ValueError("recording stream hz must be positive and finite")
            source = robot.controllers.get(component) or robot.sensors.get(component)
            spec = next((item for item in source.OBSERVATIONS if item.name == name), None) if source else None
            if spec is None or (spec.transport == "stream" and channel not in spec.channels):
                raise ValueError(f"recording stream {component}.{name}/{channel} is unavailable")
            if spec.transport == "json" and channel is not None:
                raise ValueError("JSON recording observation cannot select a channel")
            key = (component, name, channel)
            if key in seen:
                raise ValueError(f"duplicate recording stream {key!r}")
            seen.add(key)
            self.streams.append(RecordedStream(component, name, float(hz), channel))
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._path: Path | None = None
        self._counts = [0] * len(self.streams)
        self._errors: list[str] = []
        self._lock = threading.Lock()

    @property
    def active(self) -> bool:
        return self._path is not None

    @staticmethod
    def _json_default(value: Any) -> Any:
        if isinstance(value, np.ndarray):
            return value.tolist()
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(f"observation value is not JSON serializable: {type(value).__name__}")

    def start(self, meta: dict[str, Any]) -> None:
        if self.active:
            raise RuntimeError("recording already active")
        if not self.robot.ready:
            raise RuntimeError("robot is not ready")
        self.save_dir.mkdir(parents=True, exist_ok=True)
        path = self.save_dir / f"episode-{time.time_ns()}-{uuid.uuid4().hex[:8]}"
        path.mkdir()
        try:
            (path / "meta.json").write_text(
                json.dumps(
                    {"robot": self.robot.name, "meta": meta, "streams": [vars(item) for item in self.streams]},
                    ensure_ascii=False,
                ),
                encoding="utf-8",
            )
        except BaseException:
            shutil.rmtree(path)
            raise
        self._path = path
        self._counts = [0] * len(self.streams)
        self._errors = []
        self._stop.clear()
        self._threads = [
            threading.Thread(target=self._sample, args=(index, item, path), daemon=True, name=f"record-{index}")
            for index, item in enumerate(self.streams)
        ]
        for thread in self._threads:
            thread.start()

    def _sample(self, index: int, item: RecordedStream, path: Path) -> None:
        interval = 1.0 / item.hz
        next_sample = time.monotonic()
        try:
            with (path / f"stream-{index}.jsonl").open("w", encoding="utf-8") as log:
                while not self._stop.is_set():
                    started = time.monotonic()
                    if item.channel is None:
                        value = self.robot.observe(item.component, item.observation)
                        event = {"received_at_ns": time.time_ns(), "value": value}
                    else:
                        content, mime, headers = self.robot.observe_stream(
                            item.component, item.observation, item.channel
                        )
                        suffix = ".jpg" if mime == "image/jpeg" else ".png" if mime == "image/png" else ".bin"
                        file_name = f"stream-{index}-{self._counts[index]:06d}{suffix}"
                        (path / file_name).write_bytes(content)
                        event = {"received_at_ns": time.time_ns(), "file": file_name, "mime": mime, "headers": headers}
                    log.write(json.dumps(event, default=self._json_default, ensure_ascii=False) + "\n")
                    log.flush()
                    self._counts[index] += 1
                    next_sample = max(next_sample + interval, started + interval)
                    self._stop.wait(max(0.0, next_sample - time.monotonic()))
        except Exception as exc:
            with self._lock:
                self._errors.append(f"{item.component}.{item.observation}: {exc}")

    def _finish(self) -> dict[str, Any]:
        if self._path is None:
            raise RuntimeError("recording is not active")
        self._stop.set()
        for thread in self._threads:
            thread.join()
        path = self._path
        result = {"path": str(path), "samples": list(self._counts), "errors": list(self._errors)}
        self._path = None
        self._threads = []
        return result

    def end(self) -> dict[str, Any]:
        return self._finish()

    def cancel(self) -> None:
        path = self._finish()["path"]
        shutil.rmtree(path)
