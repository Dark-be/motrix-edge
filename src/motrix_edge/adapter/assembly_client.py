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

"""Data-driven Edge client for an assembled robot."""

from __future__ import annotations

from typing import Any

import httpx

from .assembly_contract import (
    PATH_ASSEMBLY_COMMANDS,
    PATH_ASSEMBLY_COMMANDS_BATCH,
    PATH_ASSEMBLY_DISCOVER,
    PATH_ASSEMBLY_HEALTH,
    PATH_ASSEMBLY_OBSERVATIONS,
    PATH_ASSEMBLY_RESET,
    PATH_ASSEMBLY_STOP,
    PATH_ASSEMBLY_STREAMS,
)
from .base import AdapterCapability, CaptureStatus, HealthStatus, RobotCapabilities
from .http_contract import (
    PATH_CAPTURE_CANCEL,
    PATH_CAPTURE_END,
    PATH_CAPTURE_START,
    PATH_CAPTURE_STATUS,
    PATH_CAPTURE_SYNC,
)


class AssemblyClient:
    """Pass typed component intent through without an arm layout assumption."""

    def __init__(self, endpoint: str, *, client: httpx.Client | None = None):
        self._client = client or httpx.Client(base_url=endpoint, timeout=15.0)
        self._owns_client = client is None
        self._manifest: dict | None = None

    def close(self) -> None:
        if self._owns_client:
            self._client.close()

    def discover(self) -> dict:
        response = self._client.post(PATH_ASSEMBLY_DISCOVER)
        response.raise_for_status()
        self._manifest = response.json()
        return self._manifest

    def health(self) -> dict:
        response = self._client.get(PATH_ASSEMBLY_HEALTH)
        response.raise_for_status()
        return response.json()

    def execute(self, component: str, operation: str, target: Any) -> dict:
        if self._manifest is None:
            self.discover()
        if component == "robot":
            operations = self._manifest.get("compositions", [])
        else:
            descriptor = self._manifest["components"].get(component)
            operations = [] if descriptor is None else descriptor["operations"]
        if operation not in {item["name"] for item in operations}:
            raise ValueError(f"unsupported operation {component}.{operation}")
        response = self._client.post(
            PATH_ASSEMBLY_COMMANDS, json={"component": component, "operation": operation, "target": target}
        )
        response.raise_for_status()
        return response.json()

    def execute_many(self, commands: list[dict[str, Any]]) -> dict:
        response = self._client.post(PATH_ASSEMBLY_COMMANDS_BATCH, json={"commands": commands}, timeout=65.0)
        response.raise_for_status()
        return response.json()

    def observe(self, component: str, name: str) -> Any:
        response = self._client.get(PATH_ASSEMBLY_OBSERVATIONS, params={"component": component, "name": name})
        response.raise_for_status()
        return response.json()["value"]

    def read_stream(self, component: str, name: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        if self._manifest is None:
            self.discover()
        descriptor = self._manifest["components"].get(component)
        streams = [] if descriptor is None else descriptor["observations"]
        if not any(
            item["name"] == name and item.get("transport") == "stream" and channel in item.get("channels", [])
            for item in streams
        ):
            raise ValueError(f"unsupported stream {component}.{name}/{channel}")
        response = self._client.get(
            PATH_ASSEMBLY_STREAMS, params={"component": component, "name": name, "channel": channel}
        )
        response.raise_for_status()
        return (
            response.content,
            response.headers.get("content-type", "application/octet-stream"),
            {
                key: value
                for key, value in response.headers.items()
                if key.lower() in {"x-timestamp-ns", "x-depth-alignment", "x-depth-encoding"}
            },
        )

    def safe_stop(self) -> dict:
        response = self._client.post(PATH_ASSEMBLY_STOP)
        response.raise_for_status()
        return response.json()

    def reset(self) -> dict:
        response = self._client.post(PATH_ASSEMBLY_RESET)
        response.raise_for_status()
        return response.json()

    def capture_command(self, path: str, payload: dict | None = None) -> None:
        response = self._client.post(path, json=payload)
        if response.status_code == 422:
            raise ValueError(response.json().get("detail", "invalid capture metadata"))
        response.raise_for_status()

    def capture_status(self) -> dict:
        response = self._client.get(PATH_CAPTURE_STATUS)
        response.raise_for_status()
        return response.json()


class AssemblyAdapter:
    """Node-facing view of a discovered assembly, without a joint-vector contract."""

    type = "assembly"

    def __init__(self, endpoint: str, manifest: dict, *, client: AssemblyClient | None = None):
        self.client = client or AssemblyClient(endpoint)
        self.client._manifest = manifest
        self.manifest = manifest
        self.name = manifest["name"]

    @property
    def capabilities(self) -> RobotCapabilities:
        observations = [
            f"{component}/{item['name']}"
            for component, descriptor in self.manifest["components"].items()
            for item in descriptor["observations"]
        ]
        return RobotCapabilities(
            observation_keys=observations,
            action_spaces=[],
            capabilities={
                AdapterCapability.CAPTURE: bool(self.manifest.get("capture")),
                AdapterCapability.EXECUTE: False,
                AdapterCapability.STREAMING: any(
                    item.get("transport") == "stream"
                    for descriptor in self.manifest["components"].values()
                    for item in descriptor["observations"]
                ),
            },
        )

    def health(self) -> HealthStatus:
        status = self.client.health()
        return HealthStatus(ok=bool(status.get("ready")) and not status.get("error"), detail=status.get("error") or "")

    @property
    def ready(self) -> bool:
        return self.health().ok

    def configure(self, *, enabled_arms=None, enabled_cameras=None) -> None:
        if enabled_arms is not None or enabled_cameras is not None:
            raise ValueError("assembled robots do not use legacy arm/camera selection")

    def reset(self) -> None:
        self.client.reset()

    def set_teleop(self, enabled: bool, mode: str | None = None) -> None:
        self.execute_operation("robot", "teleop", {"enabled": enabled, "mode": mode or "absolute"})

    def observe(self) -> None:
        """High-rate preview is optional; component observations are queried by name."""
        return None

    def capture_status(self) -> CaptureStatus | None:
        if not self.manifest.get("capture"):
            return None
        try:
            body = self.client.capture_status()
        except httpx.HTTPError:
            return None
        return CaptureStatus(
            running=bool(body.get("running")),
            meta=dict(body.get("meta") or {}),
            data_dir=body.get("data_dir"),
            recording=dict(body.get("recording") or {}),
            head_skip=body.get("head_skip"),
        )

    def start_capture(self) -> None:
        self.client.capture_command(PATH_CAPTURE_START)

    def end_capture(self) -> None:
        self.client.capture_command(PATH_CAPTURE_END)

    def cancel_capture(self) -> None:
        self.client.capture_command(PATH_CAPTURE_CANCEL)

    def sync_capture_meta(self, meta: dict) -> None:
        self.client.capture_command(PATH_CAPTURE_SYNC, {"meta": meta})

    def release(self) -> None:
        self.client.close()

    def safe_stop(self) -> None:
        self.client.safe_stop()

    def execute_operation(self, component: str, operation: str, target: object) -> dict:
        return self.client.execute(component, operation, target)

    def execute_operations(self, commands: list[dict[str, object]]) -> dict:
        return self.client.execute_many(commands)

    def observe_component(self, component: str, name: str) -> object:
        return self.client.observe(component, name)

    def read_stream(self, component: str, name: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        return self.client.read_stream(component, name, channel)
