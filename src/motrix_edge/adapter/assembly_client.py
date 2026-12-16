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
    PATH_ASSEMBLY_DISCOVER,
    PATH_ASSEMBLY_HEALTH,
    PATH_ASSEMBLY_OBSERVATIONS,
    PATH_ASSEMBLY_RECORDING_CANCEL,
    PATH_ASSEMBLY_RECORDING_END,
    PATH_ASSEMBLY_RECORDING_START,
    PATH_ASSEMBLY_STOP,
    PATH_ASSEMBLY_STREAMS,
    PATH_ASSEMBLY_TASKS,
)
from .base import AdapterCapability, HealthStatus, RobotCapabilities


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
        return response.content, response.headers.get("content-type", "application/octet-stream"), {
            key: value
            for key, value in response.headers.items()
            if key.lower() in {"x-timestamp-ns", "x-depth-alignment", "x-depth-encoding"}
        }

    def task_status(self, component: str, task_id: str) -> dict:
        response = self._client.get(PATH_ASSEMBLY_TASKS, params={"component": component, "task_id": task_id})
        response.raise_for_status()
        return response.json()

    def cancel(self, component: str, task_id: str) -> dict:
        response = self._client.delete(PATH_ASSEMBLY_TASKS, params={"component": component, "task_id": task_id})
        response.raise_for_status()
        return response.json()

    def safe_stop(self) -> dict:
        response = self._client.post(PATH_ASSEMBLY_STOP)
        response.raise_for_status()
        return response.json()

    def recording_start(self, meta: dict) -> dict:
        response = self._client.post(PATH_ASSEMBLY_RECORDING_START, json={"meta": meta})
        response.raise_for_status()
        return response.json()

    def recording_end(self) -> dict:
        response = self._client.post(PATH_ASSEMBLY_RECORDING_END)
        response.raise_for_status()
        return response.json()

    def recording_cancel(self) -> dict:
        response = self._client.post(PATH_ASSEMBLY_RECORDING_CANCEL)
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
                AdapterCapability.CAPTURE: False,
                AdapterCapability.EXECUTE: False,
                AdapterCapability.STREAMING: False,
            },
        )

    def health(self) -> HealthStatus:
        status = self.client.health()
        return HealthStatus(ok=bool(status.get("ready")) and not status.get("error"), detail=status.get("error") or "")

    def observe(self) -> None:
        """High-rate preview is optional; component observations are queried by name."""
        return None

    def capture_status(self) -> None:
        return None

    def release(self) -> None:
        self.client.close()

    def safe_stop(self) -> None:
        self.client.safe_stop()

    def execute_operation(self, component: str, operation: str, target: object) -> dict:
        return self.client.execute(component, operation, target)

    def observe_component(self, component: str, name: str) -> object:
        return self.client.observe(component, name)

    def read_stream(self, component: str, name: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        return self.client.read_stream(component, name, channel)

    def task_status(self, component: str, task_id: str) -> dict:
        return self.client.task_status(component, task_id)

    def cancel_task(self, component: str, task_id: str) -> dict:
        return self.client.cancel(component, task_id)

    def recording_start(self, meta: dict) -> dict:
        if not self.manifest.get("recording"):
            raise ValueError("robot recording is not configured")
        return self.client.recording_start(meta)

    def recording_end(self) -> dict:
        return self.client.recording_end()

    def recording_cancel(self) -> dict:
        return self.client.recording_cancel()
