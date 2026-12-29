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

"""Data-driven Edge client for an assembled robot."""

from __future__ import annotations

from typing import Any

import httpx

from .assembly_contract import (
    PATH_ASSEMBLY_COMMANDS,
    PATH_ASSEMBLY_COMMANDS_BATCH,
    PATH_ASSEMBLY_HEALTH,
    PATH_ASSEMBLY_OBSERVATIONS,
    PATH_ASSEMBLY_RESET,
    PATH_ASSEMBLY_STOP,
    PATH_ASSEMBLY_STREAMS,
)
from .base import CaptureStatus, HealthStatus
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

    def close(self) -> None:
        if self._owns_client:
            self._client.close()

    def health(self) -> dict:
        response = self._client.get(PATH_ASSEMBLY_HEALTH)
        response.raise_for_status()
        return response.json()

    def execute(self, component: str, operation: str, target: Any) -> dict:
        response = self._client.post(
            PATH_ASSEMBLY_COMMANDS, json={"component": component, "operation": operation, "target": target}
        )
        self._raise_command_error(response)
        return response.json()

    def execute_many(self, commands: list[dict[str, Any]]) -> dict:
        response = self._client.post(PATH_ASSEMBLY_COMMANDS_BATCH, json={"commands": commands}, timeout=65.0)
        self._raise_command_error(response)
        return response.json()

    @staticmethod
    def _raise_command_error(response: httpx.Response) -> None:
        if response.status_code in (409, 422):
            try:
                detail = response.json().get("detail")
            except (ValueError, AttributeError):
                detail = None
            if isinstance(detail, str) and detail:
                if response.status_code == 409:
                    raise RuntimeError(detail)
                raise ValueError(detail)
        response.raise_for_status()

    def observe(self, component: str, name: str) -> Any:
        response = self._client.get(PATH_ASSEMBLY_OBSERVATIONS, params={"component": component, "name": name})
        response.raise_for_status()
        return response.json()["value"]

    def read_stream(self, component: str, name: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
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
                if key.lower()
                in {
                    "x-timestamp-ns",
                    "x-depth-alignment",
                    "x-depth-encoding",
                    "x-depth-scale-m",
                    "x-depth-invalid-value",
                }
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
        self.manifest = manifest
        self.name = manifest["name"]

    @property
    def capture_status_supported(self) -> bool:
        return bool(self.manifest.get("capture"))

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
        if component == "robot":
            operations = self.manifest.get("compositions", [])
        else:
            descriptor = self.manifest["components"].get(component)
            operations = [] if descriptor is None else descriptor["operations"]
        if operation not in {item["name"] for item in operations}:
            raise ValueError(f"unsupported operation {component}.{operation}")
        return self.client.execute(component, operation, target)

    def execute_operations(self, commands: list[dict[str, object]]) -> dict:
        return self.client.execute_many(commands)

    def observe_component(self, component: str, name: str) -> object:
        return self.client.observe(component, name)

    def read_stream(self, component: str, name: str, channel: str) -> tuple[bytes, str, dict[str, str]]:
        descriptor = self.manifest["components"].get(component)
        streams = [] if descriptor is None else descriptor["observations"]
        if not any(
            item["name"] == name and item.get("transport") == "stream" and channel in item.get("channels", [])
            for item in streams
        ):
            raise ValueError(f"unsupported stream {component}.{name}/{channel}")
        return self.client.read_stream(component, name, channel)
