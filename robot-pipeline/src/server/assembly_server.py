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

"""HTTP surface for component operations and low-rate JSON observations."""

from __future__ import annotations

import threading
import time
from contextlib import asynccontextmanager
from typing import Any

import numpy as np
from fastapi import FastAPI, HTTPException, Response
from pydantic import BaseModel, ConfigDict
from robot.base_robot import BaseRobot

from motrix_edge.adapter.assembly_contract import (
    PATH_ASSEMBLY_COMMANDS,
    PATH_ASSEMBLY_COMMANDS_BATCH,
    PATH_ASSEMBLY_DISCOVER,
    PATH_ASSEMBLY_HEALTH,
    PATH_ASSEMBLY_OBSERVATIONS,
    PATH_ASSEMBLY_RESET,
    PATH_ASSEMBLY_STOP,
    PATH_ASSEMBLY_STREAMS,
)
from motrix_edge.adapter.http_contract import (
    PATH_CAPTURE_CANCEL,
    PATH_CAPTURE_END,
    PATH_CAPTURE_START,
    PATH_CAPTURE_STATUS,
    PATH_CAPTURE_SYNC,
)


class CommandRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    component: str
    operation: str
    target: Any


class BatchCommandRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    commands: list[CommandRequest]


class CaptureSyncRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    meta: dict


def create_assembly_app(robot: BaseRobot, *, control_hz: float = 100.0) -> FastAPI:
    if control_hz <= 0:
        raise ValueError("control_hz must be positive")
    stop_event = threading.Event()
    worker: threading.Thread | None = None
    last_error: str | None = None

    def control_loop() -> None:
        nonlocal last_error
        period = 1.0 / control_hz
        while not stop_event.is_set():
            started = time.monotonic()
            try:
                robot.tick(period)
            except Exception as exc:
                last_error = str(exc)
                robot.safe_stop()
            stop_event.wait(max(0.0, period - (time.monotonic() - started)))

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        nonlocal worker
        robot.connect()
        try:
            if robot.capture is not None:
                robot.capture.connected()
        except Exception:
            robot.disconnect()
            raise
        stop_event.clear()
        if any(component.REQUIRES_TICK for component in robot.controllers.values()):
            worker = threading.Thread(target=control_loop, name=f"{robot.name}-control", daemon=True)
            worker.start()
        try:
            yield
        finally:
            stop_event.set()
            if worker is not None:
                worker.join(timeout=2.0)
            robot.disconnect()

    app = FastAPI(lifespan=lifespan)

    @app.post(PATH_ASSEMBLY_DISCOVER)
    def discover() -> dict:
        return robot.manifest()

    @app.get(PATH_ASSEMBLY_HEALTH)
    def health() -> dict:
        return {"ready": robot.ready, "error": last_error}

    @app.post(PATH_ASSEMBLY_COMMANDS)
    def command(request: CommandRequest) -> dict:
        try:
            return robot.execute(request.component, request.operation, request.target)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.post(PATH_ASSEMBLY_COMMANDS_BATCH)
    def command_batch(request: BatchCommandRequest) -> dict:
        try:
            return robot.execute_many([item.model_dump() for item in request.commands])
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.get(PATH_ASSEMBLY_OBSERVATIONS)
    def observation(component: str, name: str) -> dict:
        try:
            value = robot.observe(component, name)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        if name == "frame" or isinstance(value, (bytes, bytearray)):
            raise HTTPException(status_code=501, detail="binary observation needs a stream transport")
        if isinstance(value, np.ndarray):
            value = value.tolist()
        return {"component": component, "name": name, "value": value}

    @app.get(PATH_ASSEMBLY_STREAMS)
    def stream(component: str, name: str, channel: str) -> Response:
        try:
            content, media_type, headers = robot.observe_stream(component, name, channel)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return Response(content=content, media_type=media_type, headers=headers)

    @app.post(PATH_ASSEMBLY_STOP)
    def stop() -> dict:
        robot.safe_stop()
        return {"state": "accepted"}

    @app.post(PATH_ASSEMBLY_RESET)
    def reset() -> dict:
        try:
            return robot.reset()
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    def capture():
        if robot.capture is None:
            raise HTTPException(status_code=404, detail="robot does not support capture")
        return robot.capture

    @app.post(PATH_CAPTURE_START)
    def capture_start() -> dict:
        try:
            capture().start()
        except (RuntimeError, TimeoutError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        return {"status": "accepted"}

    @app.post(PATH_CAPTURE_END)
    def capture_end() -> dict:
        try:
            capture().finish()
        except (RuntimeError, TimeoutError) as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        return {"status": "accepted"}

    @app.post(PATH_CAPTURE_CANCEL)
    def capture_cancel() -> dict:
        capture().cancel()
        return {"status": "accepted"}

    @app.post(PATH_CAPTURE_SYNC)
    def capture_sync(request: CaptureSyncRequest) -> dict:
        try:
            capture().sync(request.meta)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return {"status": "accepted"}

    @app.get(PATH_CAPTURE_STATUS)
    def capture_status() -> dict:
        return capture().status()

    return app
