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

"""Read-only component discovery, observation and streams for Edge clients."""

import httpx
from fastapi import APIRouter, Response

from motrix_edge.errors import ErrorCode, ServiceError
from motrix_edge.server.deps import Services


def build_router(services: Services) -> APIRouter:
    router = APIRouter()

    def assembly_adapter():
        node = services.node
        if node is None or node.adapter is None:
            raise ServiceError("robot not bound", code=ErrorCode.NOT_FOUND)
        adapter = node.adapter
        if not hasattr(adapter, "manifest"):
            raise ServiceError("component discovery unsupported", code=ErrorCode.NOT_IMPLEMENTED)
        return adapter

    def upstream_error(exc: httpx.HTTPError) -> ServiceError:
        # Component reads are polled by Console. An offline robot is an expected
        # availability failure, not an unhandled exception on every poll.
        code = ErrorCode.UNAVAILABLE if isinstance(exc, httpx.RequestError) else ErrorCode.UPSTREAM_ERROR
        return ServiceError(f"robot component read failed: {exc}", code=code)

    @router.get("/v1/components")
    def components() -> dict:
        return assembly_adapter().manifest

    @router.get("/v1/components/observations")
    def observation(component: str, name: str) -> dict:
        adapter = assembly_adapter()
        try:
            value = adapter.observe_component(component, name)
        except ValueError as exc:
            raise ServiceError(str(exc), code=ErrorCode.INVALID_ARGUMENT) from exc
        except httpx.HTTPError as exc:
            raise upstream_error(exc) from exc
        return {"component": component, "name": name, "value": value}

    @router.get("/v1/components/streams")
    def stream(component: str, name: str, channel: str) -> Response:
        adapter = assembly_adapter()
        try:
            content, media_type, headers = adapter.read_stream(component, name, channel)
        except ValueError as exc:
            raise ServiceError(str(exc), code=ErrorCode.INVALID_ARGUMENT) from exc
        except httpx.HTTPError as exc:
            raise upstream_error(exc) from exc
        return Response(content=content, media_type=media_type, headers=headers)

    return router
