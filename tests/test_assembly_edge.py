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

"""Assembly discovery and component commands through the Edge node."""

from types import SimpleNamespace

import httpx
import pytest
from fastapi.testclient import TestClient

from motrix_edge.adapter import discover_adapter
from motrix_edge.adapter.assembly_client import AssemblyAdapter, AssemblyClient
from motrix_edge.command import (
    CMD_COMPONENT_EXECUTE,
    CMD_COMPONENT_EXECUTE_MANY,
    Command,
    CommandDispatcher,
    CommandResult,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.node import EdgeNode, NodeState
from motrix_edge.server import create_app

MANIFEST = {
    "name": "mobile",
    "components": {
        "base": {
            "kind": "base",
            "operations": [{"name": "navigate_to_pose"}, {"name": "stop"}],
            "observations": [{"name": "map_pose", "frame_id": "map"}, {"name": "navigation_status"}],
        },
        "camera/head": {
            "kind": "camera",
            "operations": [],
            "observations": [{"name": "frame", "transport": "stream", "channels": ["color"]}],
        },
    },
    "compositions": [],
}


def test_discover_assembly_uses_single_endpoint(monkeypatch):
    calls = []

    class Client:
        def __init__(self, *args, **kwargs):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def close(self):
            pass

        def post(self, path):
            calls.append(path)
            return SimpleNamespace(raise_for_status=lambda: None, json=lambda: MANIFEST)

    monkeypatch.setattr("motrix_edge.adapter.httpx.Client", Client)
    adapter = discover_adapter()
    assert isinstance(adapter, AssemblyAdapter)
    assert calls == ["/v2/discover"]
    assert adapter.manifest == MANIFEST
    assert not hasattr(adapter, "rollout")
    with pytest.raises(ValueError, match="legacy arm/camera selection"):
        adapter.configure(enabled_arms=["left"])
    adapter.release()


def test_component_command_and_read_routes():
    def respond(request):
        if request.url.path == "/v2/commands/batch":
            return httpx.Response(
                200, json={"state": "accepted", "results": [{"index": 0, "result": {"state": "accepted"}}]}
            )
        if request.url.path == "/v2/commands":
            return httpx.Response(200, json={"state": "accepted"})
        if request.url.path == "/v2/observations":
            if request.url.params["name"] == "navigation_status":
                return httpx.Response(200, json={"value": {"state": "running"}})
            return httpx.Response(200, json={"value": {"frame_id": "map", "valid": True}})
        if request.url.path == "/v2/streams":
            return httpx.Response(
                200, content=b"jpeg-data", headers={"content-type": "image/jpeg", "x-timestamp-ns": "123"}
            )
        raise AssertionError(request.url.path)

    http = httpx.Client(base_url="http://pipeline", transport=httpx.MockTransport(respond))
    adapter = AssemblyAdapter("http://pipeline", MANIFEST, client=AssemblyClient("http://pipeline", client=http))
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)

    replies = []
    goal = {"x": 1.0, "y": 2.0, "yaw": 0.0}
    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE,
            params={"component": "base", "operation": "navigate_to_pose", "target": goal},
            reply_to=replies.append,
        )
    )
    assert replies.pop().data["state"] == "accepted"
    node.session_type = "capture"
    node.lifecycle.transition(NodeState.ACTIVE)
    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE,
            params={"component": "base", "operation": "navigate_to_pose", "target": goal},
            reply_to=replies.append,
        )
    )
    assert replies.pop().data["state"] == "accepted"
    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE_MANY,
            params={"commands": [{"component": "base", "operation": "navigate_to_pose", "target": goal}]},
            reply_to=replies.append,
        )
    )
    assert replies.pop().data["results"][0]["index"] == 0
    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE,
            params={"component": "base", "operation": "stop", "target": None},
            reply_to=replies.append,
        )
    )
    assert replies.pop().data["state"] == "accepted"

    app = create_app({"identity": {"edge_id": "test", "edge_name": "test", "edge_version": "1"}}, node=node)
    with TestClient(app) as edge:
        assert edge.get("/v1/components").json() == MANIFEST
        assert node.adapter_config_effective() is None
        assert edge.get("/v1/adapters/config").status_code == 404
        assert edge.get("/v1/adapters/current").status_code == 404
        assert edge.post("/v1/adapters/config", json={}).status_code == 404
        assert (
            edge.get("/v1/components/observations", params={"component": "base", "name": "map_pose"}).json()["value"][
                "frame_id"
            ]
            == "map"
        )

        assert (
            edge.get("/v1/components/observations", params={"component": "base", "name": "navigation_status"}).json()[
                "value"
            ]["state"]
            == "running"
        )
        stream = edge.get(
            "/v1/components/streams", params={"component": "camera/head", "name": "frame", "channel": "color"}
        )
        assert stream.content == b"jpeg-data"
        assert stream.headers["content-type"] == "image/jpeg"

    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE,
            params={"component": "base", "operation": "unsupported", "target": goal},
            reply_to=replies.append,
        )
    )
    assert replies.pop().code == ErrorCode.INVALID_ARGUMENT
    node._release_adapter()


@pytest.mark.parametrize(
    "path,params",
    [
        ("/v1/components/observations", {"component": "base", "name": "map_pose"}),
        ("/v1/components/streams", {"component": "camera/head", "name": "frame", "channel": "color"}),
    ],
)
def test_component_reads_return_unavailable_when_robot_disconnects(path, params):
    def disconnected(request):
        raise httpx.ConnectError("[Errno 111] Connection refused", request=request)

    http = httpx.Client(base_url="http://pipeline", transport=httpx.MockTransport(disconnected))
    adapter = AssemblyAdapter("http://pipeline", MANIFEST, client=AssemblyClient("http://pipeline", client=http))
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    app = create_app({"identity": {"edge_id": "test", "edge_name": "test", "edge_version": "1"}}, node=node)

    with TestClient(app) as edge:
        response = edge.get(path, params=params)
    assert response.status_code == 503
    assert response.json()["code"] == ErrorCode.UNAVAILABLE
    assert "Connection refused" in response.json()["detail"]
    node._release_adapter()


def test_capture_capability_uses_existing_edge_capture_methods():
    paths = []

    def respond(request):
        paths.append(request.url.path)
        if request.url.path == "/v2/health":
            return httpx.Response(200, json={"ready": True, "error": None})
        if request.url.path == "/v1/capture/status":
            return httpx.Response(
                200,
                json={"running": True, "meta": {"operator": "tester"}, "data_dir": "/tmp/capture", "recording": {}},
            )
        return httpx.Response(200, json={"status": "accepted"})

    http = httpx.Client(base_url="http://pipeline", transport=httpx.MockTransport(respond))
    manifest = {**MANIFEST, "capture": True}
    adapter = AssemblyAdapter("http://pipeline", manifest, client=AssemblyClient("http://pipeline", client=http))
    assert adapter.capture_status_supported
    adapter.reset()
    assert adapter.ready
    adapter.sync_capture_meta({"operator": "tester"})
    adapter.start_capture()
    assert adapter.capture_status().meta["operator"] == "tester"
    adapter.end_capture()
    adapter.cancel_capture()
    assert paths == [
        "/v2/reset",
        "/v2/health",
        "/v1/capture/sync",
        "/v1/capture/start",
        "/v1/capture/status",
        "/v1/capture/end",
        "/v1/capture/cancel",
    ]


def test_component_commands_allow_vendor_round_trip_time():
    class Bus:
        def __init__(self):
            self.timeouts = []

        def submit(self, command, timeout):
            self.timeouts.append((command.name, timeout))
            return CommandResult(status="ok")

    bus = Bus()
    dispatcher = CommandDispatcher(bus)
    dispatcher.dispatch(CMD_COMPONENT_EXECUTE)
    dispatcher.dispatch(CMD_COMPONENT_EXECUTE_MANY)
    dispatcher.dispatch("robot execute")
    assert bus.timeouts == [
        (CMD_COMPONENT_EXECUTE, 20.0),
        (CMD_COMPONENT_EXECUTE_MANY, 60.0),
        ("robot execute", 5.0),
    ]


def test_component_command_preserves_assembly_rejection_detail():
    def respond(request):
        if request.url.path == "/v2/commands":
            return httpx.Response(409, json={"detail": "map tracking requires calibrated T_base_arm"})
        if request.url.path == "/v2/commands/batch":
            return httpx.Response(422, json={"detail": "invalid map point"})
        raise AssertionError(request.url.path)

    http = httpx.Client(base_url="http://pipeline", transport=httpx.MockTransport(respond))
    manifest = {**MANIFEST, "compositions": [{"name": "track_map_target"}]}
    adapter = AssemblyAdapter("http://pipeline", manifest, client=AssemblyClient("http://pipeline", client=http))
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    replies = []
    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE,
            params={
                "component": "robot",
                "operation": "track_map_target",
                "target": {"frame": "map", "point": [1, 2, 3]},
            },
            reply_to=replies.append,
        )
    )
    reply = replies.pop()
    assert reply.code == ErrorCode.CONFLICT
    assert reply.error == "map tracking requires calibrated T_base_arm"

    node._dispatch(
        Command(
            CMD_COMPONENT_EXECUTE_MANY,
            params={"commands": [{"component": "robot", "operation": "track_map_target", "target": None}]},
            reply_to=replies.append,
        )
    )
    reply = replies.pop()
    assert reply.code == ErrorCode.INVALID_ARGUMENT
    assert reply.error == "invalid map point"
    node._release_adapter()
