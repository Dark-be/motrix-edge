"""Assembly discovery and component commands through the Edge node."""

from types import SimpleNamespace

import httpx
from fastapi.testclient import TestClient

from motrix_edge.adapter import discover_adapter
from motrix_edge.adapter.assembly_client import AssemblyAdapter, AssemblyClient
from motrix_edge.command import (
    CMD_COMPONENT_CANCEL,
    CMD_COMPONENT_EXECUTE,
    CMD_ROBOT_RECORDING_CANCEL,
    CMD_ROBOT_RECORDING_END,
    CMD_ROBOT_RECORDING_START,
    Command,
    CommandDispatcher,
    CommandResult,
    build_command_registry,
)
from motrix_edge.errors import ErrorCode
from motrix_edge.node import EdgeNode, NodeState
from motrix_edge.server import create_app

MANIFEST = {
    "name": "mobile",
    "components": {
        "base": {
            "kind": "base",
            "operations": [{"name": "navigate_to_pose", "task": True, "cancellable": True}],
            "observations": [{"name": "map_pose", "frame_id": "map"}],
        },
        "camera/head": {
            "kind": "camera",
            "operations": [],
            "observations": [{"name": "frame", "transport": "stream", "channels": ["color"]}],
        },
    },
    "compositions": [],
    "recording": False,
}


def test_discover_assembly_after_legacy_endpoint_returns_404(monkeypatch):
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

            def raise_for_status():
                if path == "/v1/discover":
                    raise httpx.HTTPStatusError("404", request=None, response=None)

            return SimpleNamespace(raise_for_status=raise_for_status, json=lambda: MANIFEST)

    monkeypatch.setattr("motrix_edge.adapter.httpx.Client", Client)
    adapter = discover_adapter()
    assert isinstance(adapter, AssemblyAdapter)
    assert calls == ["/v1/discover", "/v2/discover"]
    assert adapter.capabilities.action_spaces == []
    assert adapter.capabilities.observation_keys == ["base/map_pose", "camera/head/frame"]
    adapter.release()


def test_component_command_and_read_routes():
    def respond(request):
        if request.url.path == "/v2/commands":
            return httpx.Response(200, json={"task_id": "nav-1", "state": "accepted"})
        if request.url.path == "/v2/tasks" and request.method == "DELETE":
            return httpx.Response(200, json={"task_id": "nav-1", "state": "canceled"})
        if request.url.path == "/v2/tasks":
            return httpx.Response(200, json={"task_id": "nav-1", "state": "running"})
        if request.url.path == "/v2/observations":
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
    assert replies.pop().data["task_id"] == "nav-1"
    node._dispatch(
        Command(CMD_COMPONENT_CANCEL, params={"component": "base", "task_id": "nav-1"}, reply_to=replies.append)
    )
    assert replies.pop().data["state"] == "canceled"

    app = create_app({"identity": {"edge_id": "test", "edge_name": "test", "edge_version": "1"}}, node=node)
    with TestClient(app) as edge:
        assert edge.get("/v1/components").json() == MANIFEST
        assert (
            edge.get("/v1/components/observations", params={"component": "base", "name": "map_pose"}).json()["value"][
                "frame_id"
            ]
            == "map"
        )
        assert (
            edge.get("/v1/components/tasks", params={"component": "base", "task_id": "nav-1"}).json()["state"]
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


def test_robot_recording_commands_are_routed_by_node():
    calls = []
    adapter = SimpleNamespace(
        recording_start=lambda meta: calls.append(("start", meta)) or {"state": "accepted"},
        recording_end=lambda: calls.append(("end",)) or {"state": "finished"},
        recording_cancel=lambda: calls.append(("cancel",)) or {"state": "canceled"},
    )
    node = EdgeNode({}, command_source=lambda: None)
    node.initialize()
    node.adapter = adapter
    node.lifecycle.transition(NodeState.READY)
    replies = []
    names = build_command_registry().command_names
    assert {CMD_ROBOT_RECORDING_START, CMD_ROBOT_RECORDING_END, CMD_ROBOT_RECORDING_CANCEL} <= set(names)
    node._dispatch(Command(CMD_ROBOT_RECORDING_START, params={"meta": {"operator": "demo"}}, reply_to=replies.append))
    node._dispatch(Command(CMD_ROBOT_RECORDING_END, reply_to=replies.append))
    node._dispatch(Command(CMD_ROBOT_RECORDING_CANCEL, reply_to=replies.append))
    assert calls == [("start", {"operator": "demo"}), ("end",), ("cancel",)]
    assert [reply.data["state"] for reply in replies] == ["accepted", "finished", "canceled"]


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
    dispatcher.dispatch(CMD_ROBOT_RECORDING_END)
    dispatcher.dispatch("robot execute")
    assert bus.timeouts == [
        (CMD_COMPONENT_EXECUTE, 20.0),
        (CMD_ROBOT_RECORDING_END, 20.0),
        ("robot execute", 5.0),
    ]
