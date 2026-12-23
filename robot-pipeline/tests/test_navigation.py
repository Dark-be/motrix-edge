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

"""Navigation ownership and ambiguous vendor replies, without hardware."""

import json
from urllib.parse import parse_qs, urlsplit

import pytest
from robot.base_robot import BaseRobot
from robot.controller.water.navigation import WaterApi, WaterNavigation, WaterProtocolError
from robot.controller.water_base_controller import WaterBaseController


class FakeWater:
    def __init__(self):
        self.move_status = "idle"
        self.cancel_fails = False
        self.move_reply_lost = False
        self.calls = []

    def request(self, path, **params):
        self.calls.append((path, params))
        if path == "/api/map/get_current_map":
            return {
                "results": {
                    "map_name": "shelf",
                    "floor": "1",
                    "info": {"resolution": 0.05, "width": 100, "height": 100, "origin_x": -1, "origin_y": -1},
                }
            }
        if path == "/api/robot_status":
            return {
                "results": {
                    "current_pose": {"x": 0, "y": 0, "theta": 0},
                    "current_floor": 1,
                    "move_status": self.move_status,
                    "estop_state": False,
                }
            }
        if path == "/api/move":
            self.move_status = "running"
            if self.move_reply_lost:
                raise WaterProtocolError("lost")
            return {}
        if path == "/api/move/cancel":
            if self.cancel_fails:
                raise WaterProtocolError("lost")
            self.move_status = "canceled"
            return {}
        raise AssertionError(path)


GOAL = {"map_id": "shelf", "floor": 1, "x": 1.0, "y": 0.0, "yaw": 0.0, "timeout_s": 5.0}


def test_map_pose_observation_has_provenance_and_no_odom_claim():
    state = WaterNavigation(FakeWater()).state()
    assert state["frame_id"] == "map"
    assert state["pose"] == {"x": 0, "y": 0, "theta": 0}
    assert state["valid"] is True
    assert state["pose_source"] == "water/current_pose"
    assert state["source_timestamp_ns"] is None
    assert isinstance(state["received_at_ns"], int)
    assert "odom" not in state


def test_water_api_ignores_unrelated_packets(monkeypatch):
    class Socket:
        chunks = []

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return None

        def settimeout(self, _):
            pass

        def sendall(self, payload):
            request_id = parse_qs(urlsplit(payload.decode()).query)["uuid"][0]
            wrong = {"type": "response", "command": "/api/map/list", "uuid": "other", "status": "OK"}
            right = {
                "type": "response",
                "command": "/api/map/list",
                "uuid": request_id,
                "status": "OK",
                "results": {"shelf": [1]},
            }
            wire = (json.dumps(wrong) + json.dumps(right)).encode()
            self.chunks = [wire[:13], wire[13:]]

        def recv(self, _):
            return self.chunks.pop(0) if self.chunks else b""

    monkeypatch.setattr(
        "robot.controller.water.navigation.socket.create_connection", lambda *_args, **_kwargs: Socket()
    )
    assert WaterApi("fake", 31001).request("/api/map/list")["results"] == {"shelf": [1]}


def test_water_api_preserves_move_location_commas(monkeypatch):
    payloads = []

    class Socket:
        def __init__(self):
            self.chunks = []

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return None

        def settimeout(self, _):
            pass

        def sendall(self, payload):
            text = payload.decode()
            payloads.append(text)
            request_id = parse_qs(urlsplit(text).query)["uuid"][0]
            response = {"type": "response", "command": "/api/move", "uuid": request_id, "status": "OK"}
            self.chunks = [json.dumps(response).encode()]

        def recv(self, _):
            return self.chunks.pop(0) if self.chunks else b""

    monkeypatch.setattr(
        "robot.controller.water.navigation.socket.create_connection", lambda *_args, **_kwargs: Socket()
    )
    WaterApi("fake", 31001).request("/api/move", location="4.520227,0.626882,-0.707601")
    assert len(payloads) == 1
    assert "location=4.520227,0.626882,-0.707601" in payloads[0]
    assert "%2C" not in payloads[0]


def test_navigation_has_single_active_goal_until_confirmed_cancel():
    api = FakeWater()
    navigation = WaterNavigation(api)
    assert navigation.start(**GOAL) == {"state": "accepted"}
    assert navigation.status()["state"] == "running"
    with pytest.raises(RuntimeError, match="already active"):
        navigation.start(**GOAL)
    api.cancel_fails = True
    assert navigation.cancel()["state"] == "unconfirmed"
    assert navigation.active()
    api.cancel_fails = False
    assert navigation.cancel()["state"] == "canceled"
    assert not navigation.active()


def test_lost_move_reply_keeps_ownership_if_cancel_unconfirmed():
    api = FakeWater()
    api.move_reply_lost = True
    api.cancel_fails = True
    navigation = WaterNavigation(api)
    with pytest.raises(WaterProtocolError):
        navigation.start(**GOAL)
    assert navigation.active()
    assert navigation.status()["state"] == "unconfirmed"
    api.cancel_fails = False
    assert navigation.cancel()["state"] == "canceled"


def test_navigation_refuses_wrong_floor_and_vendor_busy():
    api = FakeWater()
    navigation = WaterNavigation(api)
    with pytest.raises(ValueError, match="map and floor"):
        navigation.start(**{**GOAL, "floor": 2})
    api.move_status = "running"
    with pytest.raises(ValueError, match="busy"):
        navigation.start(**GOAL)
    assert not any(path == "/api/move" for path, _ in api.calls)


def test_navigation_rejects_goal_outside_loaded_map():
    navigation = WaterNavigation(FakeWater())
    with pytest.raises(ValueError, match="outside current map"):
        navigation.start(**{**GOAL, "x": 100.0})


def test_water_base_is_a_peer_component_without_arm_vector():
    navigation = WaterNavigation(FakeWater())
    robot = BaseRobot("mobile")
    robot.controllers.__setitem__(
        "base",
        WaterBaseController("base", {"driver": "water", "host": "192.0.2.1", "port": 31001}, navigation=navigation),
    )
    assert set(robot.manifest()["components"]) == {"base"}
    assert [operation["name"] for operation in robot.manifest()["components"]["base"]["operations"]] == [
        "navigate_to_pose",
        "move_delta",
        "stop",
    ]
    robot.connect()
    assert navigation.api.calls[0][0] == "/api/robot_status"
    assert robot.observe("base", "map_pose")["frame_id"] == "map"
    assert robot.execute("base", "navigate_to_pose", GOAL) == {"state": "accepted"}
    assert robot.observe("base", "navigation_status")["state"] == "running"
    assert robot.execute("base", "stop", None) == {"state": "accepted"}
    assert robot.observe("base", "navigation_status")["state"] == "canceled"
    assert robot.observe("base", "move_delta_status") == {"state": "idle"}
    robot.disconnect()


def test_unreachable_base_cannot_make_assembly_ready():
    class Offline(FakeWater):
        def request(self, path, **params):
            raise OSError("chassis offline")

    robot = BaseRobot("mobile")
    robot.controllers.__setitem__(
        "base", WaterBaseController("base", {"host": "192.0.2.1", "port": 31001}, navigation=WaterNavigation(Offline()))
    )
    with pytest.raises(OSError, match="offline"):
        robot.connect()
    assert not robot.ready
