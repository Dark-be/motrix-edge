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

"""A robot directly owns named controllers and sensors."""

import threading

import pytest
from robot.base_robot import BaseRobot
from robot.controller.controller import Controller
from robot.sensor.sensor import Sensor


class Base(Controller):
    KIND = "base"
    OPERATIONS = ("navigate_to_pose", "stop")
    OBSERVATIONS = ("map_pose", "navigation_status")

    def __init__(self):
        self.events = []

    def connect(self):
        self.events.append("connect")

    def disconnect(self):
        self.events.append("disconnect")

    def stop(self):
        self.events.append("stop")

    def execute(self, operation, target):
        self.events.append((operation, target))
        return {"state": "accepted"}

    def read(self, observation):
        return {"frame_id": "map", "state": "running"}


class Camera(Sensor):
    OBSERVATIONS = ("image",)

    def connect(self):
        pass

    def disconnect(self):
        pass

    def read(self, observation):
        return b"frame"


def test_pure_base_routes_without_arm_fields():
    base = Base()
    robot = BaseRobot("mobile", controllers={"base": base}, sensors={"camera/head": Camera()})
    assert set(robot.manifest()["components"]) == {"base", "camera/head"}
    assert "qpos" not in str(robot.manifest())
    robot.connect()
    assert robot.execute("base", "navigate_to_pose", {"x": 1}) == {"state": "accepted"}
    assert robot.observe("base", "map_pose")["frame_id"] == "map"
    assert robot.observe("camera/head", "image") == b"frame"
    with pytest.raises(ValueError, match="unsupported operation"):
        robot.execute("base", "joint_target", [])
    robot.disconnect()
    assert base.events[-2:] == ["stop", "disconnect"]


def test_batch_preflights_and_reports_partial_submission():
    class Busy(Base):
        def execute(self, operation, target):
            if target == 2:
                raise RuntimeError("busy")
            return super().execute(operation, target)

    base = Busy()
    robot = BaseRobot("mobile", controllers={"base": base})
    robot.connect()

    def command(value):
        return {"component": "base", "operation": "navigate_to_pose", "target": value}

    with pytest.raises(ValueError, match="unsupported operation"):
        robot.execute_many([command(1), {"component": "base", "operation": "missing", "target": None}])
    assert base.events == ["connect"]
    result = robot.execute_many([command(1), command(2)])
    assert result["state"] == "partial"
    assert result["failed"]["index"] == 1
    robot.disconnect()


def test_slow_navigation_does_not_block_arm_tick():
    entered, release, ticked = threading.Event(), threading.Event(), threading.Event()

    class SlowBase(Base):
        def execute(self, operation, target):
            entered.set()
            assert release.wait(2)
            return super().execute(operation, target)

    class Arm(Base):
        REQUIRES_TICK = True

        def tick(self, dt):
            ticked.set()

    robot = BaseRobot("mobile_arm", controllers={"base": SlowBase(), "arm": Arm()})
    robot.connect()
    request = threading.Thread(target=lambda: robot.execute("base", "navigate_to_pose", {}))
    request.start()
    assert entered.wait(1)
    robot.tick(0.01)
    assert ticked.wait(0.5)
    release.set()
    request.join(timeout=2)
    robot.disconnect()
