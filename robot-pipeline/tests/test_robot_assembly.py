"""Device-neutral assembly contract, including a robot without any arm state."""

import threading

import pytest
from robot.assembly import Component, Observation, Operation, RobotAssembly


class Base(Component):
    KIND = "base"
    OPERATIONS = (Operation("navigate_to_pose"), Operation("stop"))
    OBSERVATIONS = (Observation("map_pose", frame_id="map"), Observation("navigation_status"))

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
        if observation == "navigation_status":
            return {"state": "running"}
        return {"frame_id": "map", "pose": {"x": 1.0, "y": 2.0, "yaw": 0.0}}


class Camera(Component):
    KIND = "camera"
    OBSERVATIONS = (Observation("image"),)

    def read(self, observation):
        return b"frame"


def test_pure_base_has_no_arm_requirements():
    robot = RobotAssembly("mobile")
    base = Base()
    robot.add_controller("base", base)
    robot.add_sensor("camera/head", Camera())
    manifest = robot.manifest()
    assert list(manifest["components"]) == ["base", "camera/head"]
    assert manifest["components"]["base"]["operations"] == [
        {"name": "navigate_to_pose"},
        {"name": "stop"},
    ]
    assert "qpos" not in str(manifest)

    robot.connect()
    goal = {"map_id": "warehouse", "x": 1.0, "y": 2.0, "yaw": 0.0}
    assert robot.execute("base", "navigate_to_pose", goal)["state"] == "accepted"
    assert robot.observe("base", "map_pose")["pose"]["x"] == 1.0
    assert robot.observe("camera/head", "image") == b"frame"
    assert robot.observe("base", "navigation_status")["state"] == "running"
    assert robot.execute("base", "stop", None)["state"] == "accepted"
    robot.disconnect()
    assert base.events[-2:] == ["stop", "disconnect"]


def test_unsupported_operation_is_rejected_before_dispatch():
    robot = RobotAssembly("mobile")
    robot.add_controller("base", Base())
    robot.connect()
    with pytest.raises(ValueError, match="does not support"):
        robot.execute("base", "joint_target", [])
    with pytest.raises(ValueError, match="does not provide"):
        robot.observe("base", "joint")
    robot.disconnect()


def test_batch_preflights_routes_and_reports_partial_submission():
    class LimitedBase(Base):
        OPERATIONS = (Operation("navigate_to_pose"),)

        def execute(self, operation, target):
            if target == 2:
                raise RuntimeError("device busy")
            return super().execute(operation, target)

    robot = RobotAssembly("mobile")
    base = LimitedBase()
    robot.add_controller("base", base)
    robot.connect()

    def command(value):
        return {"component": "base", "operation": "navigate_to_pose", "target": value}

    with pytest.raises(ValueError, match="unsupported operation"):
        robot.execute_many([command(1), {"component": "base", "operation": "missing", "target": None}])
    assert base.events == ["connect"]
    result = robot.execute_many([command(1), command(2), command(3)])
    assert result["state"] == "partial"
    assert result["results"] == [
        {"index": 0, "component": "base", "operation": "navigate_to_pose", "result": {"state": "accepted"}}
    ]
    assert result["failed"]["index"] == 1
    assert base.events == ["connect", ("navigate_to_pose", 1)]
    robot.disconnect()


def test_slow_base_request_does_not_block_arm_tick():
    entered = threading.Event()
    release = threading.Event()

    class SlowBase(Base):
        def execute(self, operation, target):
            entered.set()
            assert release.wait(2)
            return super().execute(operation, target)

    class Arm(Component):
        REQUIRES_TICK = True

        def __init__(self):
            self.ticked = threading.Event()

        def tick(self, dt):
            self.ticked.set()

    robot = RobotAssembly("mobile_arm")
    robot.add_controller("base", SlowBase())
    arm = Arm()
    robot.add_controller("arm", arm)
    robot.connect()
    request = threading.Thread(target=lambda: robot.execute("base", "navigate_to_pose", {}))
    request.start()
    control = threading.Thread(target=lambda: robot.tick(0.01))
    try:
        assert entered.wait(1)
        control.start()
        assert arm.ticked.wait(0.5)
    finally:
        release.set()
        request.join(timeout=2)
        control.join(timeout=2)
        robot.disconnect()


def test_duplicate_names_and_sensor_writes_are_rejected():
    robot = RobotAssembly("mobile")
    robot.add_controller("base", Base())
    with pytest.raises(ValueError, match="duplicate"):
        robot.add_controller("base", Base())
    with pytest.raises(ValueError, match="cannot advertise"):
        robot.add_sensor("moving_camera", Base())


def test_connection_failure_rolls_back_previous_components():
    class Broken(Camera):
        def __init__(self):
            self.cleaned = False

        def connect(self):
            raise RuntimeError("camera failed")

        def disconnect(self):
            self.cleaned = True

    base = Base()
    broken = Broken()
    robot = RobotAssembly("mobile")
    robot.add_controller("base", base)
    robot.add_sensor("camera/head", broken)
    with pytest.raises(RuntimeError, match="camera failed"):
        robot.connect()
    assert not robot.ready
    assert base.events == ["connect", "disconnect"]
    assert broken.cleaned


def test_disconnect_releases_all_components_after_one_failure():
    class Broken(Base):
        def disconnect(self):
            self.events.append("disconnect")
            raise RuntimeError("disconnect failed")

    left, right = Broken(), Base()
    robot = RobotAssembly("mobile")
    robot.add_controller("base/left", left)
    robot.add_controller("base/right", right)
    robot.connect()
    with pytest.raises(RuntimeError, match="disconnect failed"):
        robot.disconnect()
    assert left.events[-1] == "disconnect"
    assert right.events[-1] == "disconnect"
    assert not robot.ready


def test_advertised_operations_require_an_implementation():
    class Unimplemented(Component):
        OPERATIONS = (Operation("navigate_to_pose"),)

    robot = RobotAssembly("mobile")
    with pytest.raises(TypeError, match="without an execute implementation"):
        robot.add_controller("base", Unimplemented())
