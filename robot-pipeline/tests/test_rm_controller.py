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

"""rm_controller 协议层单测：报文构造（纯函数）+ 通道/控制器行为（假 socket，全离线）。

不依赖真机、不占端口：TCP 用 ``monkeypatch`` 替换 ``socket.create_connection``，UDP 用
可注的假 socket；断言精确到报文字段（毫度 / v 缩放 / 量化行程）。
"""

import json
import socket as socket_mod
import threading
import time

import numpy as np
import pytest
from robot.controller.rm_controller import (
    GRIPPER_MAX,
    GRIPPER_MIN,
    ChassisChannel,
    RmArmChannel,
    RmController,
    RmUdpMonitor,
    build_arm_stop,
    build_get_arm_state,
    build_gripper_position,
    build_joy,
    build_movej,
    build_movej_canfd,
)

Q = [0.1, -0.2, 0.3, 0.4, -0.5, 0.6]
DEG = 180.0 / np.pi


def test_udp_restart_receives_new_samples():
    import json
    import socket
    import time

    monitor = RmUdpMonitor(port=0)
    try:
        for value in (1000, 2000):
            monitor.start()
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(json.dumps({"joint": [value] * 6}).encode(), monitor._sock.getsockname())
            deadline = time.monotonic() + 2
            while monitor.snapshot()["joint_rad"] is None and time.monotonic() < deadline:
                time.sleep(0.01)
            np.testing.assert_allclose(monitor.snapshot()["joint_rad"], np.full(6, value * np.pi / 180000))
            monitor.stop()
            assert not monitor.bound
    finally:
        monitor.stop()


@pytest.mark.parametrize("failure", ["peer_close", "heartbeat_timeout"])
def test_tcp_recovers_without_replaying_commands(failure):
    import json
    import socket
    import threading
    import time

    from robot.controller.rm_controller import RmArmChannel

    received = []
    finished = threading.Event()
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen()
        server.settimeout(5)

        def serve():
            try:
                for attempt in range(2):
                    conn, _ = server.accept()
                    with conn:
                        conn.settimeout(3)
                        received.append(json.loads(conn.recv(4096)))
                        if attempt:
                            conn.sendall(b'{"state":"arm_state"}\n')
                            finished.wait(2)
                        elif failure == "heartbeat_timeout":
                            # Stay connected but silent until the heartbeat drops this socket.
                            assert conn.recv(4096) == b""
            finally:
                finished.set()

        worker = threading.Thread(target=serve)
        worker.start()
        channel = RmArmChannel(*server.getsockname(), heartbeat_s=0.02)
        try:
            channel.connect()
            deadline = time.monotonic() + 4
            while channel._total == 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            assert channel._total > 0
            assert all(frame["command"] == "get_current_arm_state" for frame in received)
        finally:
            finished.set()
            channel.close()
            worker.join(6)


def test_tcp_send_failure_invalidates_socket_without_replay():
    from unittest.mock import Mock

    from robot.controller.rm_controller import RmArmChannel

    channel = RmArmChannel("127.0.0.1", 1)
    sock = Mock()
    sock.sendall.side_effect = OSError("lost")
    channel.sock = sock
    channel.healthy = True
    with pytest.raises(RuntimeError, match="send failed"):
        channel.send_json(build_movej_canfd(Q))
    assert channel.sock is None
    assert not channel.healthy
    sock.sendall.assert_called_once()
    sock.close.assert_called_once()


def _millideg(rad):
    return int(round(rad * DEG * 1000))


# ---------------------------------------------------------------- 报文构造（纯函数）


def test_movej_canfd_wire_format():
    frame = build_movej_canfd(Q, follow=False, expand=0.0)
    assert frame == {
        "command": "movej_canfd",
        "joint": [_millideg(v) for v in Q],
        "follow": False,
        "expand": 0,
    }
    with pytest.raises(ValueError):
        build_movej_canfd([0.0] * 5)


def test_movej_speed_scaling_and_clamp():
    frame = build_movej(Q, speed=0.2)
    assert frame["command"] == "movej"
    assert frame["joint"] == [_millideg(v) for v in Q]
    assert frame["v"] == 20  # 0~1 百分比 → byte 0~100
    assert frame["r"] == 0
    assert build_movej(Q, speed=5.0)["v"] == 100  # 钳上限
    assert build_movej(Q, speed=0.0)["v"] == 1  # 下限至少 1


def test_gripper_quantization():
    assert build_gripper_position(0.0)["position"] == GRIPPER_MIN
    assert build_gripper_position(1.0)["position"] == GRIPPER_MAX
    p = build_gripper_position(0.5)["position"]
    assert GRIPPER_MIN <= p <= GRIPPER_MAX and p == round(0.5 * 999) + GRIPPER_MIN
    assert build_gripper_position(2.0)["position"] == GRIPPER_MAX  # 越界钳位
    assert build_gripper_position(-1.0)["position"] == GRIPPER_MIN


def test_misc_builders():
    assert build_get_arm_state() == {"command": "get_current_arm_state"}
    assert build_arm_stop() == {"command": "set_arm_stop"}
    assert build_joy(0.3, -0.5) == "/api/joy_control?angular_velocity=0.3&linear_velocity=-0.5"


# ---------------------------------------------------------------- 假 socket


class FakeTcpSocket:
    """记录 sendall；recv 从测试预置的队列吐行，空则超时。"""

    def __init__(self, replies: list[bytes] | None = None):
        self.sent: list[bytes] = []
        self._replies = list(replies or [])
        self._lock = threading.Lock()
        self.fail_send = False

    def settimeout(self, _):
        pass

    def sendall(self, data: bytes):
        if self.fail_send:
            raise OSError("simulated send failure")
        with self._lock:
            self.sent.append(data)

    def recv(self, _):
        with self._lock:
            if self._replies:
                return self._replies.pop(0)
        raise socket_mod.timeout()

    def close(self):
        pass


def _feed_reply(fake: FakeTcpSocket, reply_obj: dict):
    with fake._lock:
        fake._replies.append((json.dumps(reply_obj) + "\r\n").encode())


# ---------------------------------------------------------------- RmArmChannel（假 TCP）


def _make_channel(replies=None, heartbeat_s=0.05):
    fake = FakeTcpSocket(replies)
    ch = RmArmChannel("127.0.0.1", 8080, name="t", heartbeat_s=heartbeat_s)
    ch._fake = fake
    return ch, fake


def test_channel_connect_heartbeat_and_state_callback(monkeypatch):
    seen = []
    ch, fake = _make_channel()
    ch.on_state = seen.append
    monkeypatch.setattr(socket_mod, "create_connection", lambda *a, **k: fake)
    ch.connect()
    try:
        # 等首次心跳发出后再喂应答：query 只搜发送之后新到的行（不吃旧应答）
        deadline = time.time() + 3
        while time.time() < deadline and not any(b"get_current_arm_state" in s for s in fake.sent):
            time.sleep(0.02)
        _feed_reply(fake, {"command": "get_current_arm_state", "arm_state": {"joint": [0] * 6}})
        deadline = time.time() + 5
        while time.time() < deadline and not seen:
            time.sleep(0.05)
        assert ch.healthy, ch.last_error
        assert seen, "心跳应答应触发 on_state 回调"
        assert seen[0].get("command") == "get_current_arm_state"
        assert any(b"get_current_arm_state" in s for s in fake.sent)
    finally:
        ch.close()


def test_channel_query_survives_full_deque(monkeypatch):
    """回归：replies 是有界队列，装满后 query 仍能等到新应答。

    旧实现用 `len(deque)` 当下标切 `[len():]`——队列满后长度恒为 maxlen、切片恒空，
    心跳在服务器跑满 ~64s 后必然全灭。
    """
    ch, fake = _make_channel()
    monkeypatch.setattr(socket_mod, "create_connection", lambda *a, **k: fake)
    ch.connect()
    try:
        # 先灌满 256 条旧应答（模拟服务器长跑）
        for i in range(300):
            _feed_reply(fake, {"i": i})
        deadline = time.time() + 10  # 放宽等待窗：读线程与全套件并发时的调度抖动不应影响本回归
        while time.time() < deadline and len(ch.replies) < 256:
            time.sleep(0.02)
        _feed_reply(fake, {"command": "movej", "state": True})
        rep = ch.query({"command": "movej"}, timeout=2.0)
        assert rep is not None, "队列满后 query 永远等不到新应答（回归）"
        assert rep.get("state") is True
    finally:
        ch.close()


def test_channel_query_returns_only_fresh_reply(monkeypatch):
    ch, fake = _make_channel()
    monkeypatch.setattr(socket_mod, "create_connection", lambda *a, **k: fake)
    ch.connect()
    try:
        _feed_reply(fake, {"command": "movej", "state": True})
        rep = ch.query({"command": "movej"}, timeout=2.0)
        assert rep == {"command": "movej", "state": True}
        # 第二次 query：不吃上一次的旧应答，等新应答
        rep2 = ch.query({"command": "movej"}, timeout=0.3)
        assert rep2 is None
    finally:
        ch.close()


def test_channel_send_failure_marks_unhealthy(monkeypatch):
    ch, fake = _make_channel()
    fake.fail_send = True
    monkeypatch.setattr(socket_mod, "create_connection", lambda *a, **k: fake)
    ch.connect()
    try:
        deadline = time.time() + 2
        while time.time() < deadline and ch.healthy:
            time.sleep(0.05)
        assert not ch.healthy
        with pytest.raises(RuntimeError):
            ch.send_json({"command": "movej_canfd"})
    finally:
        ch.close()


# ---------------------------------------------------------------- RmUdpMonitor（假 UDP）


class FakeUdpSocket:
    def __init__(self, frames: list[bytes]):
        self._frames = list(frames)

    def setsockopt(self, *a):
        pass

    def bind(self, _):
        pass

    def settimeout(self, _):
        pass

    def recvfrom(self, _):
        if self._frames:
            return self._frames.pop(0), ("127.0.0.1", 0)
        raise socket_mod.timeout()

    def close(self):
        pass


def _merged_frame(joint_millideg, err=(0,)):
    return json.dumps(
        {
            "err": list(err),
            "joint_status": {"joint_position": list(joint_millideg), "joint_en_flag": [1] * 6},
            "state": "JointState",
            "waypoint": {},
        }
    ).encode()


def test_udp_monitor_parses_merged_and_legacy_frames(monkeypatch):
    merged = _merged_frame([_millideg(v) for v in Q], err=[0])
    legacy = json.dumps({"state": "joint_degree", "joint": [_millideg(v) for v in Q], "arm_err": 0}).encode()
    frames = [merged] * 3 + [legacy] * 3
    fake = FakeUdpSocket(frames)
    real_socket = socket_mod.socket
    monkeypatch.setattr(
        socket_mod,
        "socket",
        lambda af, typ, *a, **k: fake if typ == socket_mod.SOCK_DGRAM else real_socket(af, typ, *a, **k),
    )
    mon = RmUdpMonitor(8089, name="t")
    mon.start()
    try:
        deadline = time.time() + 3
        while time.time() < deadline and mon.joint_rad is None:
            time.sleep(0.05)
        snap = mon.snapshot()
        assert snap["joint_rad"] is not None
        assert np.allclose(snap["joint_rad"], np.asarray(Q), atol=1e-4)  # 毫度 → rad（毫度量化 ≥1.7e-5）
        assert snap["err"] in ([0], 0, [])  # 最后处理的帧可能是老固件（arm_err=0 整数）
        assert mon.bound
    finally:
        mon.stop()


def test_udp_monitor_err_propagates(monkeypatch):
    fake = FakeUdpSocket([_merged_frame([_millideg(v) for v in Q], err=[1])])
    real_socket = socket_mod.socket
    monkeypatch.setattr(
        socket_mod,
        "socket",
        lambda af, typ, *a, **k: fake if typ == socket_mod.SOCK_DGRAM else real_socket(af, typ, *a, **k),
    )
    mon = RmUdpMonitor(8089, name="t")
    mon.start()
    try:
        deadline = time.time() + 3
        while time.time() < deadline and mon.err is None:
            time.sleep(0.05)
        assert mon.snapshot()["err"] == [1]
    finally:
        mon.stop()


# ---------------------------------------------------------------- ChassisChannel


def test_chassis_reconnect_on_send_failure(monkeypatch):
    calls = {"n": 0}
    good = FakeTcpSocket()

    def fake_connect(host_port, timeout):
        calls["n"] += 1
        if calls["n"] == 1:
            raise OSError("first connect fails")
        return good

    monkeypatch.setattr(socket_mod, "create_connection", fake_connect)
    ch = ChassisChannel("127.0.0.1", 31001, name="t")
    ch.connect()  # 第一次 connect 失败（_open 捕获，不抛）
    assert not ch.healthy
    assert ch.zero() is True  # send 内部重连一次后成功
    assert any(b"linear_velocity=0.0" in s for s in good.sent)


def test_chassis_send_reports_failure_when_reconnect_also_fails(monkeypatch):
    def always_fail(*a, **k):
        raise OSError("down")

    monkeypatch.setattr(socket_mod, "create_connection", always_fail)
    ch = ChassisChannel("127.0.0.1", 31001, name="t")
    ch.connect()
    assert ch.zero() is False


# ---------------------------------------------------------------- RmController 组装行为


class _FakeArm:
    """记录 send_json 的假臂通道；healthy 恒 True。"""

    def __init__(self):
        self.sent: list[dict] = []
        self.healthy = True
        self.last_error = None

    def send_json(self, obj):
        self.sent.append(obj)

    def query(self, obj, timeout=3.0, contains=None):
        return None


class _FakeUdp:
    def __init__(self, joint_rad=None, err=(0,), age=0.01, bound=True):
        self._snap = dict(joint_rad=joint_rad, err=err, age=age, rate=200.0)
        self.bound = bound

    def snapshot(self):
        return dict(self._snap)


class _FakeChassis:
    def __init__(self):
        self.calls: list[tuple] = []

    def zero(self):
        self.calls.append(("zero",))
        return True

    def joy(self, a, l):
        self.calls.append(("joy", a, l))
        return True


def _make_controller(joint_rad=Q):
    ctl = RmController(name="t")
    ctl.arm = _FakeArm()
    ctl.udp = _FakeUdp(joint_rad=np.asarray(joint_rad))
    ctl.chassis = _FakeChassis()
    ctl.connected = True
    ctl._gripper_pos = GRIPPER_MIN
    return ctl


def test_controller_set_joint_sends_canfd_frame():
    ctl = _make_controller()
    ctl.set_joint(np.asarray(Q))
    (frame,) = ctl.arm.sent
    assert frame == build_movej_canfd(Q)


def test_controller_gripper_sends_only_on_change():
    ctl = _make_controller()
    ctl.set_gripper(0.0)  # 与初值相同（全闭）→ 不发
    assert ctl.arm.sent == []
    ctl.set_gripper(1.0)
    assert ctl.arm.sent[-1] == {"command": "set_gripper_position", "position": GRIPPER_MAX}
    ctl.set_gripper(1.0)  # 量化值不变 → 不发
    assert len(ctl.arm.sent) == 1
    assert ctl.get_gripper() == pytest.approx(1.0)


def test_controller_healthy_gates():
    ctl = _make_controller()
    ok, reason = ctl.healthy()
    assert ok and reason == ""
    ctl.udp = _FakeUdp(joint_rad=np.asarray(Q), err=[2])  # err 非零
    ok, reason = ctl.healthy()
    assert not ok and "err" in reason
    ctl.udp = _FakeUdp(age=1.0)  # 断流
    ok, reason = ctl.healthy()
    assert not ok and "stale" in reason
    ctl.arm.healthy = False  # 臂通道断
    ok, reason = ctl.healthy()
    assert not ok and "channel down" in reason


def test_controller_emergency_stop_and_chassis():
    ctl = _make_controller()
    ctl.emergency_stop()
    assert ctl.arm.sent[-1] == {"command": "set_arm_stop"}
    ctl.chassis_zero()
    ctl.chassis_joy(0.3, 0.1)
    assert ctl.chassis.calls == [("zero",), ("joy", 0.3, 0.1)]
