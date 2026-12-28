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

"""睿尔曼 RM65-BI 臂协议层（**直连**，不经 rm_driver）：臂 TCP JSON + UDP 实时上报。

两层通道，各自独立、互不阻塞：

- ``RmArmChannel``：臂 TCP 长连接（JSON 报文 + ``\\r\\n``）。读线程只收不发（透传类指令
  **无应答**，规划/查询类有应答）；周期心跳查询兼作连接健康探测，失败指数退避重连。
- ``RmUdpMonitor``：旁听 8089 的 200Hz 实时上报（**只收不发**；该推送目标在控制器侧持久化，
  上电即推）。两代帧型兼容：老固件顶层 ``joint``；新固件（6b0171）合并帧
  ``joint_status.joint_position``（毫度）。
``RmController`` 组装臂通道并对齐 ``ArmController`` 接口：

- ``set_joint`` = 逐帧 ``movej_canfd`` 透传（毫度 / 低跟随 / ``expand`` 恒 0；发后不管）；
- ``movej`` = 独立的规划接口；机型常规控制与复位不使用该接口；
- ``set_gripper`` = EG2 位置模式（0~1 → 1~1000 量化，**变化才发**，无反馈读取）；
- ``emergency_stop`` = ``set_arm_stop``（**会触发急停闩**，仅显式急停路径使用）。

单写者纪律在 robot 层维持：rm 栈（rm_driver）与本机不得同时发运动指令（见设计文档）。
"""

from __future__ import annotations

import json
import os
import socket
import threading
import time
from collections import deque
from typing import Callable

import numpy as np

DEG_PER_RAD = 180.0 / np.pi

# 线上逐帧追踪（MOTRIX_RM_TRACE=1 启用）：TX/RX 每行一条带毫秒时间戳，用于卡死类
# 问题的现场取证；默认关闭，不影响正常路径。
_RM_TRACE = os.environ.get("MOTRIX_RM_TRACE") == "1"


def _trace(direction: str, line: str) -> None:
    if _RM_TRACE:
        now = time.time()
        print(
            f"[TRACE][{direction}][{time.strftime('%H:%M:%S', time.localtime(now))}"
            f".{int(now * 1000) % 1000:03d}] {line[:400]}",
            flush=True,
        )


UDP_STALE_S = 0.5  # 实时上报断流判定（秒）
GRIPPER_MIN, GRIPPER_MAX = 1, 1000  # EG2 位置模式行程
GRIPPER_MAX_SPEED_PCT = 100  # movej 的 v（百分比，0~100）


# ---------------------------------------------------------------- 报文构造（纯函数，无状态）


def build_movej_canfd(joint_rad, follow: bool = False, expand: float = 0.0) -> dict:
    """角度透传帧：关节毫度 + 跟随位 + expand（本机夹爪不经七轴，恒 0）。"""
    joint = np.asarray(joint_rad, dtype=np.float64).reshape(-1)
    if joint.shape[0] != 6:
        raise ValueError(f"movej_canfd expects 6 joints, got {joint.shape[0]}")
    return {
        "command": "movej_canfd",
        "joint": [int(round(float(v) * DEG_PER_RAD * 1000)) for v in joint],
        "follow": bool(follow),
        "expand": int(round(float(expand) * 1000)),
    }


def build_movej(joint_rad, speed: float = 0.2, blend: float = 0.0) -> dict:
    """规划指令（reset 用）：关节毫度 + 百分比速度 ``v`` + 交融半径百分比 ``r``。"""
    joint = np.asarray(joint_rad, dtype=np.float64).reshape(-1)
    if joint.shape[0] != 6:
        raise ValueError(f"movej expects 6 joints, got {joint.shape[0]}")
    v = max(1, min(GRIPPER_MAX_SPEED_PCT, int(round(float(speed) * 100))))
    return {
        "command": "movej",
        "joint": [int(round(float(v_) * DEG_PER_RAD * 1000)) for v_ in joint],
        "v": v,
        "r": int(round(float(blend) * 1000)),
    }


def build_get_arm_state() -> dict:
    return {"command": "get_current_arm_state"}


def build_arm_stop() -> dict:
    return {"command": "set_arm_stop"}


def build_gripper_position(value_01: float) -> dict:
    """夹爪行程 0~1 → 1~1000 量化（0 → 1，1 → 1000）。"""
    v = min(1.0, max(0.0, float(value_01)))
    return {"command": "set_gripper_position", "position": int(round(v * 999)) + GRIPPER_MIN}


# ---------------------------------------------------------------- 臂 TCP 通道


class RmArmChannel:
    """臂 TCP JSON 长连接：发送加锁、读线程收应答、心跳兼健康探测、失败退避重连。"""

    def __init__(
        self, host: str, port: int, name: str = "rm_arm", heartbeat_s: float = 2.0, on_state: Callable | None = None
    ):
        self.name = name
        self.host = host
        self.port = int(port)
        self.heartbeat_s = heartbeat_s
        self.on_state = on_state  # 心跳拿到 arm_state 应答时的回调（robot 层取状态用）
        self.lock = threading.Lock()
        self.sock: socket.socket | None = None
        self.healthy = False
        self.last_error: str | None = None
        self.replies: deque[str] = deque(maxlen=256)
        self._total = 0  # 累计收到的应答行数（单调递增；query 用它切「新到」窗口，
        # 不能用 deque 当前长度当下标——队列装满后长度恒为 maxlen，[len:] 恒为空）
        self._alarms: deque[str] = deque(maxlen=8)  # state:false 应答（控制器拒绝）
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []

    # -- 生命周期 -----------------------------------------------------------
    def connect(self) -> None:
        self.close()
        self._stop.clear()
        self._open()
        self._threads = [
            threading.Thread(target=self._heartbeat_loop, name=f"{self.name}-heartbeat", daemon=True),
            threading.Thread(target=self._read_loop, name=f"{self.name}-reader", daemon=True),
        ]
        for thread in self._threads:
            thread.start()

    def _open(self) -> None:
        try:
            sock = socket.create_connection((self.host, self.port), timeout=3)
            sock.settimeout(1.0)
            with self.lock:
                if self._stop.is_set():
                    sock.close()
                    return
                self.sock = sock
                self.healthy = True
                self.last_error = None
        except OSError as exc:
            self.healthy = False
            self.last_error = f"connect {self.host}:{self.port}: {exc}"

    def close(self) -> None:
        self._stop.set()
        self._drop_socket(self.sock)
        for thread in self._threads:
            thread.join(timeout=4)
        if any(thread.is_alive() for thread in self._threads):
            raise RuntimeError(f"{self.name}: communication threads did not stop")
        self._threads.clear()

    def _drop_socket(self, expected) -> None:
        """Invalidate only the failed connection, never a newer replacement."""
        with self.lock:
            if self.sock is not expected:
                return
            sock, self.sock = self.sock, None
            self.healthy = False
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    # -- 读写 ---------------------------------------------------------------
    def send_json(self, obj: dict) -> None:
        """发送一条 JSON 报文；连接不可用直接抛错（robot 层决定降级/停流）。"""
        sock = self.sock
        if sock is None or not self.healthy:
            raise RuntimeError(f"{self.name}: channel down ({self.last_error})")
        data = json.dumps(obj) + "\r\n"
        try:
            with self.lock:
                sock.sendall(data.encode("utf-8"))
            _trace("TX", data.strip())
        except OSError as exc:
            self._drop_socket(sock)
            self.last_error = f"send: {exc}"
            raise RuntimeError(f"{self.name}: send failed ({exc})") from exc

    def query(self, obj: dict, timeout: float = 3.0, contains: str | None = None) -> dict | None:
        """发送并等**新到**的应答；超时返回 None。

        ``contains``：应答行的匹配子串。**本固件的应答不回显 ``command`` 键**（新版协议用
        ``"state":"<应答类型>"`` 形状），所以不能默认拿指令名匹配——状态查询传
        ``contains="arm_state"``；不传则匹配任意新到行（只要「控制器应答了」即可）。
        """
        marker = contains
        before = self._total
        self.send_json(obj)
        deadline = time.time() + timeout
        while time.time() < deadline and not self._stop.is_set() and self.sock is not None:
            fresh_n = self._total - before
            if fresh_n > 0:
                for line in list(self.replies)[-fresh_n:]:
                    if marker is None or marker in line:
                        try:
                            return json.loads(line)
                        except ValueError:
                            continue
            time.sleep(0.05)
        return None

    def alarms(self) -> list[str]:
        return list(self._alarms)

    # -- 内部线程 -----------------------------------------------------------
    def _read_loop(self) -> None:
        buf = b""
        previous_sock = None
        while not self._stop.is_set():
            sock = self.sock
            if sock is not previous_sock:
                buf = b""
                previous_sock = sock
            if sock is None:
                time.sleep(0.1)
                continue
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                if not self._stop.is_set() and self.sock is sock:
                    self.last_error = "recv failed (connection lost)"
                self._drop_socket(sock)
                buf = b""
                continue
            if not chunk:
                if not self._stop.is_set() and self.sock is sock:
                    self.last_error = "connection closed by peer"
                self._drop_socket(sock)
                buf = b""
                continue
            if self.sock is not sock:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.strip().decode("utf-8", "replace")
                if not line:
                    continue
                self.replies.append(line)
                self._total += 1
                _trace("RX", line[:400])
                if '"state":false' in line or '"state": false' in line:
                    self._alarms.append(line)

    def _heartbeat_loop(self) -> None:
        backoff = 1.0
        while not self._stop.wait(self.heartbeat_s):
            try:
                state = self.query(build_get_arm_state(), timeout=2.0, contains="arm_state")
            except RuntimeError:
                state = None
            if state is not None:
                self.healthy = True
                self.last_error = None
                backoff = 1.0
                if self.on_state is not None:
                    try:
                        self.on_state(state)
                    except Exception:  # noqa: BLE001 回调异常不拖垮心跳
                        pass
            else:
                self.healthy = False
                self.last_error = self.last_error or "heartbeat timeout"
                self._drop_socket(self.sock)
                if self._stop.wait(backoff):
                    return
                backoff = min(8.0, backoff * 2)
                if self.sock is None:
                    self._open()


# ---------------------------------------------------------------- UDP 实时上报


class RmUdpMonitor:
    """旁听 200Hz 实时上报（只收不发）。两代帧型兼容；缺流/断流由 ``snapshot().age`` 体现。"""

    def __init__(self, port: int = 8089, name: str = "rm_udp"):
        self.name = name
        self.port = int(port)
        self.lock = threading.Lock()
        self.joint_rad: np.ndarray | None = None
        self.err: list | int | None = None
        self.stamp: float = 0.0
        self.rate: float = 0.0
        self.bound = False
        self._window: deque[float] = deque(maxlen=256)
        self._stop = threading.Event()
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self.stop()
        self._stop.clear()
        with self.lock:
            self.joint_rad = None
            self.err = None
            self.stamp = 0.0
            self.rate = 0.0
            self._window.clear()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(("0.0.0.0", self.port))
            sock.settimeout(0.1)
        except OSError as exc:
            sock.close()
            # 8089 被占（如 rm_driver 同跑）= 违反单写者纪律 → 启动期响亮失败，
            # 不做静默降级（无实时上报的"上线"是假 ready）
            raise RuntimeError(f"{self.name}: udp bind {self.port} failed: {exc}（rm 栈在跑则先关）") from exc
        self.bound = True
        self._sock = sock
        self._thread = threading.Thread(target=self._loop, args=(sock,), name=f"{self.name}-rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._sock is not None:
            self._sock.close()
        if self._thread is not None:
            self._thread.join(timeout=2)
            if self._thread.is_alive():
                raise RuntimeError(f"{self.name}: UDP reader did not stop")
        self._sock = None
        self._thread = None
        self.bound = False

    def _loop(self, sock) -> None:
        while not self._stop.is_set():
            try:
                data, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                frame = json.loads(data.decode("utf-8", "replace"))
            except ValueError:
                continue
            joint = self._extract_joint(frame)
            if joint is None:
                continue
            now = time.time()
            with self.lock:
                # 毫度 → rad：millideg/1000=deg，deg·π/180=rad
                self.joint_rad = np.asarray([v * np.pi / 180000.0 for v in joint], dtype=np.float64)
                self.err = frame.get("err", frame.get("arm_err"))
                self.stamp = now
                self._window.append(now)
                while self._window and self._window[0] < now - 1.0:
                    self._window.popleft()
                self.rate = len(self._window)

    @staticmethod
    def _extract_joint(frame: dict) -> list | None:
        """取关节角（毫度 list）；老固件顶层 ``joint``，新固件合并帧 ``joint_status.joint_position``。"""
        joint = frame.get("joint")
        if joint is None:
            status = frame.get("joint_status")
            if isinstance(status, dict):
                joint = status.get("joint_position")
        if isinstance(joint, list) and len(joint) == 6:
            return joint
        return None

    def snapshot(self) -> dict:
        with self.lock:
            age = time.time() - self.stamp if self.stamp else None
            return dict(joint_rad=self.joint_rad, err=self.err, age=age, rate=self.rate, timestamp=self.stamp)


# ---------------------------------------------------------------- 控制器
