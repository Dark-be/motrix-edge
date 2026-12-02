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

"""睿尔曼 RM65-BI 协议层（**直连**，不经 rm_driver）：臂 TCP JSON + UDP 实时上报 + 底盘旁路。

三层通道，各自独立、互不阻塞：

- ``RmArmChannel``：臂 TCP 长连接（JSON 报文 + ``\\r\\n``）。读线程只收不发（透传类指令
  **无应答**，规划/查询类有应答）；周期心跳查询兼作连接健康探测，失败指数退避重连。
- ``RmUdpMonitor``：旁听 8089 的 200Hz 实时上报（**只收不发**；该推送目标在控制器侧持久化，
  上电即推）。两代帧型兼容：老固件顶层 ``joint``；新固件（6b0171）合并帧
  ``joint_status.joint_position``（毫度）。
- ``ChassisChannel``：底盘 WATER API 裸字符串旁路（``/api/joy_control`` + 零速）。

``RmController`` 组装三层并对齐 ``ArmController`` 接口：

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
from utils.data_handler import debug_print

from .arm_controller import ArmController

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


def build_joy(angular: float, linear: float) -> str:
    """底盘速度指令（WATER API 裸字符串；范围由底盘侧强制）。"""
    return f"/api/joy_control?angular_velocity={angular}&linear_velocity={linear}"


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
            return dict(joint_rad=self.joint_rad, err=self.err, age=age, rate=self.rate)


# ---------------------------------------------------------------- 底盘旁路


class ChassisChannel:
    """底盘 WATER API 裸字符串旁路：零速兜底 + 点动；sendall 失败重连一次再判降级。"""

    def __init__(self, host: str, port: int, name: str = "rm_chassis"):
        self.name = name
        self.host = host
        self.port = int(port)
        self.lock = threading.Lock()
        self.sock: socket.socket | None = None
        self.healthy = False
        self.last_error: str | None = None

    def connect(self) -> None:
        self._open()

    def _open(self) -> None:
        try:
            sock = socket.create_connection((self.host, self.port), timeout=3)
            sock.settimeout(2.0)
            self.sock = sock
            self.healthy = True
            self.last_error = None
        except OSError as exc:
            self.sock = None
            self.healthy = False
            self.last_error = f"connect {self.host}:{self.port}: {exc}"
            print(f"[{self.name}] {self.last_error}")

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.healthy = False

    def send(self, line: str) -> bool:
        """发一条裸字符串；失败重连一次再试。返回是否送达（底盘旁路允许失败不抛错）。"""
        payload = (line + "\n").encode("utf-8")
        for attempt in range(2):
            sock = self.sock
            if sock is None or not self.healthy:
                self._open()
                sock = self.sock
                if sock is None:
                    return False
            try:
                with self.lock:
                    sock.sendall(payload)
                return True
            except OSError as exc:
                self.healthy = False
                self.last_error = f"send: {exc}"
                self.close()
        return False

    def zero(self) -> bool:
        return self.send(build_joy(0.0, 0.0))

    def joy_once(self, angular: float, linear: float) -> bool:
        """Bounded send without reconnect/replay; used by the mobile watchdog."""
        with self.lock:
            if self.sock is None or not self.healthy:
                return False
            try:
                self.sock.settimeout(0.1)
                self.sock.sendall((build_joy(angular, linear) + "\n").encode("utf-8"))
                return True
            except OSError as exc:
                self.last_error = f"send: {exc}"
                self.close()
                return False

    def joy(self, angular: float, linear: float) -> bool:
        return self.send(build_joy(angular, linear))


# ---------------------------------------------------------------- 控制器


class RmController(ArmController):
    """睿尔曼 RM65-BI 控制器（直连）。关节唯一通路 = ``set_joint`` 逐帧透传；
    ``movej`` 只给 reset 的「先规划到首点」；夹爪量化直跟无反馈。"""

    def __init__(
        self,
        name: str = "rm_controller",
        arm_host: str = "192.168.10.18",
        arm_port: int = 8080,
        udp_port: int = 8089,
        chassis_host: str = "192.168.10.10",
        chassis_port: int = 31001,
        heartbeat_s: float = 2.0,
    ):
        super().__init__(name)
        self.arm = RmArmChannel(
            arm_host, arm_port, name=f"{name}.arm", heartbeat_s=heartbeat_s, on_state=self._on_arm_state
        )
        self.udp = RmUdpMonitor(udp_port, name=f"{name}.udp")
        self.chassis = ChassisChannel(chassis_host, chassis_port, name=f"{name}.chassis")
        self.arm_state: dict | None = None  # 最近一次心跳查询的应答（毫度 joint）
        self._gripper_pos = GRIPPER_MIN  # 最近一次下发的量化行程（变化才发）
        self.connected = False

    # -- 生命周期 -----------------------------------------------------------
    def connect(self, ready_timeout_s: float = 6.0) -> None:
        """打开三层通道并**等到真就绪**：臂心跳首拍成功 + UDP 实时帧流动。

        不等就绪的害处：server 启动卡与 edge 首次巡检（2s 周期）会看到 false，节点直接进
        ERROR（真机首连踩过）。超时响亮抛错——单写者纪律（rlc 栈必须先关）与接线错误都
        应该在启动期暴露，而不是带着假 ready 上线。
        """
        self.arm.connect()
        self.udp.start()
        self.chassis.connect()
        self.connected = True
        deadline = time.time() + ready_timeout_s
        while True:
            ok, reason = self.healthy()
            if ok:
                debug_print(self.name, "controller ready (heartbeat + udp ok)", "INFO")
                return
            if time.time() >= deadline:
                raise RuntimeError(f"{self.name}: controller not ready in {ready_timeout_s:.0f}s ({reason})")
            time.sleep(0.2)

    def disconnect(self) -> None:
        self.connected = False
        self.arm.close()
        self.udp.stop()
        self.chassis.close()

    # -- 健康面 -------------------------------------------------------------
    def healthy(self) -> tuple[bool, str]:
        """(ok, reason)：臂 TCP 心跳活着 + UDP 实时上报新鲜 + err 全零。底盘旁路不阻塞 ready。"""
        if not self.arm.healthy:
            return False, f"arm channel down: {self.arm.last_error}"
        snap = self.udp.snapshot()
        if not self.udp.bound:
            return False, "udp monitor not bound (port busy or setup failed)"
        if snap["joint_rad"] is None or (snap["age"] or 9) > UDP_STALE_S:
            return False, f"udp realtime stream stale (rate={snap['rate']:.0f}Hz)"
        if not self._err_clean(snap["err"]):
            return False, f"arm error flag: {snap['err']}"
        return True, ""

    @staticmethod
    def _err_clean(err) -> bool:
        if err is None or err == 0 or err == [] or err == (0,):
            return True
        if isinstance(err, (list, tuple)) and all(v == 0 for v in err):
            return True
        return False

    def _on_arm_state(self, state: dict) -> None:
        self.arm_state = state

    # -- 关节（唯一通路：逐帧透传）------------------------------------------
    def get_joint(self) -> np.ndarray:
        """当前关节角（rad，UDP 实测）；缺流抛错（调用方决定降级）。"""
        snap = self.udp.snapshot()
        if snap["joint_rad"] is None:
            raise RuntimeError(f"{self.name}: no joint state (udp stream missing)")
        return snap["joint_rad"].copy()

    def set_joint(self, joint: np.ndarray) -> None:
        """一帧透传目标（rad 6 关节）。发后不管；通道断开抛错（robot 层停流降级）。"""
        self.arm.send_json(build_movej_canfd(joint, follow=False, expand=0.0))

    def movej(self, joint: np.ndarray, speed: float = 0.2) -> dict | None:
        """规划到位（reset 用）：阻塞等任意应答（本固件不回显 command），完成与否由上层
        轮询 UDP 实测判定；超时返回 None。"""
        return self.arm.query(build_movej(joint, speed=speed), timeout=30.0, contains=None)

    def clear_joint_error(self, joint_num: int) -> dict | None:
        """清除指定关节错误（固件 ``set_joint_clear_err``，``joint_num`` 从 1 起）。

        用于跟随遥操的已知良性错误（超速 4105）自动清除；其他错误码由调用方判断，
        本方法不做白名单（那是机型层的职责）。应答含 ``joint_clear_err`` 键（true=成功）。
        """
        return self.arm.query(
            {"command": "set_joint_clear_err", "joint_clear_err": int(joint_num)},
            timeout=3.0,
            contains="joint_clear_err",
        )

    def current_err(self) -> list[int]:
        """当前各关节错误码（UDP 实时帧；无帧 / 无 err 键 → 空表）。"""
        snap = self.udp.snapshot()
        err = snap.get("err")
        if err is None or err == 0 or err == []:
            return []
        return [int(v) for v in err] if isinstance(err, (list, tuple)) else [int(err)]

    # -- 夹爪 ---------------------------------------------------------------
    def get_gripper(self) -> float:
        """最近一次下发值（0~1）。EG2 反馈不刷新（固件损坏），不做回读。"""
        return (self._gripper_pos - GRIPPER_MIN) / 999.0

    def set_gripper(self, gripper: float) -> None:
        """0~1 → 1~1000 量化直跟；量化值不变则不发（省指令也省夹爪空动作）。"""
        frame = build_gripper_position(gripper)
        if frame["position"] == self._gripper_pos:
            return
        self.arm.send_json(frame)
        self._gripper_pos = frame["position"]

    # -- 急停 / 底盘 ---------------------------------------------------------
    def emergency_stop(self) -> None:
        """set_arm_stop：**触发急停闩**，恢复需 Clear_System_Err——仅显式急停路径调用。"""
        self.arm.send_json(build_arm_stop())

    def chassis_zero(self) -> bool:
        return self.chassis.zero()

    def chassis_joy(self, angular: float, linear: float) -> bool:
        return self.chassis.joy(angular, linear)
