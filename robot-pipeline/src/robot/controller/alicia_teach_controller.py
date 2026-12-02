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

import time
from multiprocessing import Event, Process, Value, shared_memory

import numpy as np
from utils.data_handler import debug_print

from .arm_controller import ArmController


# 利用共享内存和多进程实现 Alicia 示教臂的状态采集，避免SDK状态采集阻塞主线程，确保数据采集的实时性和稳定性。
class AliciaTeachController(ArmController):
    """Alicia 示教臂 Controller。

    - 读取：完全参考 third_party/Alicia-D-SDK/examples/03_demo_read_state.py
      使用 robot.get_robot_state("joint_gripper") 获取 state.angles
    - 控制：仅支持关节角度（6 DoF, 弧度）下发，不做任何 IK / pose 解算
    """

    def __init__(self, name="alicia_teach_controller"):
        super().__init__(name)
        self.robot = None
        self.port: str | None = None  # 由 connect() 从配置注入（不内置现场默认值）

        self.collect_process = None
        self.stop_event = Event()
        self.sample_time = Value("d", 0.0)

        # 共享内存随 connect() 获取、disconnect() 释放（不在构造时创建）：
        # robot 构造 / connect 之间任何一步抛异常时，不会在 /dev/shm 留下无人清理的残段。
        self.shm = None
        self.shm_name: str | None = None
        self.shared_array = None

        self.state = {
            "joint": None,
            "gripper": None,
            "pose": None,
        }  # 机械臂状态信息，包含关节位置、末端位置和夹爪状态等

    def connect(self, port: str, collect_frequency_hz: float = 30.0):
        """连接示教臂：创建状态共享内存 + 拉起采集子进程；失败则回滚（不留残段）。"""
        self.port = port
        self.collect_frequency_hz = collect_frequency_hz

        if self.shm is None:  # 重复 connect 复用已有段，不叠加创建
            self.shm = shared_memory.SharedMemory(create=True, size=np.dtype(np.float32).itemsize * 13)
            self.shm_name = self.shm.name
            self.shared_array = np.ndarray((13,), dtype=np.float32, buffer=self.shm.buf)

        self.stop_event.clear()  # 断开后重连 / 失败后重试
        self.sample_time.value = 0.0
        self.collect_process = Process(
            target=collect_alicia,
            args=(self.shm_name, self.name, self.port, self.collect_frequency_hz, self.stop_event, self.sample_time),
        )
        try:
            self.collect_process.start()
        except Exception:
            self.disconnect()  # 回滚：unlink 共享内存 + 复位子进程句柄，然后向上抛
            raise

    def get_joint(self):
        return self._get_state()["joint"]

    def get_gripper(self):
        return self._get_state()["gripper"]

    def get_position(self):
        return self._get_state()["pose"]

    def _get_state(self):
        if self.shared_array is None:  # 未 connect：不返回全零（会被误读为「手臂在零位」）
            raise RuntimeError(f"{self.name}: not connected (call connect() first)")
        data = self.shared_array.copy()

        return {"joint": data[:6], "gripper": data[6], "pose": data[7:13]}

    def read_sample(self, *, max_age_s=0.3):
        """Read one coherent sample; unstarted/stalled producer is not a stationary master."""
        if self.shared_array is None:
            raise RuntimeError("Alicia master is not connected")
        lock = self.sample_time.get_lock()
        if not lock.acquire(timeout=0.01):
            raise RuntimeError("Alicia master sample lock timed out")
        try:
            timestamp = self.sample_time.value
            data = self.shared_array.copy()
        finally:
            lock.release()
        if timestamp <= 0 or time.monotonic() - timestamp > max_age_s:
            raise RuntimeError("Alicia master sample is stale")
        if self.collect_process is None or not self.collect_process.is_alive():
            raise RuntimeError("Alicia master reader exited")
        return {"joint": data[:6], "gripper": data[6]}

    def disconnect(self):
        """断开：释放共享内存 + 停止采集子进程（幂等，重复调用安全）。"""
        if self.shm is not None:
            self.shm.close()
            self.shm.unlink()
            debug_print(self.name, f"Shared memory {self.shm_name} released.", "INFO")
            self.shm = None
            self.shm_name = None
            self.shared_array = None

        self.stop_event.set()

        if self.collect_process is not None and self.collect_process.is_alive():
            self.collect_process.join(timeout=2.0)
            if self.collect_process.is_alive():
                debug_print(self.name, "Collect process did not terminate in time, force terminating.", "WARNING")
                self.collect_process.terminate()
                self.collect_process.join()

            debug_print(self.name, "AliciaTeachController stopped and resources cleaned up.", "INFO")
        self.collect_process = None


def collect_alicia(shm_name, name, port, hz, stop_event, sample_time):
    from .alicia_controller import AliciaController

    alicia = None
    shm = shared_memory.SharedMemory(name=shm_name)
    try:
        alicia = AliciaController(name)
        alicia.connect(port=port)

        while not stop_event.is_set():
            start_time = time.monotonic()

            data = alicia._get_state()  # 获取数据
            shared = data["joint"].tolist() + [data["gripper"]] + [0, 0, 0, 0, 0, 0]  # joint(6) + gripper(1) + eef(6)
            with sample_time.get_lock():
                np.ndarray((13,), dtype=np.float32, buffer=shm.buf)[:] = shared
                sample_time.value = time.monotonic()

            frame_time = time.monotonic() - start_time
            if frame_time < 1 / hz:
                time.sleep(1 / hz - frame_time)
            else:
                debug_print(name, f"Data collection is running behind by {frame_time:.5f}s", "WARNING")

    except Exception as e:
        debug_print(name, f"Data collection process error: {e}", "ERROR")
    finally:
        if alicia:
            alicia.disconnect()
        if shm:
            shm.close()
        debug_print(name, "AliciaTeachController data collection process exiting.", "INFO")
