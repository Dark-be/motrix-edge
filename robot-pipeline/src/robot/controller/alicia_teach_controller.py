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

import math
import time
from multiprocessing import Event, Process, shared_memory
from typing import Any

import numpy as np
from utils.data_handler import debug_print

from .controller import Controller


# 利用共享内存和多进程实现 Alicia 示教臂的状态采集，避免SDK状态采集阻塞主线程，确保数据采集的实时性和稳定性。
class AliciaTeachController(Controller):
    """Read Alicia leader joint and gripper state through a sampling process."""

    KIND = "arm_leader"
    OBSERVATIONS = ("joint", "gripper")

    def __init__(self, name="alicia_teach_controller", config: dict[str, Any] | None = None):
        super().__init__(name)
        if config is not None:
            if not isinstance(config, dict) or set(config) - {"driver", "port", "read_hz"}:
                raise ValueError(f"controller {name!r} has invalid Alicia config")
            if config.get("driver", "alicia_leader") != "alicia_leader":
                raise ValueError(f"controller {name!r} requires driver alicia_leader")
            port = config.get("port")
            read_hz = config.get("read_hz", 30)
            if not isinstance(port, str) or not port.strip():
                raise ValueError(f"controller {name!r} requires a nonempty port")
            if type(read_hz) not in (int, float) or not math.isfinite(read_hz) or read_hz <= 0:
                raise ValueError(f"controller {name!r} read_hz must be positive and finite")
            self.port = port
            self.collect_frequency_hz = float(read_hz)
        else:
            self.port = None
            self.collect_frequency_hz = 30.0
        self.collect_process = None
        self.stop_event = Event()

        # 共享内存随 connect() 获取、disconnect() 释放（不在构造时创建）：
        # robot 构造 / connect 之间任何一步抛异常时，不会在 /dev/shm 留下无人清理的残段。
        self.shm = None
        self.shm_name: str | None = None
        self.shared_array = None

    def connect(self, port: str | None = None, collect_frequency_hz: float | None = None):
        """连接示教臂：创建状态共享内存 + 拉起采集子进程；失败则回滚（不留残段）。"""
        if port is not None:
            self.port = port
        if collect_frequency_hz is not None:
            self.collect_frequency_hz = collect_frequency_hz
        if self.port is None:
            raise ValueError(f"controller {self.name!r} requires a port")

        if self.shm is None:  # 重复 connect 复用已有段，不叠加创建
            self.shm = shared_memory.SharedMemory(create=True, size=np.dtype(np.float32).itemsize * 14)
            self.shm_name = self.shm.name
            self.shared_array = np.ndarray((14,), dtype=np.float32, buffer=self.shm.buf)
            self.shared_array[:] = 0

        self.stop_event.clear()  # 断开后重连 / 失败后重试
        self.collect_process = Process(
            target=collect_alicia,
            args=(self.shm_name, self.name, self.port, self.collect_frequency_hz, self.stop_event),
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

    def read(self, observation: str) -> Any:
        if observation == "joint":
            value = np.asarray(self.get_joint(), dtype=np.float64)
            if value.shape != (6,) or not np.all(np.isfinite(value)):
                raise ValueError("Alicia joint reading requires six finite values")
            return value.copy()
        if observation == "gripper":
            value = float(self.get_gripper())
            if not math.isfinite(value):
                raise ValueError("Alicia gripper reading must be finite")
            return value
        raise ValueError(f"unknown Alicia observation {observation!r}")

    def _get_state(self):
        if self.shared_array is None:  # 未 connect：不返回全零（会被误读为「手臂在零位」）
            raise RuntimeError(f"{self.name}: not connected (call connect() first)")
        data = self.shared_array.copy()
        if self.collect_process is not None and not self.collect_process.is_alive():
            raise RuntimeError(f"{self.name}: sampling process stopped")
        if not data[13]:
            raise RuntimeError(f"{self.name}: waiting for first sample")

        return {"joint": data[:6], "gripper": data[6], "pose": data[7:13]}

    def disconnect(self):
        """断开：释放共享内存 + 停止采集子进程（幂等，重复调用安全）。"""
        self.stop_event.set()

        if self.collect_process is not None and self.collect_process.is_alive():
            self.collect_process.join(timeout=2.0)
            if self.collect_process.is_alive():
                debug_print(self.name, "Collect process did not terminate in time, force terminating.", "WARNING")
                self.collect_process.terminate()
                self.collect_process.join()

            debug_print(self.name, "AliciaTeachController stopped and resources cleaned up.", "INFO")
        self.collect_process = None
        if self.shm is not None:
            self.shm.close()
            self.shm.unlink()
            debug_print(self.name, f"Shared memory {self.shm_name} released.", "INFO")
            self.shm = None
            self.shm_name = None
            self.shared_array = None


def collect_alicia(shm_name, name, port, hz, stop_event):
    from .alicia_controller import AliciaController

    alicia = None
    shm = shared_memory.SharedMemory(name=shm_name)
    try:
        alicia = AliciaController(name)
        alicia.connect(port=port)

        while not stop_event.is_set():
            start_time = time.monotonic()

            data = alicia._get_state()  # 获取数据
            if data["joint"] is None:
                time.sleep(1 / hz)
                continue
            shared = data["joint"].tolist() + [data["gripper"]] + [0, 0, 0, 0, 0, 0]  # joint(6) + gripper(1) + eef(6)
            sample = np.ndarray((14,), dtype=np.float32, buffer=shm.buf)
            sample[:13] = shared
            sample[13] = 1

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
