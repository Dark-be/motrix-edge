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
from multiprocessing import shared_memory

import numpy as np
from utils.data_handler import debug_print


def collect_alicia(shm_name, name, port, hz, stop_event):
    from .driver import AliciaController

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
