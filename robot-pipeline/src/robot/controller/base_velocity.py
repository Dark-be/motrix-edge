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

"""Expiring velocity targets; an independent watchdog never replays failed motion."""

import math
import threading
import time


class BaseVelocity:
    PERIOD_S = 0.05

    def __init__(self, send, timeout_s=0.3, clock=time.monotonic):
        if (
            isinstance(timeout_s, bool)
            or not isinstance(timeout_s, (float, int))
            or not math.isfinite(timeout_s)
            or not 0.1 <= timeout_s <= 1.0
        ):
            raise ValueError("base command_timeout_s must be between 0.1 and 1.0 seconds")
        self._send = send
        self._clock = clock
        self.timeout_s = timeout_s
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._target = (0.0, 0.0)
        self._deadline = 0.0
        self._control_deadline = 0.0
        self.fault = None

    def start(self):
        with self._lock:
            if self._thread is not None:
                raise RuntimeError("base watchdog already started")
            self.stop()
            self.fault = None  # explicit start, only after a confirmed zero write
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="base-watchdog", daemon=True)
            self._thread.start()

    def set_target(self, linear, angular):
        with self._lock:
            self.check()
            self._target = (linear, angular)
            self._deadline = self._clock() + self.timeout_s

    def tick(self):
        with self._lock:
            self.check()
            self._control_deadline = self._clock() + self.timeout_s

    def check(self):
        if self.fault:
            raise RuntimeError(f"base fault; reconnect required: {self.fault}")

    def _write(self, linear, angular):
        try:
            if not self._send(angular, linear):
                raise RuntimeError("velocity send failed")
        except Exception as exc:
            self._target = (0.0, 0.0)
            self._deadline = 0.0
            self.fault = str(exc)
            raise RuntimeError(f"base stop/delivery unconfirmed: {exc}") from exc

    def poll(self):
        """One watchdog iteration; separately callable with a fake clock in tests."""
        with self._lock:
            now = self._clock()
            if self.fault or now >= min(self._deadline, self._control_deadline):
                self._target = (0.0, 0.0)
                self._deadline = 0.0
            self._write(*self._target)

    def stop(self):
        with self._lock:
            self._target = (0.0, 0.0)
            self._deadline = 0.0
            self._write(0.0, 0.0)

    def close(self):
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        self._thread = None
        self.stop()

    def _run(self):
        while not self._stop.wait(self.PERIOD_S):
            try:
                self.poll()
            except RuntimeError:
                # Latched fault: only retry zero, never retry the failed velocity.
                continue
