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

"""Finite arm move completion from distinct, fresh measured joint samples."""

from __future__ import annotations

from copy import deepcopy
from uuid import uuid4

import numpy as np


class JointMoveFeedback:
    TOLERANCE_RAD = 0.05
    SETTLE_S = 0.2
    STABLE_RAD = 0.002

    def __init__(self):
        self.status = {"state": "idle", "move_id": None, "reason": None}
        self._started = 0.0
        self._last_sample = None
        self._settled_since = None
        self._anchor = None

    @property
    def active(self):
        return self.status["state"] in {"accepted", "running"}

    def start(self, target, operation, now, timeout_s, sample):
        replaced = self.status["move_id"] if self.active else None
        self._started = now
        self._last_sample = sample
        self._settled_since = self._anchor = None
        self.status = {
            "move_id": uuid4().hex,
            "state": "accepted",
            "operation": operation,
            "supersedes_move_id": replaced,
            "reason": None,
            "target_joint": target.tolist(),
            "measured_joint": None,
            "max_joint_error_rad": None,
            "feedback_valid": False,
            "fresh_sample": False,
            "elapsed_s": 0.0,
            "settled_s": 0.0,
            "timeout_s": timeout_s,
            "joint_tolerance_rad": self.TOLERANCE_RAD,
            "settle_required_s": self.SETTLE_S,
        }
        return {"state": "accepted", "move_id": self.status["move_id"]}

    def finish(self, state, reason):
        if self.active:
            self.status.update(state=state, reason=reason)

    def expired(self, now):
        return self.active and now - self._started >= self.status["timeout_s"]

    def update(self, now, joint, sample, commanded_at_target):
        if not self.active:
            return
        self.status.update(state="running", elapsed_s=max(0.0, now - self._started))
        if self.status["elapsed_s"] >= self.status["timeout_s"]:
            self.finish("timed_out", "motion_timeout")
            return
        if joint is None or sample is None:
            self.status.update(
                feedback_valid=False, fresh_sample=False, reason="joint_feedback_unavailable", settled_s=0.0
            )
            self._settled_since = self._anchor = None
            return
        error = float(np.max(np.abs(joint - self.status["target_joint"])))
        self.status.update(
            feedback_valid=True,
            fresh_sample=sample != self._last_sample,
            reason=None,
            measured_joint=joint.tolist(),
            max_joint_error_rad=error,
        )
        if sample == self._last_sample:
            return
        self._last_sample = sample
        if not commanded_at_target or error > self.TOLERANCE_RAD:
            self._settled_since = self._anchor = None
            self.status["settled_s"] = 0.0
            return
        if self._anchor is None or np.max(np.abs(joint - self._anchor)) > self.STABLE_RAD:
            self._anchor = joint.copy()
            self._settled_since = now
        self.status["settled_s"] = max(0.0, now - self._settled_since)
        if self.status["settled_s"] >= self.SETTLE_S:
            self.finish("succeeded", None)

    def snapshot(self):
        return deepcopy(self.status)
