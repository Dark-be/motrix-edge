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

"""Shared robot execute dispatch for node and active sessions."""

import math
import time

from motrix_edge.utils.data_handler import round_floats

from .params import parse_action, parse_execute_params


def execute_action(adapter, params, *, source, allow_base=True):
    if "actions" not in params:
        action, layout, arms = parse_execute_params(params, source=source)
        adapter.execute(action, layout=layout, arms=arms)
        data = {"action": round_floats(action), "layout": adapter.DEFAULT_LAYOUT if layout is None else layout}
        if arms is not None:
            data["arms"] = arms
        return data
    if set(params) - {"actions", "expires_at"}:
        raise ValueError("actions cannot be mixed with legacy or unknown parameters")
    actions = params["actions"]
    if not isinstance(actions, list) or not actions:
        raise ValueError("actions must be a nonempty list")
    for item in actions:
        if not isinstance(item, dict) or set(item) != {"executor", "layout", "values"}:
            raise ValueError("each action requires executor, layout and values only")
        if (
            not isinstance(item["executor"], str)
            or not isinstance(item["layout"], str)
            or not isinstance(item["values"], list)
        ):
            raise ValueError("invalid executor action shape")
        parse_action(item["values"])
    has_base = any(item["executor"] == "base" for item in actions)
    if has_base and not allow_base and any(item["executor"] == "base" and any(item["values"]) for item in actions):
        raise ValueError("base motion requires READY with no active session")
    expires_at = params.get("expires_at")
    if has_base and expires_at is None:
        raise ValueError("base commands require expires_at")
    options = {}
    if expires_at is not None:
        if isinstance(expires_at, bool) or not isinstance(expires_at, (int, float)) or not math.isfinite(expires_at):
            raise ValueError("invalid expires_at")
        if not 0 < expires_at - time.time() <= 0.5:
            raise ValueError("action expired or clock mismatch (maximum validity 0.5s)")
        options["expires_at"] = expires_at
    adapter.execute_actions(actions, **options)
    return {"actions": actions}
