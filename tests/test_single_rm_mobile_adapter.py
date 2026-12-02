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

"""Mobile adapter validation needs no robot SDK or hardware."""

import pytest

from motrix_edge.adapter.single_rm_mobile_adapter import SingleRmMobileAdapter


def test_mobile_base_and_arm_normalization():
    adapter = SingleRmMobileAdapter()
    items = [{"executor": "base", "layout": "twist", "values": [0.05, 0, 0.1]}]
    assert adapter._normalize_action_group(items, "execute") == items
    assert adapter.SHM_NAME == "single_rm_mobile_obs"
    assert adapter.ARM_NAMES == ("arm",)
    assert adapter.capabilities.executor_layouts["base"] == {"twist": 3}
    assert adapter.capabilities.executor_layouts["arm/arm"]["pose"] == 6
    assert adapter.capabilities.executor_layouts["arm/arm"]["pose_delta"] == 6
    assert adapter.HAS_POSE_TARGET
    pose = [{"executor": "arm/arm", "layout": "pose", "values": [0.1, 0.2, 0.3, 0, 0, 0]}]
    assert adapter._normalize_action_group(pose, "execute") == pose


def test_discovered_limits_are_runtime_values(monkeypatch):
    import motrix_edge.adapter as registry
    from motrix_edge.node import EdgeNode

    limits = {"arm": [[-0.5, 0.5]] * 6}
    discovered = registry._robot_from_mapping({"type": "single_rm_mobile", "joint_limits": limits})

    class Entry:
        def load(self):
            return SingleRmMobileAdapter

    monkeypatch.setattr(registry, "_entry_points", lambda: {"single_rm_mobile": Entry()})
    adapter = registry.get_adapter(discovered)
    node = EdgeNode({"adapter": {"host": "127.0.0.1", "port": 8090}})
    node.adapter = adapter
    assert node.adapter_config_effective()["joint_limits"] == limits
    assert adapter.JOINT_LIMITS != limits["arm"]


@pytest.mark.parametrize(
    "limits", [{"other": [[-1, 1]] * 6}, {"arm": [[-1, 1]]}, {"arm": [[0, 0]] * 6}, {"arm": [[0, float("inf")]] * 6}]
)
def test_invalid_discovered_limits_rejected(limits):
    with pytest.raises(ValueError):
        SingleRmMobileAdapter(joint_limits=limits)


@pytest.mark.parametrize("values", [[0, 1, 0], [1, 0, 0], [0, 0], [0, 0, float("inf")]])
def test_mobile_base_rejects_invalid_twist(values):
    with pytest.raises(ValueError):
        SingleRmMobileAdapter()._normalize_executor_action("base", "twist", values, "execute")


@pytest.mark.parametrize("operation", ["execute_actions", "rollout_actions"])
def test_mobile_group_forwarded_once(operation):
    import json

    import httpx

    calls = []

    def handle(request):
        calls.append(json.loads(request.content))
        return httpx.Response(200, json={"status": "accepted"})

    adapter = SingleRmMobileAdapter()
    adapter._http = httpx.Client(transport=httpx.MockTransport(handle), base_url="http://robot")
    actions = [{"executor": "base", "layout": "twist", "values": [0.05, 0, 0.1]}]
    try:
        getattr(adapter, operation)(actions)
        assert calls == [{"actions": actions}]
    finally:
        adapter._http.close()
