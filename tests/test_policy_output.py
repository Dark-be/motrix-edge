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

import numpy as np
import pytest

from motrix_edge.command import set_policy_config
from motrix_edge.geometry.transforms import pose_to_transform
from motrix_edge.policy.output import PolicyOutputOffsets, validate_output_offsets


def layer(config, arms=("right", "left"), segments=(("joint", 2), ("gripper", 1))):
    return PolicyOutputOffsets(config, arms=arms, segments=segments)


def test_offsets_use_output_order_and_leave_input_untouched():
    config = {"left": {"joint": [1, 2]}, "right": {"gripper": [0.5]}}
    transform = layer(config)
    config["right"]["gripper"][0] = 99  # session snapshot
    action = np.zeros(6)
    first = transform.apply(action)
    np.testing.assert_allclose(first, [0, 0, 0.5, 1, 2, 0])
    np.testing.assert_array_equal(action, np.zeros(6))
    np.testing.assert_array_equal(transform.apply(action), first)


def test_segment_order_and_absent_offsets():
    transform = layer({"right": {"gripper": [0.2]}}, arms=["right"], segments=[("gripper", 1), ("joint", 2)])
    np.testing.assert_allclose(transform.apply([0, 2, 3]), [0.2, 2, 3])
    action = np.zeros(3)
    assert layer({}).apply(action) is action


@pytest.mark.parametrize("kind", ["pose_parent", "pose_local"])
def test_pose_is_rigid_composition_not_euler_addition(kind):
    offset = [0.1, 0.2, 0, 0.4, 0.2, 0.8]
    action = [1, 2, 3, 0.2, 0.7, 0.6, 0.1]
    transform = layer(
        {"right": {kind: offset, "gripper": [0.5]}}, arms=["right"], segments=[("pose", 6), ("gripper", 1)]
    )
    result = transform.apply(action)
    a, b = pose_to_transform(offset), pose_to_transform(action[:6])
    np.testing.assert_allclose(pose_to_transform(result[:6]), a @ b if kind == "pose_parent" else b @ a, atol=1e-12)
    assert result[6] == pytest.approx(0.6)


@pytest.mark.parametrize(
    "config",
    [
        [],
        {"right": {}},
        {" right": {"gripper": [0]}},
        {"right": {"gripper": [True]}},
        {"right": {"gripper": [float("nan")]}},
        {"right": {"unknown": [0]}},
        {"right": {"pose_parent": [0]}},
        {"right": {"pose_parent": [0] * 6, "pose_local": [0] * 6}},
    ],
)
def test_invalid_structure_rejected(config):
    with pytest.raises(ValueError):
        validate_output_offsets(config)


@pytest.mark.parametrize(
    "config",
    [
        {"other": {"gripper": [0]}},
        {"right": {"joint": [0]}},
        {"right": {"pose_parent": [0] * 6}},
    ],
)
def test_binding_rejects_wrong_arm_segment_and_width(config):
    with pytest.raises(ValueError):
        layer(config)


def test_pose_delta_cannot_receive_absolute_offset():
    with pytest.raises(ValueError, match="incompatible"):
        layer({"right": {"pose_local": [0] * 6}}, arms=["right"], segments=[("pose_delta", 6)])


@pytest.mark.parametrize("action", [np.zeros(5), np.zeros((1, 6)), [0, 0, float("inf"), 0, 0, 0]])
def test_invalid_action_rejected_before_dispatch(action):
    with pytest.raises(ValueError):
        layer({"right": {"gripper": [0.5]}}).apply(action)


@pytest.mark.parametrize("policy", ["openpi", "lerobot-act", "lerobot-remote"])
def test_schema_accepts_offsets_for_every_policy_and_is_atomic(policy):
    config = {}
    result = set_policy_config(config, policy, {"output_offsets": '{"right":{"gripper":[0.5]}}'})
    assert result["output_offsets"] == {"right": {"gripper": [0.5]}}
    with pytest.raises(ValueError):
        set_policy_config(config, policy, {"infer_freq": 20, "output_offsets": {"right": {"joint": [True]}}})
    assert "infer_freq" not in config["policy"]


def test_session_dispatch_applies_once_to_rtc_result():
    from types import SimpleNamespace

    from motrix_edge.session.infer_session import InferSession

    submitted = []
    session = InferSession.__new__(InferSession)
    session.output_layout = "joint+gripper"
    session.output_arms = ["right", "left"]
    session.output_offsets = layer({"right": {"gripper": [0.5]}})
    session.adapter = SimpleNamespace(rollout=lambda action, **kw: submitted.append((action, kw)))
    cached = np.zeros(6)
    session._rollout_policy_action(cached)
    session._rollout_policy_action(cached)
    assert submitted[0][1] == {"layout": "joint+gripper", "arms": ["right", "left"]}
    for action, _ in submitted:
        np.testing.assert_allclose(action, [0, 0, 0.5, 0, 0, 0])
    np.testing.assert_array_equal(cached, np.zeros(6))
