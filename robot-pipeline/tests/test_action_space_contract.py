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

"""Robot HTTP 动作布局与遥操作模式契约。"""

import numpy as np
from fastapi.testclient import TestClient
from robot.base_robot import BaseRobot
from server.contract_server import create_app

from motrix_edge.adapter.http_contract import (
    FIELD_POSE_FRAME,
    FIELD_TCP_OFFSET,
    PATH_CAPTURE_CANCEL,
    PATH_CAPTURE_END,
    PATH_CAPTURE_STATUS,
    TELEOP_MODES,
)


class _Robot(BaseRobot):
    ready = True
    teleop_enabled = False
    teleop_mode = None
    NAME = "test"
    SHM_NAME = "unused_action_space_contract"
    IMAGES = {}
    ADAPTER_TYPE = "test_robot"
    ROBOT_MODEL_ID = "test"
    ROBOT_MODEL_VERSION = "1"
    ARM_NAMES = ("arm",)
    ARM_CONTROLLERS = {"arm": "arm"}
    JOINTS_PER_ARM = 1
    JOINT = 1
    GRIPPER = 1
    POSE = 0

    def __init__(self):
        super().__init__({"init_joint": [0.0], "init_gripper": [1.0]})
        self.ready = True

    @classmethod
    def action_dim(cls):
        """Keep the historical combined-width override signature used by deployed subclasses."""
        return cls.state_vector_dim()


class _TcpRobot(_Robot):
    """同一个最小机器人，但启用 ``robot.tcp``：discover 必须上报帧名与逐臂偏移。"""

    def __init__(self):
        BaseRobot.__init__(
            self,
            {
                "init_joint": [0.0],
                "init_gripper": [1.0],
                "tcp": {"enabled": True, "offset": [0.0, 0.0, 0.13]},
            },
        )
        self.ready = True


class _Env:
    def __init__(self):
        self.robot = _Robot()
        self.rollouts = []
        self.executes = []
        self.rollout_groups = []
        self.execute_groups = []
        self.on_frame = None
        self.ready = True
        self.streams = {}
        self.cancel_calls = 0
        self.recording = {"phase": "recording", "dropped": {}}

    def start(self):
        pass

    def stop(self):
        pass

    def health(self):
        return {
            "ready": self.ready,
            "teleop_enabled": self.robot.teleop_enabled,
            "teleop_mode": self.robot.teleop_mode,
            "streams": self.streams,
        }

    def robot_capture_cancel(self):
        self.cancel_calls += 1

    def capture_status(self):
        return {
            "running": True,
            "meta": {"operator": "tester"},
            "data_dir": "/tmp/captures",
            "recording": self.recording,
        }

    def robot_rollout(self, action, *, layout=None, arms=None):
        self.rollouts.append((action, layout, arms))

    def robot_execute(self, action, *, layout=None, arms=None):
        self.executes.append((action, layout, arms))

    def robot_rollout_actions(self, actions):
        self.rollout_groups.append(actions)

    def robot_execute_actions(self, actions):
        self.execute_groups.append(actions)


def test_discover_reports_tcp_pose_frame_and_offsets():
    """位姿读 / 写同系：discover 同时上报 pose_frame 与逐臂 tcp_offset，Edge 不再猜 flange。"""
    env = _Env()
    env.robot = _TcpRobot()
    with TestClient(create_app(env)) as client:
        response = client.post("/v1/discover")

    assert response.status_code == 200
    robot = response.json()["robot"]
    assert robot[FIELD_POSE_FRAME] == "tcp"
    assert robot[FIELD_TCP_OFFSET] == {"arm": [0.0, 0.0, 0.13]}


def test_teleop_modes_match_edge_contract():
    """robot 层保持契约无关，但两侧模式集合必须同步演进。"""
    assert set(BaseRobot.TELEOP_MODES) == set(TELEOP_MODES)


def test_legacy_action_space_field_is_rejected_instead_of_silently_ignored():
    """现行契约改用 layout；旧 action_space 字段必须 422，不能静默按 joint 执行。"""
    env = _Env()
    with TestClient(create_app(env)) as client:
        rollout = client.post("/v1/rollout", json={"action": [1, 2], "action_space": "cartesian_pose"})
        execute = client.post("/v1/execute", json={"action": [1, 2], "action_space": "cartesian_pose"})

    assert rollout.status_code == 422
    assert execute.status_code == 422
    assert rollout.json()["detail"][0]["type"] == "extra_forbidden"
    assert execute.json()["detail"][0]["type"] == "extra_forbidden"
    assert env.rollouts == []
    assert env.executes == []


def test_combined_layout_remains_backward_compatible_without_field():
    env = _Env()
    with TestClient(create_app(env)) as client:
        response = client.post("/v1/rollout", json={"action": [1, 2]})

    assert response.status_code == 200
    assert env.rollouts == [([1.0, 2.0], None, None)]


def test_layout_and_arm_scope_are_forwarded_unchanged():
    env = _Env()
    with TestClient(create_app(env)) as client:
        response = client.post("/v1/execute", json={"action": [1], "layout": "gripper", "arms": ["right"]})

    assert response.status_code == 200
    assert env.executes == [([1.0], "gripper", ["right"])]


def test_executor_action_group_is_forwarded_as_one_request():
    env = _Env()
    actions = [
        {"executor": "arm/right", "layout": "joint+gripper", "values": [0.0, 1.0]},
    ]
    with TestClient(create_app(env)) as client:
        response = client.post("/v1/execute", json={"actions": actions})

    assert response.status_code == 200
    assert env.execute_groups == [actions]
    assert env.executes == []


def test_executor_action_group_is_mutually_exclusive_with_legacy_fields():
    env = _Env()
    action = {"executor": "arm/right", "layout": "joint+gripper", "values": [0.0, 1.0]}
    with TestClient(create_app(env)) as client:
        mixed = client.post("/v1/rollout", json={"action": [0.0, 1.0], "actions": [action]})
        scoped = client.post("/v1/rollout", json={"actions": [action], "arms": ["right"]})

    assert mixed.status_code == 422
    assert scoped.status_code == 422
    assert env.rollout_groups == []


def test_discover_keeps_public_combined_width_and_reports_segment_widths():
    env = _Env()
    with TestClient(create_app(env)) as client:
        response = client.post("/v1/discover")

    assert response.status_code == 200
    robot = response.json()["robot"]
    assert robot["id"] == "test"
    assert robot["name"] == "test"
    assert robot["action_dim"] == 2
    assert robot["action_dims"] == {"joint": 1, "gripper": 1}
    assert robot["action_layouts"] == [
        {"name": "joint", "per_arm": 1, "segments": [{"kind": "joint", "dim": 1}]},
        {"name": "gripper", "per_arm": 1, "segments": [{"kind": "gripper", "dim": 1}]},
        {
            "name": "joint+gripper",
            "per_arm": 2,
            "segments": [{"kind": "joint", "dim": 1}, {"kind": "gripper", "dim": 1}],
        },
        {
            "name": "gripper+joint",
            "per_arm": 2,
            "segments": [{"kind": "gripper", "dim": 1}, {"kind": "joint", "dim": 1}],
        },
    ]
    assert robot["state_arms"] == ["arm"]
    assert "endpoints" not in robot


def test_health_reports_authoritative_teleop_state():
    env = _Env()
    env.robot.teleop_enabled = True
    env.robot.teleop_mode = "delta"

    with TestClient(create_app(env)) as client:
        response = client.get("/v1/health")

    assert response.status_code == 200
    assert response.json()["enabled"] is True
    assert response.json()["mode"] == "delta"


def test_health_exposes_stream_diagnostics():
    env = _Env()
    env.streams = {"enabled": True, "camera_errors": {"head": "disconnected"}}

    with TestClient(create_app(env)) as client:
        response = client.get("/v1/health")

    assert response.status_code == 200
    assert response.json()["streams"] == env.streams


def test_root_self_description_lists_capture_cancel():
    with TestClient(create_app(_Env())) as client:
        response = client.get("/")

    assert PATH_CAPTURE_CANCEL in response.json()["endpoints"]


def test_capture_cancel_remains_available_when_robot_is_not_ready():
    env = _Env()
    env.robot.ready = False

    with TestClient(create_app(env)) as client:
        response = client.post(PATH_CAPTURE_CANCEL)
        ready_gated = client.post(PATH_CAPTURE_END)

    assert response.status_code == 200
    assert env.cancel_calls == 1
    assert ready_gated.status_code == 503


def test_capture_status_exposes_recorder_diagnostics():
    env = _Env()

    with TestClient(create_app(env)) as client:
        response = client.get(PATH_CAPTURE_STATUS)

    assert response.status_code == 200
    assert response.json() == {
        "running": True,
        "meta": {"operator": "tester"},
        "data_dir": "/tmp/captures",
        "head_skip": None,
        "recording": {"phase": "recording", "dropped": {}},
    }


class _DeltaRobot(BaseRobot):
    """两关节单臂：用于验证 ``joint_delta`` 叠加在内部目标上（不改夹爪、不走进位姿求解）。"""

    NAME = "delta"
    SHM_NAME = "unused_joint_delta_contract"
    ADAPTER_TYPE = "delta_robot"
    ROBOT_MODEL_ID = "delta"
    ROBOT_MODEL_VERSION = "1"
    ARM_NAMES = ("arm",)
    ARM_CONTROLLERS = {"arm": "arm"}
    JOINTS_PER_ARM = 2
    JOINT = 2
    GRIPPER = 1
    POSE = 0
    ACTION_SPACES = (BaseRobot.ACTION_SPACE_JOINT, BaseRobot.ACTION_SPACE_JOINT_DELTA, BaseRobot.ACTION_SPACE_GRIPPER)

    def get_observation_joint(self):
        return np.array([0.2, 0.3])

    def get_observation_gripper(self):
        return np.array([0.5])

    def get_observation_images(self):
        return {}


def test_joint_delta_layout_accumulates_on_committed_target():
    """``joint_delta`` 是增量：叠加在当前目标上，夹爪段不受影响。"""
    robot = _DeltaRobot({"init_joint": [0.2, 0.3], "init_gripper": [0.5]})
    committed = []

    def commit_guard(commit):
        committed.append(True)
        commit()

    robot.apply_layout(np.array([0.1, -0.2]), layout="joint_delta", commit_guard=commit_guard)

    assert committed
    np.testing.assert_allclose(robot.target_action, [0.3, 0.1, 0.5])
