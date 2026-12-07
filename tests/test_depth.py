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

"""server/depth —— 像素深度 / 坐标查询：租约、缓存同源、内参与外参的可选降级。"""

from datetime import datetime, timedelta

import numpy as np
import pytest

from motrix_edge.adapter.base import KEY_POSE
from motrix_edge.frame import FrameManager
from motrix_edge.geometry import MOUNT_FIXED, MOUNT_WRIST, FrameSet, flatten_transform, pose_to_transform
from motrix_edge.lease import BEIJING_TZ, Lease, LeaseManager, LeaseState
from motrix_edge.server.depth import DepthError, DepthService

DEPTH = "observations/depth/cam_head"


def _lease(leases: LeaseManager) -> str:
    leases.install(
        Lease(
            lease_id="ls_depth",
            edge_id="edge-test-001",
            holder_subject_id="operator-1",
            purpose="rollout",
            state=LeaseState.ACTIVE,
            expires_at=datetime.now(BEIJING_TZ) + timedelta(seconds=60),
            lease_version=1,
            ttl=60,
        )
    )
    return "ls_depth"


def _frames() -> FrameSet:
    return FrameSet.from_payload(
        {
            "version": 1,
            "world": "left_base",
            "rpy_order": "zyx",
            "calibrated_at": "2026-10-09T12:00:00",
            "tool": "probe",
            "arms": {"left": {"T_world_base": flatten_transform(np.eye(4))}},
            "cameras": {
                "cam_head": {
                    "mount": MOUNT_FIXED,
                    "T_world_cam": flatten_transform(pose_to_transform([-0.2, 0.0, 1.1, 0.0, 0.0, 0.0])),
                    "rms_m": 0.002,
                }
            },
            "table": None,
        }
    )


def _wrist_frames() -> FrameSet:
    return FrameSet.from_payload(
        {
            "version": 1,
            "world": "left_base",
            "rpy_order": "zyx",
            "calibrated_at": "2026-10-09T12:00:00",
            "tool": "probe",
            "arms": {"left": {"T_world_base": flatten_transform(np.eye(4))}},
            "cameras": {
                "cam_left_wrist": {
                    "mount": MOUNT_WRIST,
                    "arm": "left",
                    "T_flange_cam": flatten_transform(np.eye(4)),
                    "rms_m": 0.001,
                }
            },
            "table": None,
        }
    )


class _Adapter:
    def __init__(self, *, intrinsics=True, frames=True, tcp_offsets=None):
        self._intrinsics = intrinsics
        self._frames = _frames() if frames is True else (frames or None)
        self._tcp_offsets = tcp_offsets or {}

    def camera_infos(self):
        info = {
            "intrinsics": {"fx": 600.0, "fy": 600.0, "cx": 2.0, "cy": 1.5} if self._intrinsics else {},
            "depth": {"scale": 0.001, "aligned_to_color": True},
        }
        return {"cam_head": info, "cam_left_wrist": info}

    def frame_set(self):
        return self._frames

    def pose_by_arm(self, vector):
        values = np.asarray(vector, dtype=np.float64).reshape(-1)
        poses = {}
        if values.size >= 6:
            poses["left"] = values[:6]
        if values.size >= 12:
            poses["right"] = values[6:12]
        return poses

    def tcp_offset_by_arm(self):
        return {arm: np.asarray(offset, dtype=np.float64) for arm, offset in self._tcp_offsets.items()}


class _Node:
    def __init__(self, obs, adapter):
        self.adapter = adapter
        self.frame_manager = type("FM", (), {"latest": lambda _self: obs})()


def _service(obs, *, intrinsics=True, frames=True, tcp_offsets=None):
    leases = LeaseManager()
    lease_id = _lease(leases)
    adapter = _Adapter(intrinsics=intrinsics, frames=frames, tcp_offsets=tcp_offsets)
    return DepthService(_Node(obs, adapter), leases), lease_id


def _obs(value=1500, shape=(3, 4)):
    return {DEPTH: np.full(shape, value, dtype=np.uint16)}


def test_requires_active_lease():
    service, _lease_id = _service(_obs())
    with pytest.raises(DepthError) as exc:
        service.depth("cam_head", 0.5, 0.5)
    assert exc.value.code in ("lease_required", "forbidden")


def test_unknown_camera_is_not_found():
    service, lease_id = _service(_obs())
    with pytest.raises(DepthError) as exc:
        service.depth("cam_other", lease_id=lease_id)
    assert exc.value.code == "not_found"


def test_depth_meters_and_world_coordinates():
    service, lease_id = _service(_obs(value=1500))

    reply = service.depth("cam_head", 0.5, 0.5, lease_id=lease_id)

    assert reply["valid"] is True
    assert reply["depth_m"] == pytest.approx(1.5)
    assert reply["intrinsics"] == {"fx": 600.0, "fy": 600.0, "cx": 2.0, "cy": 1.5}
    # 归一化中心 = (u_px, v_px) = (2, 1)，主点 (2, 1.5) → 只差 y（亚毫米）
    assert reply["xyz_camera"][2] == pytest.approx(1.5)
    assert abs(reply["xyz_camera"][1]) < 0.005
    assert reply["frame"] == "world" and reply["world"] == "left_base"
    assert reply["calibrated"] is True
    np.testing.assert_allclose(reply["xyz_world"], [-0.2, reply["xyz_camera"][1], 2.6], atol=1e-3)


def test_wrist_camera_uses_flange_pose_when_robot_reports_tcp():
    """``robot.tcp`` 开启时 pose 是 TCP 系：深度外参合成前必须按上报偏移还原到法兰系。"""
    obs = _obs(value=1500)
    obs["observations/depth/cam_left_wrist"] = np.full((3, 4), 1500, dtype=np.uint16)
    obs[KEY_POSE] = np.array([0.0, 0.0, 0.2, 0.0, 0.0, 0.0])
    service, lease_id = _service(obs, frames=_wrist_frames(), tcp_offsets={"left": [0.0, 0.0, 0.1]})

    reply = service.depth("cam_left_wrist", 0.5, 0.5, lease_id=lease_id)

    assert reply["calibrated"] is True
    assert reply["xyz_camera"] == pytest.approx([0.0, -0.001, 1.5])
    assert reply["xyz_world"] == pytest.approx([0.0, -0.001, 1.6])


def test_empty_or_malformed_depth_frame_is_unavailable():
    for bad in (np.zeros((0, 0), dtype=np.uint16), np.zeros((3,), dtype=np.uint16)):
        service, lease_id = _service({DEPTH: bad})
        with pytest.raises(DepthError) as exc:
            service.depth("cam_head", 0.5, 0.5, lease_id=lease_id)
        assert exc.value.code == "unavailable"


def test_zero_depth_is_invalid_not_zero_meters():
    service, lease_id = _service(_obs(value=0))

    reply = service.depth("cam_head", 0.5, 0.5, lease_id=lease_id)

    assert reply["valid"] is False and reply["depth_m"] is None
    assert reply["xyz_camera"] is None and reply["xyz_world"] is None


def test_stopped_observation_does_not_return_cached_depth():
    service, lease_id = _service(_obs())
    manager = FrameManager()
    manager.update(_obs())
    service._node.frame_manager = manager
    assert service.depth("cam_head", lease_id=lease_id)["valid"] is True

    manager._updated_at -= 2.0
    with pytest.raises(DepthError) as exc:
        service.depth("cam_head", lease_id=lease_id)
    assert exc.value.code == "unavailable"


def test_missing_intrinsics_or_frames_only_drops_options():
    service, lease_id = _service(_obs(), intrinsics=False)
    reply = service.depth("cam_head", 0.5, 0.5, lease_id=lease_id)
    assert reply["depth_m"] == pytest.approx(1.5)
    assert reply["xyz_camera"] is None and reply["xyz_world"] is None

    service, lease_id = _service(_obs(), frames=False)
    reply = service.depth("cam_head", 0.5, 0.5, lease_id=lease_id)
    # 未标定：相机系坐标仍可给（只靠内参 + 深度），只丢 world；calibrated 明确为 False
    assert reply["xyz_camera"] is not None and reply["xyz_world"] is None and reply["frame"] is None
    assert reply["calibrated"] is False
