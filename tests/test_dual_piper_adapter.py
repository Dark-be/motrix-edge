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

"""DualPiperAdapter 薄客户端测试，无真实 SDK 进程 / 共享内存。"""

import cv2
import numpy as np
import pytest

from motrix_edge.adapter.base import (
    CAMERA_PREFIX,
    DEPTH_PREFIX,
    KEY_ACTION,
    KEY_POSE,
    KEY_POSE_TARGET,
    KEY_QPOS,
    ActionSpace,
    AdapterCapability,
)
from motrix_edge.adapter.dual_alicia_piper_adapter import DualAliciaPiperAdapter
from motrix_edge.adapter.dual_piper_adapter import DualPiperAdapter
from motrix_edge.adapter.http_contract import (
    FIELD_ACTION,
    FIELD_ARM,
    FIELD_ARMS,
    FIELD_CAMERAS,
    FIELD_CX,
    FIELD_CY,
    FIELD_DEPTH,
    FIELD_DEPTH_SCALE,
    FIELD_FRAMES,
    FIELD_FX,
    FIELD_FY,
    FIELD_HEIGHT,
    FIELD_INTRINSICS,
    FIELD_LAYOUT,
    FIELD_MOUNT,
    FIELD_NAME,
    FIELD_TELEOP_ENABLED,
    FIELD_WIDTH,
    MOTION_REPLY_TIMEOUT,
    PATH_CAMERAS,
    PATH_CAPTURE_END,
    PATH_CAPTURE_START,
    PATH_EXECUTE,
    PATH_RESET,
    PATH_ROLLOUT,
    PATH_SAFE_STOP,
    PATH_TELEOP,
)
from motrix_edge.geometry import FrameSet

_GRIPPER = (0.5, 0.8)  # 每臂 1（顺序同 ARM_NAMES = left / right）
_VALID_DUAL_ARM_POSE = np.asarray(
    [0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 0.4, 0.5, 0.6, 0.04, 0.05, 0.06],
    dtype=np.float32,
)


def _state_vector(joints, gripper) -> np.ndarray:
    """值段（每臂 6）+ 夹爪段（每臂 1）→ 状态向量（每臂「值 + 夹爪」交错，与机器人侧同规则）。

    输出与 ``adapter.observe()`` 一致（``float32``）——否则 0.8 这类值在 float32/float64 间
    不等，断言会假失败。
    """
    values = np.asarray(joints, dtype=np.float64).reshape(-1)
    grips = np.asarray(gripper, dtype=np.float64).reshape(-1)
    return np.concatenate(
        [np.concatenate([values[index * 6 : (index + 1) * 6], [grips[index]]]) for index in range(grips.size)]
    ).astype(np.float32)


class _Response:
    def __init__(self, body=None, status_code=200):
        self._body = body or {}
        self.status_code = status_code

    def json(self):
        return self._body

    def raise_for_status(self):
        if self.status_code >= 400:
            raise RuntimeError(f"HTTP {self.status_code}")


class _FakeHttp:
    def __init__(self, get_body=None):
        self.posts = []
        self.gets = []
        self.get_body = get_body or {}
        self.closed = False

    def post(self, url, json=None):
        self.posts.append((url, json))
        return _Response()

    def get(self, url):
        self.gets.append(url)
        return _Response(self.get_body.get(url, {}))

    def close(self):
        self.closed = True


def _adapter(http=None):
    adapter = DualPiperAdapter(name="Piper")
    adapter._http = http or _FakeHttp()
    return adapter


def test_identity_and_capabilities():
    adapter = DualPiperAdapter(name="Piper")
    caps = adapter.capabilities

    assert (adapter.name, adapter.type) == ("Piper", "dual_piper")
    assert caps.action_dim == 14  # 兼容字段 = 缺省 joint+gripper 布局
    assert caps.action_dims == {"joint": 12, "joint_delta": 12, "pose": 12, "pose_delta": 12, "gripper": 2}
    assert caps.action_spaces == ["joint", "joint_delta", "pose", "pose_delta", "gripper"]
    assert caps.pose_frame == "flange"
    # 观测键 = observe() 实际产出的键（状态向量 qpos + 实际执行向量 action + 位姿），相机键在后
    assert caps.observation_keys[:3] == [KEY_QPOS, KEY_ACTION, KEY_POSE]
    assert KEY_POSE_TARGET in caps.observation_keys
    assert caps.image_names == ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    assert all(caps.supports(cap) for cap in AdapterCapability)


def test_camera_infos_and_frame_set_consume_v1_cameras_payload():
    from motrix_edge.adapter.http_contract import VALUE_MOUNT_FIXED

    frames = FrameSet(world="left_base").to_payload()
    http = _FakeHttp(
        {
            PATH_CAMERAS: {
                FIELD_CAMERAS: [
                    {
                        FIELD_NAME: "cam_head",
                        FIELD_WIDTH: 640,
                        FIELD_HEIGHT: 480,
                        FIELD_INTRINSICS: {FIELD_FX: 600.0, FIELD_FY: 601.0, FIELD_CX: 320.0, FIELD_CY: 240.0},
                        FIELD_DEPTH: {FIELD_DEPTH_SCALE: 0.001},
                        FIELD_MOUNT: VALUE_MOUNT_FIXED,
                        FIELD_ARM: None,
                    }
                ],
                FIELD_FRAMES: frames,
            }
        }
    )
    adapter = _adapter(http)

    infos = adapter.camera_infos()
    calibration = adapter.frame_set()
    adapter.camera_infos()  # 已缓存：不再发 GET

    assert infos["cam_head"][FIELD_INTRINSICS][FIELD_FX] == 600.0
    assert infos["cam_head"][FIELD_DEPTH][FIELD_DEPTH_SCALE] == 0.001
    assert calibration is not None and calibration.world == "left_base"
    assert http.gets == [PATH_CAMERAS]


def test_split_state_uses_real_adapter_layout():
    adapter = DualPiperAdapter(name="Piper")
    state = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)

    values, gripper = adapter.split_state(state)

    np.testing.assert_array_equal(values, np.arange(12, dtype=np.float64))
    np.testing.assert_allclose(gripper, _GRIPPER)

    adapter.configure(enabled_arms=["right"])
    values, gripper = adapter.split_state(state[7:])
    np.testing.assert_array_equal(values, np.arange(6, 12, dtype=np.float64))
    np.testing.assert_allclose(gripper, [_GRIPPER[1]])


def test_robot_motion_reply_timeout_leaves_http_response_margin():
    assert MOTION_REPLY_TIMEOUT < DualPiperAdapter.HTTP_TIMEOUT


def test_execute_and_rollout_validate_then_forward():
    http = _FakeHttp()
    adapter = _adapter(http)

    with pytest.raises(ValueError, match=r"execute joint\+gripper action dim"):
        adapter.execute([0.0] * 7)  # 7 != 缺省 joint+gripper 14
    assert http.posts == []

    action = np.arange(14, dtype=np.float64)
    adapter.execute(action)
    adapter.rollout(action)

    expected = action.tolist()
    assert adapter.executed == [expected]
    assert adapter.rollout_calls == 1
    assert http.posts == [
        (
            PATH_EXECUTE,
            {FIELD_ACTION: expected, FIELD_LAYOUT: "joint+gripper", FIELD_ARMS: ["left", "right"]},
        ),
        (
            PATH_ROLLOUT,
            {FIELD_ACTION: expected, FIELD_LAYOUT: "joint+gripper", FIELD_ARMS: ["left", "right"]},
        ),
    ]


def test_action_space_enum_is_accepted_as_layout():
    http = _FakeHttp()
    adapter = _adapter(http)

    adapter.execute(np.zeros(12), layout=ActionSpace.JOINT)

    assert http.posts[-1] == (
        PATH_EXECUTE,
        {FIELD_ACTION: [0.0] * 12, FIELD_LAYOUT: "joint", FIELD_ARMS: ["left", "right"]},
    )


def test_control_and_capture_commands_forward():
    http = _FakeHttp()
    adapter = _adapter(http)

    adapter.reset()
    adapter.set_teleop(True)
    adapter.start_capture()
    adapter.end_capture()
    adapter.safe_stop()

    assert adapter.reset_calls == 1
    assert adapter.teleop_enabled is True
    assert adapter.safe_stop_calls == 1
    assert http.posts == [
        (PATH_RESET, None),
        (PATH_TELEOP, {FIELD_TELEOP_ENABLED: True}),
        (PATH_CAPTURE_START, None),
        (PATH_CAPTURE_END, None),
        (PATH_SAFE_STOP, None),
    ]


def test_health_and_capture_status():
    http = _FakeHttp(
        {
            "/v1/health": {"ok": True, "detail": "", "control_hz": 30.0, "measured_hz": 29.8},
            "/v1/capture/status": {
                "running": True,
                "meta": {"operator": "Yu", "task_name": "put bowls", "description": "demo"},
                "data_dir": "/data/task",
                "head_skip": {"skipped": 2},
                "recording": {"phase": "recording", "dropped": {}},
            },
        }
    )
    adapter = _adapter(http)

    health = adapter.health()
    assert health.ok is True
    assert health.control_hz == 30.0  # 名义控制频率（robot env HZ）
    assert health.measured_hz == 29.8  # 实测控制线程帧率
    assert adapter.running is True
    capture = adapter.capture_status()
    assert capture is not None
    assert capture.running is True
    assert capture.meta == {"operator": "Yu", "task_name": "put bowls", "description": "demo"}
    assert capture.data_dir == "/data/task"
    assert capture.head_skip == {"skipped": 2}
    assert capture.recording == {"phase": "recording", "dropped": {}}


def test_observe_returns_none_until_first_frame(monkeypatch):
    class _Reader:
        def __init__(self, name):
            assert name == "dual_piper_obs"

        def read(self):
            return None

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    assert DualPiperAdapter().observe() is None


def test_observe_builds_edge_observation(monkeypatch):
    images = [np.full((8, 8, 3), channel, dtype=np.uint8) for channel in (40, 80, 120)]

    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            return {
                "qpos": _state_vector(np.arange(12, dtype=np.float64), _GRIPPER),
                "action": _state_vector(np.arange(12, dtype=np.float64) + 100, _GRIPPER),
                "pose": _VALID_DUAL_ARM_POSE.astype(np.float64),
                "images": images,
            }

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    obs = DualPiperAdapter().observe()

    assert obs is not None
    assert obs[KEY_QPOS].dtype == np.float32
    assert obs[KEY_ACTION].dtype == np.float32
    assert obs[KEY_QPOS].shape == (14,)  # 每臂「值 6 + 夹爪 1」× 2 臂
    # action 取 SHM 里进程侧的实际执行向量，而不是 qpos 副本。
    assert np.array_equal(obs[KEY_ACTION], _state_vector(np.arange(12, dtype=np.float32) + 100, _GRIPPER))
    assert np.array_equal(obs[KEY_POSE], _VALID_DUAL_ARM_POSE)
    for name in ("cam_head", "cam_left_wrist", "cam_right_wrist"):
        encoded = obs[f"{CAMERA_PREFIX}{name}"]
        assert isinstance(encoded, bytes)
        assert cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8), cv2.IMREAD_COLOR) is not None


def test_observe_crops_qpos_and_action_to_enabled_right_arm(monkeypatch):
    """单臂配置必须以同一每臂 7 维口径裁剪状态与实际执行向量。"""
    qpos = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)
    action = _state_vector(np.arange(12, dtype=np.float64) + 100, (0.2, 0.9))
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.ObsShmReader",
        _pose_reader(_VALID_DUAL_ARM_POSE, 12, qpos=qpos, action=action),
    )
    adapter = DualPiperAdapter()
    adapter.configure(enabled_arms=["right"])

    obs = adapter.observe()

    assert obs is not None
    np.testing.assert_array_equal(obs[KEY_QPOS], qpos[7:14])
    np.testing.assert_array_equal(obs[KEY_ACTION], action[7:14])


def test_observe_exposes_depth_as_uint16_observation(monkeypatch):
    """SHM 深度区只作为在线观测透传，不做 JPEG 编码。"""
    depth = np.full((8, 8), 1234, dtype=np.uint16)

    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            state = _state_vector(np.arange(12), _GRIPPER)
            return {
                "qpos": state,
                "action": state,
                "pose": _VALID_DUAL_ARM_POSE,
                "images": [np.zeros((8, 8, 3), dtype=np.uint8) for _ in range(3)],
                "depths": [depth.copy() for _ in range(3)],
            }

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    observation = DualPiperAdapter().observe()

    assert observation is not None
    for name in DualPiperAdapter.DEPTH_CAMERAS:
        np.testing.assert_array_equal(observation[f"{DEPTH_PREFIX}{name}"], depth)


def test_observe_maps_runtime_aligned_depth_subset_in_machine_order(monkeypatch):
    depth = np.full((8, 8), 4321, dtype=np.uint16)

    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            state = _state_vector(np.arange(12), _GRIPPER)
            return {
                "qpos": state,
                "action": state,
                "pose": _VALID_DUAL_ARM_POSE,
                "images": [np.zeros((8, 8, 3), dtype=np.uint8) for _ in range(3)],
                "depths": [depth.copy()],
            }

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    adapter = DualPiperAdapter(
        observation_keys=[
            KEY_QPOS,
            KEY_ACTION,
            *(f"{CAMERA_PREFIX}{name}" for name in DualPiperAdapter.IMAGES),
            f"{DEPTH_PREFIX}cam_right_wrist",
        ]
    )

    observation = adapter.observe()

    assert observation is not None
    np.testing.assert_array_equal(observation[f"{DEPTH_PREFIX}cam_right_wrist"], depth)
    assert f"{DEPTH_PREFIX}cam_head" not in observation
    assert f"{DEPTH_PREFIX}cam_left_wrist" not in observation


@pytest.mark.parametrize(("field", "width"), [("qpos", 7), ("action", 15)])
def test_observe_drops_frame_with_arm_segment_width_mismatch(monkeypatch, field, width):
    """状态向量过短或带尾部时丢弃整帧，不把异常形状伪装成合法裁剪结果。"""
    values = np.arange(width, dtype=np.float64)
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.ObsShmReader",
        _pose_reader(_VALID_DUAL_ARM_POSE, len(_VALID_DUAL_ARM_POSE), **{field: values}),
    )

    assert DualPiperAdapter().observe() is None


def test_observe_drops_pose_with_arm_segment_width_mismatch(monkeypatch):
    """可选位姿形状错误时只丢该键，状态与动作仍保持可用。"""
    pose = np.arange(6, dtype=np.float64)
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.ObsShmReader",
        _pose_reader(pose, len(pose)),
    )

    obs = DualPiperAdapter().observe()

    assert obs is not None and KEY_POSE not in obs
    assert KEY_QPOS in obs and KEY_ACTION in obs


@pytest.mark.parametrize(
    ("frame_key", "observation_key", "value"),
    [
        ("pose", KEY_POSE, "not-a-pose"),
        ("pose", KEY_POSE, np.zeros((2, 6), dtype=np.float64)),
        ("pose_target", KEY_POSE_TARGET, [[0.0] * 6, [0.0] * 5]),
    ],
)
def test_observe_drops_malformed_optional_pose_without_dropping_frame(monkeypatch, frame_key, observation_key, value):
    """非数值、不规则或非一维位姿只丢对应可选键，不中断有效状态帧。"""
    valid_state = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)

    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            return {
                "qpos": valid_state,
                "action": valid_state,
                "pose": _VALID_DUAL_ARM_POSE,
                frame_key: value,
                "images": [np.full((8, 8, 3), 40, dtype=np.uint8) for _ in range(3)],
            }

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)

    obs = DualPiperAdapter().observe()

    assert obs is not None and observation_key not in obs
    assert KEY_QPOS in obs and KEY_ACTION in obs


def _pose_reader(pose, pose_dim, images=None, *, qpos=None, action=None):
    """假 ObsShmReader：带 header 的 pose_dim 与可选位姿区（模拟机器人是否上位姿区）。"""
    payload = {
        "qpos": _state_vector(np.arange(12, dtype=np.float64), _GRIPPER) if qpos is None else qpos,
        "action": _state_vector(np.arange(12, dtype=np.float64), _GRIPPER) if action is None else action,
        "images": images or [np.full((8, 8, 3), 40, dtype=np.uint8) for _ in range(3)],
    }
    if pose is not None:
        payload["pose"] = np.asarray(pose, dtype=np.float64)

    class _Reader:
        def __init__(self, name):
            self.pose_dim = pose_dim  # header 里声明的布局（观察量，不决定能力）

        def read(self):
            return payload

        def close(self):
            pass

    return _Reader


@pytest.mark.parametrize("bad_key", ["qpos", "action"])
def test_observe_drops_frame_with_non_finite_state(monkeypatch, bad_key):
    values = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)
    bad = values.copy()
    bad[6] = np.nan
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.ObsShmReader",
        _pose_reader(np.zeros(12), 12, **{bad_key: bad}),
    )

    assert DualPiperAdapter().observe() is None


def test_state_warning_is_suppressed_then_rearmed_after_recovery(monkeypatch):
    valid = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)
    bad = valid.copy()
    bad[0] = np.nan
    frames = [bad, bad, valid, bad]

    class _Reader:
        def __init__(self, name):
            self._index = 0

        def read(self):
            qpos = frames[self._index]
            self._index += 1
            return {
                "qpos": qpos,
                "action": valid,
                "pose": _VALID_DUAL_ARM_POSE,
                "images": [np.full((8, 8, 3), 40, dtype=np.uint8) for _ in range(3)],
            }

        def close(self):
            pass

    messages = []
    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.debug_print",
        lambda *args: messages.append(args),
    )
    adapter = DualPiperAdapter()

    assert adapter.observe() is None
    assert adapter.observation_dropped is True
    assert adapter.observe() is None
    assert adapter.observation_dropped is True
    assert adapter.observe() is not None
    assert adapter.observation_dropped is False  # 恢复有效帧后清除丢弃标记
    assert adapter.observe() is None
    assert adapter.observation_dropped is True
    assert len(messages) == 2
    assert all("observation frame dropped" in args[1] for args in messages)


def test_observation_dropped_persists_through_missing_frame_until_valid(monkeypatch):
    """丢帧标记保持到新的完整有效帧：中间的「无新帧」不能把旧帧重新暴露给预览。"""
    valid = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)
    bad = valid.copy()
    bad[0] = np.nan

    def _frame(qpos):
        return {
            "qpos": qpos,
            "action": valid,
            "pose": _VALID_DUAL_ARM_POSE,
            "images": [np.full((8, 8, 3), 40, dtype=np.uint8) for _ in range(3)],
        }

    class _Reader:
        def __init__(self, name):
            self._frames = [_frame(bad), None, _frame(valid)]
            self._index = 0

        def read(self):
            frame = self._frames[self._index]
            self._index += 1
            return frame

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.debug_print", lambda *args: None)
    adapter = DualPiperAdapter()

    assert adapter.observe() is None
    assert adapter.observation_dropped is True  # 坏帧：整帧丢弃
    assert adapter.observe() is None  # 无新帧（陈旧 / 撕裂）
    assert adapter.observation_dropped is True  # 无新帧不清除丢帧标记（不重新暴露旧帧）
    assert adapter.observe() is not None
    assert adapter.observation_dropped is False  # 完整有效帧才清除


def test_pose_warning_is_suppressed_then_rearmed_after_recovery(monkeypatch):
    valid = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)
    bad_target = _VALID_DUAL_ARM_POSE.copy()
    bad_target[0] = np.nan
    targets = [bad_target, bad_target, _VALID_DUAL_ARM_POSE, bad_target]

    class _Reader:
        def __init__(self, name):
            self._index = 0

        def read(self):
            target = targets[self._index]
            self._index += 1
            return {
                "qpos": valid,
                "action": valid,
                "pose": _VALID_DUAL_ARM_POSE,
                "pose_target": target,
                "images": [np.full((8, 8, 3), 40, dtype=np.uint8) for _ in range(3)],
            }

        def close(self):
            pass

    messages = []
    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.debug_print",
        lambda *args: messages.append(args),
    )
    adapter = DualPiperAdapter()

    assert all(adapter.observe() is not None for _ in targets)
    assert len(messages) == 2
    assert all(KEY_POSE_TARGET in args[1] for args in messages)


@pytest.mark.parametrize("bad_key", ["qpos", "action"])
def test_observe_rejects_oversized_state_without_truncating(monkeypatch, bad_key):
    values = _state_vector(np.arange(12, dtype=np.float64), _GRIPPER)
    oversized = np.append(values, 99.0)
    monkeypatch.setattr(
        "motrix_edge.adapter.http_shm_adapter.ObsShmReader",
        _pose_reader(np.zeros(12), 12, **{bad_key: oversized}),
    )

    assert DualPiperAdapter().observe() is None


def test_observe_drops_pose_with_wrong_units(monkeypatch):
    bad = np.array([123456, -78901, 5000, 0, 0, 0, 1, 2, 3, 0, 0, 0], dtype=float)
    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _pose_reader(bad, 12))
    obs = DualPiperAdapter().observe()

    assert obs is not None and KEY_POSE not in obs


def test_pose_dim_is_declared_not_probed(monkeypatch):
    """位姿能力由**声明**给出（不随 header 漂移）：每臂 6 维、双臂 12 维、观测键里有 pose。"""
    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _pose_reader(None, 12))
    adapter = DualPiperAdapter()
    adapter.observe()

    assert adapter.effective_pose_dim_per_arm() == 6
    assert adapter.pose_dim == 12
    assert KEY_POSE in adapter.capabilities.observation_keys
    assert DualPiperAdapter().effective_pose_dim_per_arm() == 6  # 未 attach 同理


def test_observe_keeps_valid_end_effector_pose(monkeypatch):
    """机器人上报合理位姿（米 / 弧度）→ 按启用臂切片透传（笛卡尔原语与 settle 靠它）。"""
    pose = np.array([0.3, -0.1, 0.25, 0.0, 0.0, 0.2, 0.3, 0.1, 0.25, 0.0, 0.0, -0.2])
    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _pose_reader(pose, 12))
    obs = DualPiperAdapter().observe()

    assert obs is not None and KEY_POSE in obs
    assert np.allclose(obs[KEY_POSE], pose.astype(np.float32))


def test_pose_frame_declares_flange():
    """读（位姿观测）与写（笛卡尔目标）必须同系：dual piper 声明 flange，供上游判断语义。"""
    assert DualPiperAdapter.POSE_FRAME == "flange"


def test_pose_layout_is_advertised_and_forwarded():
    """五个空间都已接入：宣称 joint / joint_delta / pose / pose_delta / gripper，且 body 带 ``layout``。

    joint / joint_delta / pose / pose_delta 扁平维度相同，漏传就是静默误解释。
    """
    http = _FakeHttp()
    adapter = _adapter(http)
    assert adapter.capabilities.action_spaces == ["joint", "joint_delta", "pose", "pose_delta", "gripper"]
    assert adapter.normalize_action_space("pose") is ActionSpace.POSE

    action = np.arange(12, dtype=np.float64)
    adapter.rollout(action, layout="pose")
    adapter.execute(action, layout="pose")

    assert http.posts == [
        (
            PATH_ROLLOUT,
            {FIELD_ACTION: action.tolist(), FIELD_LAYOUT: "pose", FIELD_ARMS: ["left", "right"]},
        ),
        (
            PATH_EXECUTE,
            {FIELD_ACTION: action.tolist(), FIELD_LAYOUT: "pose", FIELD_ARMS: ["left", "right"]},
        ),
    ]


def test_joint_delta_layout_is_forwarded_without_home_expansion():
    """``joint_delta`` 是关节段的非法向增量：按请求 arm 作用域原样转发，不按 HOME 展开。"""
    http = _FakeHttp()
    adapter = _adapter(http)
    action = np.arange(6, dtype=np.float64)

    adapter.rollout(action, layout="joint_delta", arms=["right"])

    assert http.posts == [
        (
            PATH_ROLLOUT,
            {FIELD_ACTION: action.tolist(), FIELD_LAYOUT: "joint_delta", FIELD_ARMS: ["right"]},
        ),
    ]


@pytest.mark.parametrize("operation", ["execute", "rollout"])
@pytest.mark.parametrize("layout", ["pose", "pose_delta"])
def test_dual_alicia_forwards_cartesian_layouts(operation, layout):
    """Alicia 主手不改变 Piper 从臂的笛卡尔执行能力。"""
    http = _FakeHttp()
    adapter = DualAliciaPiperAdapter()
    adapter._http = http

    getattr(adapter, operation)(np.zeros(12), layout=layout)
    assert len(http.posts) == 1
    assert http.posts[0][1][FIELD_LAYOUT] == layout


def test_dual_alicia_capabilities_advertise_pose_target():
    """目标位姿区与共享 Piper 执行层一致。"""
    keys = DualAliciaPiperAdapter().capabilities.observation_keys

    assert KEY_POSE in keys
    assert KEY_POSE_TARGET in keys


def test_gripper_layout_is_forwarded():
    """夹爪布局：每臂 1 维，同样带 layout 下发（机器人只写夹爪段）。"""
    http = _FakeHttp()
    adapter = _adapter(http)

    adapter.execute(np.array([0.2, 0.9]), layout="gripper")

    assert http.posts == [
        (
            PATH_EXECUTE,
            {FIELD_ACTION: [0.2, 0.9], FIELD_LAYOUT: "gripper", FIELD_ARMS: ["left", "right"]},
        )
    ]


def test_executor_action_group_respects_enabled_arms():
    adapter = _adapter(_FakeHttp())
    adapter.configure(enabled_arms=["right"])
    action = {"executor": "arm/right", "layout": "joint+gripper", "values": [0.0] * 6 + [1.0]}

    assert adapter.rollout_actions([action]) is True
    assert adapter._http.posts[-1][1] == {"actions": [action]}
    with pytest.raises(ValueError, match="disabled by enabled_arms"):
        adapter.rollout_actions([{"executor": "arm/left", "layout": "joint+gripper", "values": [0.0] * 6 + [1.0]}])
    with pytest.raises(ValueError, match="reserved.*not implemented"):
        adapter.rollout_actions([{"executor": "base", "layout": "twist", "values": [0.3, 0.0, 0.2]}])


def test_motion_revision_advances_only_after_successful_commit():
    adapter = _adapter()
    action = [{"executor": "arm/left", "layout": "joint", "values": [0.1] * 6}]
    assert adapter.motion_revision == 0
    assert adapter.rollout_actions(action) is True
    assert adapter.motion_revision == adapter.caller_motion_revision() == 1

    class RefusingHttp(_FakeHttp):
        def post(self, url, json=None):
            self.posts.append((url, json))
            return _Response(status_code=409)

    adapter._http = RefusingHttp()
    assert adapter.rollout_actions(action) is False
    assert adapter.motion_revision == 1
    adapter._http = _FakeHttp()
    adapter.execute_actions(action)
    assert adapter.motion_revision == adapter.caller_motion_revision() == 2


def test_pose_requires_all_arms_enabled():
    """臂裁剪下位姿动作被拒：未启用臂用 ``HOME['joint']``（关节值）填充，不能当位姿下发。"""
    http = _FakeHttp()
    adapter = _adapter(http)
    adapter.configure(enabled_arms=["right"])

    with pytest.raises(ValueError, match="requires all arms"):
        adapter.rollout(np.zeros(adapter.action_dims["pose"]), layout="pose")
    with pytest.raises(ValueError, match="requires all arms"):
        adapter.execute(np.zeros(adapter.action_dims["pose"]), layout="pose")
    assert http.posts == []  # 守卫在发送之前


def test_observe_rejects_camera_count_mismatch(monkeypatch):
    """进程侧相机路数 ≠ 类常量 IMAGES 时显式报错（而不是静默少一路相机）。"""
    images = [np.full((8, 8, 3), 40, dtype=np.uint8) for _ in range(2)]  # 进程少一路

    class _Reader:
        def __init__(self, name):
            pass

        def read(self):
            return {
                "qpos": _state_vector(np.arange(12, dtype=np.float64), _GRIPPER),
                "action": _state_vector(np.arange(12, dtype=np.float64), _GRIPPER),
                "images": images,
            }

        def close(self):
            pass

    monkeypatch.setattr("motrix_edge.adapter.http_shm_adapter.ObsShmReader", _Reader)
    with pytest.raises(ValueError):
        DualPiperAdapter().observe()


def test_release_closes_local_resources():
    class _Shm:
        closed = False

        def close(self):
            self.closed = True

    http = _FakeHttp()
    shm = _Shm()
    adapter = _adapter(http)
    adapter._shm = shm

    adapter.release()

    assert shm.closed is True
    assert http.closed is True
    assert adapter._shm is None
    assert adapter._http is None
