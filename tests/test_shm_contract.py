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

"""共享内存观测契约测试（真实 /dev/shm）—— 陈旧检测与写者重启后重新 attach。

覆盖：正常读帧（qpos 状态向量 + action 实际执行向量 + images）、写者停更时
**不返回冻结帧**、旧段 unlink 后同名重建时 reader 自动重新 attach、实测 / 目标位姿区分别由
``pose_dim`` / ``pose_target_dim`` 控制、版本不符拒绝 attach。
"""

import time
import uuid

import numpy as np
import pytest

from motrix_edge.adapter.shm_contract import ObsShmReader, ObsShmWriter

_IMAGE_SIZE = (4, 3)  # (width, height)
_IMAGE_COUNT = 1
_QPOS_DIM = 2
_ACTION_DIM = 2
_POSE_DIM = 6  # 位姿区（双臂量级）；0 = 本机不提供位姿
_EXPECTED_VERSION = 8
_STALE = 0.05  # 测试用陈旧阈值（秒）


def _new_name() -> str:
    return f"mtox_{uuid.uuid4().hex[:8]}"


def _write(writer: ObsShmWriter, value: int, action: int | None = None) -> None:
    """写一帧：qpos / action / 图像都可辨识（action 缺省 = qpos）。"""
    writer.write(
        np.full(_QPOS_DIM, value, dtype="<f8"),
        np.full(_ACTION_DIM, value if action is None else action, dtype="<f8"),
        [np.full((_IMAGE_SIZE[1], _IMAGE_SIZE[0], 3), value, dtype="<u1")],
    )


def _make_writer(name: str, pose_dim: int = 0, pose_target_dim: int = 0) -> ObsShmWriter:
    return ObsShmWriter(
        name=name,
        image_count=_IMAGE_COUNT,
        image_size=_IMAGE_SIZE,
        qpos_dim=_QPOS_DIM,
        action_dim=_ACTION_DIM,
        pose_dim=pose_dim,
        pose_target_dim=pose_target_dim,
    )


def test_pose_region_roundtrip():
    """pose_dim > 0：读者拿到实测位姿与**目标位姿**（与 qpos / action 同一帧）。"""
    name = _new_name()
    writer = _make_writer(name, pose_dim=_POSE_DIM, pose_target_dim=_POSE_DIM)
    reader = ObsShmReader(name)
    try:
        assert reader.pose_dim == _POSE_DIM
        assert reader.pose_target_dim == _POSE_DIM
        writer.write(
            np.full(_QPOS_DIM, 1, dtype="<f8"),
            np.full(_ACTION_DIM, 2, dtype="<f8"),
            [np.zeros((_IMAGE_SIZE[1], _IMAGE_SIZE[0], 3), dtype="<u1")],
            pose=np.arange(_POSE_DIM, dtype="<f8"),
            pose_target=np.arange(_POSE_DIM, dtype="<f8") + 10.0,
        )
        frame = reader.read()
        assert frame is not None
        assert frame["pose"].tolist() == [0, 1, 2, 3, 4, 5]
        assert frame["pose_target"].tolist() == [10, 11, 12, 13, 14, 15]
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_joint_target_is_distinct_from_limited_action():
    name = _new_name()
    writer = ObsShmWriter(
        name=name,
        image_count=0,
        image_size=_IMAGE_SIZE,
        qpos_dim=_QPOS_DIM,
        action_dim=_ACTION_DIM,
        joint_target_dim=_QPOS_DIM,
    )
    reader = ObsShmReader(name)
    try:
        writer.write(
            np.zeros(_QPOS_DIM),
            np.full(_ACTION_DIM, 0.05),
            [],
            joint_target=np.full(_QPOS_DIM, 1.0),
        )
        frame = reader.read()
        assert frame is not None
        np.testing.assert_array_equal(frame["action"], np.full(_ACTION_DIM, 0.05))
        np.testing.assert_array_equal(frame["joint_target"], np.full(_QPOS_DIM, 1.0))
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_depth_region_roundtrip_is_optional():
    """深度区开启时透传 uint16；默认 writer 不创建深度区。"""
    name = _new_name()
    writer = ObsShmWriter(
        name=name,
        image_count=_IMAGE_COUNT,
        image_size=_IMAGE_SIZE,
        qpos_dim=_QPOS_DIM,
        action_dim=_ACTION_DIM,
        depth_count=1,
    )
    reader = ObsShmReader(name)
    try:
        depth = np.arange(_IMAGE_SIZE[0] * _IMAGE_SIZE[1], dtype=np.uint16).reshape(_IMAGE_SIZE[1], _IMAGE_SIZE[0])
        writer.write(
            np.zeros(_QPOS_DIM),
            np.zeros(_ACTION_DIM),
            [np.zeros((_IMAGE_SIZE[1], _IMAGE_SIZE[0], 3), dtype=np.uint8)],
            depths=[depth],
        )
        frame = reader.read()
        assert frame is not None
        assert reader.depth_count == 1
        np.testing.assert_array_equal(frame["depths"][0], depth)
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_missing_pose_is_marked_invalid_in_current_frame():
    """位姿缺失不能沿用上一帧；当前帧对应区域必须显式为 NaN。"""
    name = _new_name()
    writer = _make_writer(name, pose_dim=_POSE_DIM, pose_target_dim=_POSE_DIM)
    reader = ObsShmReader(name)
    try:
        images = [np.zeros((_IMAGE_SIZE[1], _IMAGE_SIZE[0], 3), dtype="<u1")]
        writer.write(np.zeros(_QPOS_DIM), np.zeros(_ACTION_DIM), images, np.ones(_POSE_DIM), np.ones(_POSE_DIM))
        writer.write(np.zeros(_QPOS_DIM), np.zeros(_ACTION_DIM), images, pose=None, pose_target=None)
        frame = reader.read()
        assert frame is not None
        assert np.isnan(frame["pose"]).all()
        assert np.isnan(frame["pose_target"]).all()
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_pose_dim_zero_keeps_no_pose_region():
    """pose_dim = 0：不占位姿区，读数不含 ``pose`` / ``pose_target`` 键（本机不提供位姿）。"""
    name = _new_name()
    writer = _make_writer(name)
    reader = ObsShmReader(name)
    try:
        assert reader.pose_dim == 0 and reader.pose_target_dim == 0
        _write(writer, 5)
        frame = reader.read()
        assert frame is not None and "pose" not in frame and "pose_target" not in frame
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_measured_pose_without_target_pose_roundtrip():
    """实测位姿与目标位姿是独立能力；无位姿动作的机器人只发布前者。"""
    name = _new_name()
    writer = _make_writer(name, pose_dim=_POSE_DIM, pose_target_dim=0)
    reader = ObsShmReader(name)
    try:
        assert reader.pose_dim == _POSE_DIM and reader.pose_target_dim == 0
        writer.write(
            np.zeros(_QPOS_DIM),
            np.zeros(_ACTION_DIM),
            [np.zeros((_IMAGE_SIZE[1], _IMAGE_SIZE[0], 3), dtype="<u1")],
            pose=np.arange(_POSE_DIM, dtype="<f8"),
        )
        frame = reader.read()
        assert frame is not None
        assert frame["pose"].tolist() == [0, 1, 2, 3, 4, 5]
        assert "pose_target" not in frame
    finally:
        reader.close()
        writer.close()
        writer.unlink()


@pytest.mark.parametrize(
    ("field", "bad_value"),
    [
        ("pose_target_offset", lambda header: int(header["qpos_offset"])),
        ("image_channels", lambda _header: 4),
        ("image_data_size", lambda header: int(header["image_data_size"]) - 1),
    ],
)
def test_reader_rejects_geometry_that_does_not_match_fixed_layout(field, bad_value):
    """区域即使仍在段内可构造，也必须与唯一 v6 几何一致，不能别名或重叠。"""
    name = _new_name()
    writer = _make_writer(name, pose_dim=_POSE_DIM, pose_target_dim=_POSE_DIM)
    try:
        writer._header[field] = bad_value(writer._header)
        with pytest.raises(ValueError, match="bad layout"):
            ObsShmReader(name)
    finally:
        writer.close()
        writer.unlink()


@pytest.mark.parametrize(("qpos_dim", "action_dim"), [(0, 0), (_QPOS_DIM, _ACTION_DIM + 1)])
def test_writer_rejects_invalid_state_vector_dimensions(qpos_dim, action_dim):
    """writer 也必须在建段前落实 qpos/action 正维等宽契约。"""
    with pytest.raises(ValueError, match="qpos/action dimensions"):
        ObsShmWriter(
            name=_new_name(),
            image_count=_IMAGE_COUNT,
            image_size=_IMAGE_SIZE,
            qpos_dim=qpos_dim,
            action_dim=action_dim,
        )


@pytest.mark.parametrize(("pose_dim", "pose_target_dim"), [(0, _POSE_DIM), (_POSE_DIM, 3), (_POSE_DIM, 12)])
def test_writer_rejects_target_pose_dimension_mismatch(pose_dim, pose_target_dim):
    """目标位姿区不存在或与实测位姿等宽，不能发布消费端必然丢弃的布局。"""
    with pytest.raises(ValueError, match="pose target dimension"):
        _make_writer(_new_name(), pose_dim=pose_dim, pose_target_dim=pose_target_dim)


@pytest.mark.parametrize(("qpos_dim", "action_dim"), [(0, 4), (1, 3)])
def test_reader_rejects_non_equal_state_dimensions_even_when_total_size_is_unchanged(qpos_dim, action_dim):
    """伪造维数之和不变、几何仍连续的 header 也不得绕过同维契约。"""
    name = _new_name()
    writer = _make_writer(name)
    try:
        writer._header["qpos_dim"] = qpos_dim
        writer._header["action_dim"] = action_dim
        writer._header["action_offset"] = int(writer._header["qpos_offset"]) + qpos_dim * 8
        with pytest.raises(ValueError, match="bad layout"):
            ObsShmReader(name)
    finally:
        writer.close()
        writer.unlink()


@pytest.mark.parametrize(("pose_dim", "pose_target_dim"), [(0, 12), (4, 8), (8, 4)])
def test_reader_rejects_target_pose_dimension_mismatch_even_when_total_size_is_unchanged(pose_dim, pose_target_dim):
    """伪造位姿区分界但保持总字节数不变，也不得绕过目标/实测等宽契约。"""
    name = _new_name()
    writer = _make_writer(name, pose_dim=_POSE_DIM, pose_target_dim=_POSE_DIM)
    try:
        writer._header["pose_dim"] = pose_dim
        writer._header["pose_target_dim"] = pose_target_dim
        writer._header["pose_target_offset"] = int(writer._header["pose_offset"]) + pose_dim * 8
        with pytest.raises(ValueError, match="bad layout"):
            ObsShmReader(name)
    finally:
        writer.close()
        writer.unlink()


def test_version_mismatch_is_rejected():
    """版本不符（如还在跑旧版机器人进程）→ 拒绝 attach，报错说明需同步升级。"""
    name = _new_name()
    writer = _make_writer(name)
    try:
        assert int(writer._header["version"]) == _EXPECTED_VERSION
        writer._header["version"] = _EXPECTED_VERSION - 1  # 冒充旧版进程写的段
        with pytest.raises(ValueError, match="version"):
            ObsShmReader(name)
        writer._header["version"] = _EXPECTED_VERSION  # 版本回正 → 正常 attach
        reader = ObsShmReader(name)
        reader.close()
    finally:
        writer.close()
        writer.unlink()


def test_read_returns_latest_frame():
    """正常路径：未产出首帧 → None；产出后读到该帧（qpos + 图像）。"""
    name = _new_name()
    writer = _make_writer(name)
    reader = ObsShmReader(name)
    try:
        assert reader.read() is None  # 写者尚未产出第一帧
        _write(writer, 7)
        frame = reader.read()
        assert frame is not None
        assert frame["qpos"].tolist() == [7, 7]
        assert frame["action"].tolist() == [7, 7]
        assert int(frame["images"][0][0, 0, 0]) == 7
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_read_returns_executed_action_not_qpos():
    """action 区独立传输：读到的是进程侧**实际执行动作**，而不是 qpos 的副本。"""
    name = _new_name()
    writer = _make_writer(name)
    reader = ObsShmReader(name)
    try:
        _write(writer, 1, action=9)
        frame = reader.read()
        assert frame is not None
        assert frame["qpos"].tolist() == [1, 1]
        assert frame["action"].tolist() == [9, 9]  # 关键：不是 [1, 1]
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_reader_rejects_frame_while_writer_holds_seqlock():
    """奇数 frame_seq 表示数据区正在覆盖；即使前后 seq 相同也不得返回撕裂帧。"""
    name = _new_name()
    writer = _make_writer(name)
    reader = ObsShmReader(name)
    try:
        _write(writer, 1)
        stable = int(writer._header["frame_seq"])
        assert stable % 2 == 0

        writer._header["frame_seq"] = stable + 1
        writer._qpos[:] = 9  # 模拟只覆盖了一部分新帧
        assert reader.read() is None

        writer._action[:] = 9
        writer._images[:] = 9
        writer._header["timestamp"] = time.time()
        writer._header["frame_seq"] = stable + 2
        frame = reader.read()
        assert frame is not None and frame["qpos"].tolist() == [9, 9]
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_writer_validates_complete_payload_before_opening_seqlock():
    """任一字段形状非法都不得把稳定帧改成奇数或覆盖上一帧的部分区域。"""
    name = _new_name()
    writer = _make_writer(name, pose_dim=_POSE_DIM, pose_target_dim=_POSE_DIM)
    reader = ObsShmReader(name)
    image = np.zeros((_IMAGE_SIZE[1], _IMAGE_SIZE[0], 3), dtype="<u1")
    valid = {
        "qpos": np.ones(_QPOS_DIM),
        "action": np.ones(_ACTION_DIM) * 2,
        "images": [image],
        "pose": np.ones(_POSE_DIM) * 3,
        "pose_target": np.ones(_POSE_DIM) * 4,
    }
    try:
        writer.write(**valid)
        stable = int(writer._header["frame_seq"])
        previous = reader.read()
        assert previous is not None and stable % 2 == 0

        invalid_payloads = [
            {**valid, "qpos": np.zeros(_QPOS_DIM + 1)},
            {**valid, "action": np.zeros(_ACTION_DIM + 1)},
            {**valid, "qpos": np.full(_QPOS_DIM, np.nan)},
            {**valid, "action": np.full(_ACTION_DIM, np.inf)},
            {**valid, "pose": np.zeros(_POSE_DIM - 1)},
            {**valid, "pose_target": np.zeros(_POSE_DIM - 1)},
            {**valid, "pose": np.full(_POSE_DIM, np.nan)},
            {**valid, "pose_target": np.full(_POSE_DIM, np.inf)},
            {**valid, "images": []},
            {**valid, "images": [np.zeros((1, 1, 3), dtype="<u1")]},
            {**valid, "images": [np.zeros(image.shape, dtype=np.float32)]},
            {**valid, "images": [image.tolist()]},
        ]
        for payload in invalid_payloads:
            with pytest.raises(ValueError):
                writer.write(**payload)
            assert int(writer._header["frame_seq"]) == stable
            current = reader.read()
            assert current is not None
            np.testing.assert_array_equal(current["qpos"], previous["qpos"])
            np.testing.assert_array_equal(current["action"], previous["action"])
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_reader_reattaches_after_writer_crashes_with_odd_sequence(monkeypatch):
    """writer 在写入中崩溃留下奇数 seq 时，reader 仍须按陈旧节奏接入重建的新段。"""
    monkeypatch.setattr(ObsShmReader, "STALE_AFTER", _STALE)
    name = _new_name()
    old = _make_writer(name)
    reader = ObsShmReader(name)
    new = None
    try:
        _write(old, 1)
        old._header["frame_seq"] = int(old._header["frame_seq"]) + 1  # 模拟写入中崩溃
        old.close()
        old.unlink()
        new = _make_writer(name)

        time.sleep(_STALE * 2)
        assert reader.read() is None  # 奇数旧段已陈旧 → 本帧触发 reattach
        _write(new, 9)
        frame = reader.read()
        assert frame is not None and frame["qpos"].tolist() == [9, 9]
    finally:
        reader.close()
        if new is not None:
            new.close()
            new.unlink()


def test_reader_reattaches_after_writer_restarts_before_first_frame(monkeypatch):
    """旧 writer 若在首帧前退出，seq=0 的 reader 也必须按陈旧节奏接入新段。"""
    monkeypatch.setattr(ObsShmReader, "STALE_AFTER", _STALE)
    name = _new_name()
    old = _make_writer(name)
    reader = ObsShmReader(name)
    new = None
    try:
        old.close()
        old.unlink()
        new = _make_writer(name)

        time.sleep(_STALE * 2)
        assert reader.read() is None
        _write(new, 9)
        frame = reader.read()
        assert frame is not None and frame["qpos"].tolist() == [9, 9]
    finally:
        reader.close()
        if new is not None:
            new.close()
            new.unlink()


def test_stale_frame_is_not_returned(monkeypatch):
    """写者停更超过阈值：冻结帧不再当实时帧返回（返回 None）。"""
    monkeypatch.setattr(ObsShmReader, "STALE_AFTER", _STALE)
    name = _new_name()
    writer = _make_writer(name)
    reader = ObsShmReader(name)
    try:
        _write(writer, 3)
        assert reader.read() is not None
        time.sleep(_STALE * 2)  # 写者停更（如主循环卡住 / 进程已退出）
        assert reader.read() is None
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_reattaches_after_writer_restart(monkeypatch):
    """写者快速重启（旧段 unlink 后同名重建）：reader 检出陈旧并接到新段，观测不永久冻结。"""
    monkeypatch.setattr(ObsShmReader, "STALE_AFTER", _STALE)
    name = _new_name()
    old = _make_writer(name)
    reader = ObsShmReader(name)
    try:
        _write(old, 1)
        assert reader.read()["qpos"].tolist() == [1, 1]

        # 模拟服务端重启：旧段 close + unlink，再同名重建（adapter 仍映射旧段）
        old.close()
        old.unlink()
        new = _make_writer(name)

        time.sleep(_STALE * 2)
        assert reader.read() is None  # 检出陈旧 → 重新 attach 新段（本帧无观测）
        _write(new, 9)
        frame = reader.read()
        assert frame is not None
        assert frame["qpos"].tolist() == [9, 9]  # 已跟上新段，而不是旧段的冻结值
    finally:
        reader.close()
        new.close()
        new.unlink()


def test_reattach_recovers_after_rebuilt_segment_has_invalid_layout(monkeypatch):
    """重建中的坏 header 不得留下半初始化 reader；后续合法同名段仍可接入。"""
    monkeypatch.setattr(ObsShmReader, "STALE_AFTER", _STALE)
    name = _new_name()
    old = _make_writer(name)
    reader = ObsShmReader(name)
    bad = None
    new = None
    try:
        _write(old, 1)
        old.close()
        old.unlink()
        bad = _make_writer(name)
        bad._header["qpos_dim"] = 1_000_000  # 视图超出共享内存边界

        time.sleep(_STALE * 2)
        assert reader.read() is None
        assert reader._shm is None

        bad.close()
        bad.unlink()
        bad = None
        new = _make_writer(name)
        time.sleep(_STALE * 2)
        assert reader.read() is None  # 本帧完成 reattach
        _write(new, 9)
        frame = reader.read()
        assert frame is not None and frame["qpos"].tolist() == [9, 9]
    finally:
        reader.close()
        if bad is not None:
            bad.close()
            bad.unlink()
        if new is not None:
            new.close()
            new.unlink()
