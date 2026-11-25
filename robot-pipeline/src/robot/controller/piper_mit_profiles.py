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

"""Piper MIT profile 的配置解析与安全校验。"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from math import isfinite
from numbers import Real

MIT_JOINT_COUNT = 6
MIT_FIELDS = ("vel_ref", "kp", "kd", "t_ref")
_MIT_FIELDS = frozenset(MIT_FIELDS)


@dataclass(frozen=True, slots=True)
class MitJointParams:
    """单关节 MIT 参数；数值均有限，且 P/D 增益非负。"""

    vel_ref: float
    kp: float
    kd: float
    t_ref: float

    def as_dict(self) -> dict[str, float]:
        """逐关节参数的普通字典，供 episode 控制快照落盘。"""
        return {field: getattr(self, field) for field in MIT_FIELDS}


@dataclass(frozen=True, slots=True)
class MitProfile:
    """启动时解析完成的 MIT 档案；名称与最终参数一起保留，便于复现实验。"""

    name: str
    joints: tuple[MitJointParams, ...]

    def params(self) -> list[dict[str, float]]:
        """六关节最终值，供 episode 控制快照落盘。"""
        return [joint.as_dict() for joint in self.joints]


# MIT 位置环缺省参数：**只有 P/D**（``kp`` / ``kd``），``t_ref = 0`` = **无力矩前馈**、
# ``vel_ref = 0`` ——档案自身不补重力 / 科氏 / 摩擦，也不做力控；仅在重力参数未装载、全零占位
# 或异常降级为 ``t_ff = 0`` 时，关节才会停在 ``τ_gravity / kp`` 附近的平衡点。上位任何
# 「到位」判定（edge 的 ``settle`` / RPent 的 ``reached``）都得按**实测稳态误差**设容差。
# 自定义 profile 可改这些值；上面这条平衡点描述只在 ``default``（或其数值等价档案）下成立。
DEFAULT_MIT_PROFILE = MitProfile(
    name="default",
    joints=(
        MitJointParams(vel_ref=0.0, kp=6.0, kd=0.8, t_ref=0.0),
        MitJointParams(vel_ref=0.0, kp=4.0, kd=1.0, t_ref=0.0),
        MitJointParams(vel_ref=0.0, kp=6.0, kd=0.9, t_ref=0.0),
        MitJointParams(vel_ref=0.0, kp=3.0, kd=0.5, t_ref=0.0),
        MitJointParams(vel_ref=0.0, kp=3.0, kd=0.5, t_ref=0.0),
        MitJointParams(vel_ref=0.0, kp=2.0, kd=0.4, t_ref=0.0),
    ),
)


def _normalize_mit_profile(name: str, value: object) -> MitProfile:
    """把一个六关节 profile 转成不可变对象，并拒绝危险或含糊的数值。"""
    if not isinstance(value, list) or len(value) != MIT_JOINT_COUNT:
        raise ValueError(f"MIT profile {name!r} must contain exactly {MIT_JOINT_COUNT} parameter mappings")

    profile = []
    for index, item in enumerate(value):
        if not isinstance(item, Mapping) or set(item) != _MIT_FIELDS:
            raise ValueError(f"MIT profile {name!r} joint {index + 1} must contain exactly {sorted(_MIT_FIELDS)}")
        if any(isinstance(item[field], bool) for field in _MIT_FIELDS):
            raise ValueError(f"MIT profile {name!r} joint {index + 1} parameters must be numeric, not boolean")
        # 只接受数值类型：``float("2.0")`` 会把带引号的字符串静默转成合法增益，与「拒绝非数值」冲突。
        if any(not isinstance(item[field], Real) for field in _MIT_FIELDS):
            raise ValueError(f"MIT profile {name!r} joint {index + 1} parameters must be numeric (int or float)")
        try:
            params = MitJointParams(**{field: float(item[field]) for field in MIT_FIELDS})
        except (OverflowError, TypeError, ValueError) as exc:
            raise ValueError(f"MIT profile {name!r} joint {index + 1} parameters must be numeric") from exc
        if not all(isfinite(param) for param in (params.vel_ref, params.kp, params.kd, params.t_ref)):
            raise ValueError(f"MIT profile {name!r} joint {index + 1} parameters must be finite")
        if params.kp < 0 or params.kd < 0:
            raise ValueError(f"MIT profile {name!r} joint {index + 1} kp/kd must be non-negative")
        profile.append(params)
    return MitProfile(name=name, joints=tuple(profile))


def resolve_mit_profiles(robot_config: Mapping[str, object], arm_names: Sequence[str]) -> dict[str, MitProfile]:
    """解析 ``robot.mit``，返回每个执行臂选中的 profile；配置错误立即失败。"""
    raw_config = robot_config.get("mit", {})
    if raw_config is None:
        raw_config = {}
    if not isinstance(raw_config, Mapping):
        raise ValueError("robot.mit must be a mapping")
    unknown_config = sorted(set(raw_config) - {"profile", "profiles"}, key=str)
    if unknown_config:
        raise ValueError(f"robot.mit has unknown keys {unknown_config}")

    raw_profiles = raw_config.get("profiles", {})
    if raw_profiles is None:
        raw_profiles = {}
    if not isinstance(raw_profiles, Mapping):
        raise ValueError("robot.mit.profiles must be a mapping")

    profiles = {"default": DEFAULT_MIT_PROFILE}
    for raw_name, raw_profile in raw_profiles.items():
        if not isinstance(raw_name, str) or not raw_name.strip() or raw_name != raw_name.strip():
            raise ValueError("robot.mit.profiles names must be non-empty strings")
        if raw_name == "default":
            raise ValueError("robot.mit.profiles cannot override the reserved 'default' profile")
        profiles[raw_name] = _normalize_mit_profile(raw_name, raw_profile)

    arms = tuple(arm_names)
    selection = raw_config.get("profile", "default")
    if isinstance(selection, str):
        selected = dict.fromkeys(arms, selection)
    elif isinstance(selection, Mapping):
        missing = [arm for arm in arms if arm not in selection]
        unknown = [key for key in selection if key not in arms]
        if missing or unknown:
            raise ValueError(
                f"robot.mit.profile arm mapping must match {list(arms)} exactly; missing={missing}, unknown={unknown}"
            )
        selected = {arm: selection[arm] for arm in arms}
    else:
        raise ValueError("robot.mit.profile must be a profile name or an exact arm-to-profile mapping")

    resolved = {}
    for arm, raw_name in selected.items():
        if not isinstance(raw_name, str) or not raw_name.strip() or raw_name != raw_name.strip():
            raise ValueError(f"robot.mit.profile[{arm!r}] must be a non-empty profile name")
        if raw_name not in profiles:
            raise ValueError(f"Unknown MIT profile {raw_name!r} for arm {arm!r}; available: {sorted(profiles)}")
        resolved[arm] = profiles[raw_name]
    return resolved


__all__ = [
    "DEFAULT_MIT_PROFILE",
    "MIT_FIELDS",
    "MitJointParams",
    "MitProfile",
    "resolve_mit_profiles",
]
