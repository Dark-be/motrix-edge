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

"""重力动力学模型与运行期前馈（不碰 SDK、不碰硬件，只依赖 NumPy 与共享运动学）。

设计见 ``wiki/design/robot_pipeline_impedance.md``。重力项只对每连杆的「质量 + 一阶质量矩」
（``π_k = (m_k, m_k·c_k)``，4 个参数）线性，所以标定的产出是一小组系数而不是查表：

1. **回归器** :func:`gravity_regressor`：``τ_g(q) = Y(q)·π``，`Y` 由**逐连杆位姿**
   （``kinematics.prefix_transforms(q)``，即 MJCF 正解，与 FK / IK / 限幅同一份模型）推出；
   参数文件记录该 MJCF 的 SHA-256，模型变更后旧标定必须重标；
2. **运行期** :class:`GravityModel` / :class:`GravityCompensator`：``t_ff = α·τ̂_g(q_meas)``，
   带限幅与「任何异常 → 本拍 0」的降级。

为什么悬停不需要额外控制器：MIT 位置环本身就会停住。以 30 Hz 持续重发同一目标时，臂自动停在
``q_ss = q_des - τ_g(q_ss) / k_p``，所以**采样配对的是「实测 q」+「实测 τ」**——稳态点不是指令
点（这正是要量的东西）。

标定位形、判稳、拟合和样本 I/O 位于 :mod:`robot.calibration.gravity`；依赖方向只能是
``calibration → dynamics``。标定期间**不要**开重力前馈（否则采到的是残差力矩）。

⚠️ 本模块**不 import 现场依赖**（pyAgxArm / 控制器）：运动学是惰性导入，以便在没有 SDK 的环境
里被单测直接按路径加载。
"""

from __future__ import annotations

import json
import time
from contextlib import suppress
from numbers import Real
from pathlib import Path

import numpy as np

#: ``t_ff`` 的固件硬限幅：V188 为 12-bit、**全关节 ±16 N·m**（旧版驱动是 1–3 轴 ±32 / 4–6 轴 ±8）。
T_FF_LIMIT_NM = 16.0
#: 标准重力加速度（m/s²）与其基坐标向量（z 轴向上）。
GRAVITY = 9.80665
GRAVITY_VECTOR = np.array([0.0, 0.0, -GRAVITY], dtype=np.float64)

#: 重力模型的参数布局：按**连杆**分组，每连杆 4 个 ``π_k = [m_k, m_k·c_k]``。
#: 连杆 k（0-based，k = 0..5）的坐标系 = ``prefix_transforms(q)[k+1]``——与
#: :meth:`PiperKinematics.jacobian` 取关节轴 / 原点是**同一约定**，所以回归器与雅可比可互校。
#: 惯量张量不进重力项（只出现在动能里），故这里没有它。
PI_PER_LINK = 4
#: 参数总数（6 连杆 × 4）。
N_PARAMS = PI_PER_LINK * 6
#: 缺省参数文件（相对配置目录，见 ``config.resolve_config_file``）：标定产物按机型 / 负载覆盖它。
DEFAULT_PARAMS_RELATIVE = "gravity/piper_6dof.json"
#: 缺省前馈比例 ``α``（标定完成后即全量前馈；现场首跑的逐档验收见 ``verify_gravity.py --alpha``）。
DEFAULT_ALPHA = 1.0
#: 参数文件标识（防止把别的 JSON 当参数装载）。
PARAMS_KIND = "piper_gravity_link_params"

_GRAVITY_KEYS = frozenset({"enabled", "alpha", "t_ff_limit", "params", "arms"})
_GRAVITY_ARM_KEYS = _GRAVITY_KEYS - {"arms"}

_DEFAULT_KINEMATICS = None


def default_kinematics():
    """本模块缺省使用的运动学（惰性单例）：与 FK / IK / 软限位共用同一份 MJCF。

    惰性是为了让本模块能被**按文件路径**导入（单测不需要 ``robot`` 包可导入，也不需要硬件 SDK）。
    """
    global _DEFAULT_KINEMATICS
    if _DEFAULT_KINEMATICS is None:
        from robot.kinematics import PiperKinematics

        _DEFAULT_KINEMATICS = PiperKinematics()
    return _DEFAULT_KINEMATICS


def gravity_regressor(q, kinematics=None) -> np.ndarray:
    """重力回归量 ``Y(q) ∈ ℝ^{6×24}``：``τ_g(q) = Y(q)·π``（``π`` 的排布见 :data:`PI_PER_LINK`）。

    ``Y[j, 4k : 4k+4]`` 是**连杆 k 的 4 个参数**对关节 j 的重力力矩贡献系数；``k < j`` 处为 0
    （关节 j 不驱动近端连杆）。推导（``g`` 为重力加速度向量，``a_j`` / ``o_j`` 为关节 j 的转轴
    与轴上一点，``R_k`` / ``o_k`` 为连杆 k 的坐标系，全部在基座系）：

        τ_g,j = −Σ_{k≥j} [ m_k·(g × a_j)·(o_k − o_j) + (R_kᵀ (g × a_j))·(m_k c_k) ]

    Raises:
        ValueError: ``q`` 维度与运动学不符（由 ``prefix_transforms`` 报出）。
    """
    kinematics = default_kinematics() if kinematics is None else kinematics
    transforms = kinematics.prefix_transforms(q)
    rotations = [transform[:3, :3] for transform in transforms]
    origins = [transform[:3, 3] for transform in transforms]
    regressor = np.zeros((kinematics.DOF, N_PARAMS), dtype=np.float64)
    for joint in range(kinematics.DOF):
        axis = rotations[joint + 1][:, 2]  # 关节 j 的转轴（与 jacobian() 同一取法）
        wrench = np.cross(GRAVITY_VECTOR, axis)
        for link in range(joint, kinematics.DOF):
            column = PI_PER_LINK * link
            regressor[joint, column] = -float(wrench @ (origins[link + 1] - origins[joint + 1]))
            regressor[joint, column + 1 : column + PI_PER_LINK] = -rotations[link + 1].T @ wrench
    return regressor


# ---- 重力模型 τ̂_g(q) = Y(q)·π （阶段 1：拟合产物 → 运行期求值）-------------------------


class GravityModel:
    """重力模型：``τ̂_g(q) = Y(q)·π``（每连杆 4 个参数；**全 0 = 占位**，输出恒为 0）。

    ``π`` 的物理含义是「每连杆的质量 + 一阶质量矩」，**不是**硬件真值——它只在标定采样域内
    保证能重现力矩（超出采样域的外推才是风险，故参数文件里同时记下模型指纹与采样信息）。

    ``is_placeholder`` **只看数值**（全 0 即占位）：手改参数文件却忘改标记时，行为仍与数值一致。
    """

    DOF = 6

    def __init__(self, link_params, *, kinematics=None, source=None, source_name=None):
        params = np.asarray(link_params, dtype=np.float64)
        if params.shape != (self.DOF, PI_PER_LINK):
            raise ValueError(f"link_params must have shape ({self.DOF}, {PI_PER_LINK}), got {params.shape}")
        if not np.all(np.isfinite(params)):
            raise ValueError("link_params contains non-finite values")
        self.params = params.copy()
        self.kinematics = default_kinematics() if kinematics is None else kinematics
        self.source = None if source is None else str(source)
        self.source_name = None if source_name is None else str(source_name)
        self.is_placeholder = bool(np.all(self.params == 0.0))

    def torque(self, q) -> np.ndarray:
        """按关节角求重力前馈力矩（N·m，6 维）——**输入必须是与力矩同拍的实测 q**。"""
        return gravity_regressor(q, self.kinematics) @ self.params.reshape(-1)

    def describe(self) -> str:
        """人读描述（日志 / 报告用）。

        **不报「质量合计」**：秩不足时最小二乘给的是最小范数解，参数值本身不是物理质量，
        报出去只会被误当实测值（有意义的是拟合报告里的秩 / 条件数 / 残差）。
        """
        if self.is_placeholder:
            return "占位参数（全 0）→ t_ff 恒为 0"
        return f"非占位参数（来源 {self.source or '内存'}）"


# ---- 参数文件（标定产物）-----------------------------------------------------------------


def save_gravity_params(path, model, *, extra=None) -> Path:
    """把重力参数写成严格 JSON（含 MJCF 指纹与布局说明）；返回落盘路径。

    Args:
        path: 目标文件（如配置目录下的 ``gravity/piper_6dof.json``）。
        model: :class:`GravityModel`。
        extra: 额外字段（如 ``fit`` 报告 / 机型 / 负载）。
    """
    payload = {
        "version": 2,
        "kind": PARAMS_KIND,
        "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "placeholder": bool(model.is_placeholder),
        "dof": int(model.DOF),
        "layout": "row k = link k+1: [m (kg), m*cx, m*cy, m*cz (kg*m)] in link frame T_0_{k+1}",
        "gravity": float(GRAVITY),
        "model_sha256": str(model.kinematics.model_sha256),
        "link_params": model.params.tolist(),
    }
    payload.update(extra or {})
    return write_strict_json(path, payload)


def load_gravity_params(path, kinematics=None, *, source_name=None) -> GravityModel:
    """读回参数文件 → :class:`GravityModel`。

    Raises:
        FileNotFoundError: 文件不存在（现场提示：先标定再填）。
        ValueError: 文件不是重力参数 / 维度不符 / MJCF 指纹不一致。
    """
    source = Path(path)
    if not source.exists():
        raise FileNotFoundError(f"重力参数文件不存在：{source}（先跑 scripts/fit_gravity.py）")
    payload = json.loads(source.read_text(encoding="utf-8"))
    if not isinstance(payload, dict) or payload.get("kind") != PARAMS_KIND:
        raise ValueError(f"{source}: 不是重力参数文件（kind != {PARAMS_KIND!r}）")
    for key in ("version", "dof"):
        value = payload.get(key)
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"{source}: {key} 必须是整数，实际是 {value!r}")
    if payload["version"] != 2:
        raise ValueError(f"{source}: 不支持的重力参数版本 {payload['version']!r}（请重新拟合）")
    kinematics = default_kinematics() if kinematics is None else kinematics
    if payload["dof"] != int(kinematics.DOF):
        raise ValueError(f"{source}: dof {payload['dof']} != 运动学 {kinematics.DOF}")
    stored_model = payload.get("model_sha256")
    if stored_model != kinematics.model_sha256:
        raise ValueError(f"{source}: MJCF 指纹与当前运动学不一致（模型变更后必须重标）")
    params = payload.get("link_params")
    if params is None:
        raise ValueError(f"{source}: 缺少 link_params")
    return GravityModel(
        params,
        kinematics=kinematics,
        source=source,
        source_name=source.name if source_name is None else source_name,
    )


# ---- 配置解析（同型号可共享默认值，也可逐臂覆盖）------------------------------------------


def resolve_arm_config(section, arm, *, arm_names=None) -> dict:
    """把 ``robot.gravity`` 配置归约成**某个臂**的实际配置：

    ``{...公共键..., arms: {<臂>: {...}}}`` → ``{...公共键..., ...该臂覆盖...}``。

    ``params`` 可写成字符串（同型号 Piper 共用）或
    ``{<臂>: 路径, default: 路径}`` 字典（需要更高精度时逐臂覆盖）。
    """
    if section is not None and not isinstance(section, dict):
        raise ValueError("robot.gravity must be a mapping")
    section = dict(section or {})
    unknown = sorted(set(section) - _GRAVITY_KEYS, key=str)
    if unknown:
        raise ValueError(f"robot.gravity has unknown keys {unknown}")
    arms = section.pop("arms", None)
    if arms is None:
        arms = {}
    if not isinstance(arms, dict):
        raise ValueError("robot.gravity.arms must be a mapping")

    known_arms = None if arm_names is None else tuple(arm_names)
    if known_arms is not None:
        unknown_arms = sorted(set(arms) - set(known_arms), key=str)
        if unknown_arms:
            raise ValueError(f"robot.gravity.arms has unknown arms {unknown_arms}; available: {list(known_arms)}")
    for override_arm, override_value in arms.items():
        if not isinstance(override_value, dict):
            raise ValueError(f"robot.gravity.arms.{override_arm} must be a mapping")
        unknown_override = sorted(set(override_value) - _GRAVITY_ARM_KEYS, key=str)
        if unknown_override:
            raise ValueError(f"robot.gravity.arms.{override_arm} has unknown keys {unknown_override}")

    override = arms.get(arm)
    if override is None:
        override = {}
    if not isinstance(override, dict):
        raise ValueError(f"robot.gravity.arms.{arm} must be a mapping")
    overrides = dict(override)
    merged = {**section, **overrides}
    enabled = merged.get("enabled", True)
    if not isinstance(enabled, bool):
        raise ValueError("robot.gravity.enabled must be a bool")
    merged["enabled"] = enabled
    paths = merged.get("params")
    if isinstance(paths, dict):
        if known_arms is not None:
            unknown_paths = sorted(set(paths) - (set(known_arms) | {"default"}), key=str)
            if unknown_paths:
                raise ValueError(
                    f"robot.gravity.params has unknown arms {unknown_paths}; available: {list(known_arms)} + default"
                )
        if arm in paths:
            merged["params"] = paths[arm]
        elif "default" in paths:
            merged["params"] = paths["default"]
        else:
            raise ValueError(f"robot.gravity.params must define arm {arm!r} or 'default'")
    if "params" in merged and (not isinstance(merged["params"], str) or not merged["params"].strip()):
        raise ValueError(f"robot.gravity.params must be a non-empty path string: {merged['params']!r}")
    for key in ("alpha", "t_ff_limit"):
        if key not in merged:
            continue
        value = merged[key]
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError(f"robot.gravity.{key} 必须是数字（不能是 {type(value).__name__}）：{value!r}")
        normalized = float(value)
        if not np.isfinite(normalized) or normalized < 0:
            raise ValueError(f"robot.gravity.{key} 必须是有限非负数：{value!r}")
        merged[key] = normalized
    return merged


def validate_gravity_config(section, arm_names) -> None:
    """在连接硬件前校验全部执行臂的重力配置；``None`` 表示未配置、保持关闭。"""
    if section is None:
        return
    names = tuple(arm_names)
    if not names or any(not isinstance(name, str) or not name for name in names) or len(set(names)) != len(names):
        raise ValueError(f"gravity arm names must be unique non-empty strings: {names!r}")
    for arm in names:
        resolve_arm_config(section, arm, arm_names=names)


# ---- 运行期前馈（限幅 + 异常降级）--------------------------------------------------------


class GravityCompensator:
    """运行期重力前馈：``t_ff = clip(α · τ̂_g(q_meas), ±limit)``。

    **硬约定：一律降级、绷不中断控制**——停用 / 占位 / ``alpha=0`` / ``limit=0`` /
    读数不可用 / 非有限 / 模型异常，都只记一条
    原因并把本拍前馈置 0（退回纯位置环）。占位参数（全 0）直接短路，连读数都不取。

    ``last_note`` 是「当前状态」而不是历史：每次求值都会刷新（正常时为 ``None``），控制器只在
    它**变化**时告警一条（30 Hz 不会刷屏）。
    """

    def __init__(self, model, *, alpha=DEFAULT_ALPHA, limit=T_FF_LIMIT_NM, enabled=True):
        if not np.isfinite(alpha) or alpha < 0:
            raise ValueError(f"alpha must be a finite non-negative value, got {alpha}")
        if not np.isfinite(limit) or limit < 0:
            raise ValueError(f"limit must be a finite non-negative value, got {limit}")
        self.model = model
        self.alpha = float(alpha)
        # 固件硬限幅是天花板（V188 全关节 ±16 N·m）：配置只能收紧，不能放宽。
        self.limit = float(min(abs(limit), T_FF_LIMIT_NM))
        self.enabled = bool(enabled)
        self.last_note: str | None = None

    @property
    def active(self) -> bool:
        """是否真会产生非零前馈（停用 / 占位 / ``α=0`` / ``limit=0`` 都不是）。"""
        return bool(self.enabled and self.alpha != 0.0 and self.limit != 0.0 and not self.model.is_placeholder)

    def torque(self, q_meas) -> np.ndarray:
        """按实测关节角求本拍前馈力矩（N·m，6 维；任何异常 → 全 0）。"""
        if not self.active:
            return self._set(np.zeros(self.model.DOF, dtype=np.float64), None)
        try:  # 读数可能是 None / 字符串 / 嵌套结构：转不成数值也走降级，不让异常冒到控制环
            q = np.asarray(q_meas, dtype=np.float64).reshape(-1)
        except (TypeError, ValueError):
            return self._degrade(f"关节角不可用（无法解析为数值：{type(q_meas).__name__}）")
        if q.size != self.model.DOF:
            return self._degrade(f"关节角不可用（dim={q.size}，期望 {self.model.DOF}）")
        if not np.all(np.isfinite(q)):
            return self._degrade("关节角不可用（包含 NaN/Inf）")
        try:
            predicted = self.model.torque(q)
        except Exception as exc:  # noqa: BLE001 模型异常不致死：本拍退回纯位置环
            return self._degrade(f"模型求值失败：{exc}")
        if not np.all(np.isfinite(predicted)):
            return self._degrade("模型输出非有限值")
        # ``predicted`` 与 ``alpha`` 各自有限仍可能在乘法时溢出；若让 inf 进入
        # ``np.clip``，它会被静默变成满幅力矩而不是按异常契约降级。
        with np.errstate(over="ignore", invalid="ignore"):
            tau = self.alpha * predicted
        if not np.all(np.isfinite(tau)):
            return self._degrade("缩放后的模型输出非有限值")
        clipped = np.clip(tau, -self.limit, self.limit)
        if np.array_equal(clipped, tau):
            return self._set(clipped, None)
        return self._set(clipped, f"前馈限幅（±{self.limit:g} N·m）：该关节未完全补偿")

    def note_failure(self, reason) -> np.ndarray:
        """外部取数失败（如电机状态读不到）时调用：记原因并返回本拍全 0 前馈。"""
        return self._degrade(str(reason))

    def _set(self, tau: np.ndarray, note: str | None) -> np.ndarray:
        self.last_note = note
        return tau

    def _degrade(self, reason: str | None = None) -> np.ndarray:
        if reason is not None:
            reason = f"{reason} → 本拍 t_ff = 0（退回纯位置环）"
        return self._set(np.zeros(self.model.DOF, dtype=np.float64), reason)


def _to_jsonable(value):
    """递归把 numpy 标量 / 数组转成 JSON 可序列化的形式（dict / list / ndarray 三种容器）。"""
    if isinstance(value, dict):
        return {str(key): _to_jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_jsonable(item) for item in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def write_strict_json(path, payload) -> Path:
    """严格 JSON 原子写；失败时保留旧目标并尽力清理同名临时文件。"""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(f".{target.name}.tmp")
    content = json.dumps(_to_jsonable(payload), ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    try:
        temporary.write_text(content, encoding="utf-8")
        temporary.replace(target)
    finally:
        # 清理失败不能覆盖原始写盘 / replace 异常；旧目标始终未被截断。
        with suppress(OSError):
            temporary.unlink(missing_ok=True)
    return target
