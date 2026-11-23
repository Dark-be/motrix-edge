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

"""重力前馈：运动学契约 / 回归器数学 / 参数文件校验 / 运行期降级。

钉住四件事：

- **运动学契约**：``PiperKinematics`` 必须提供 MJCF 指纹与 ``prefix_transforms()``（逐连杆基座系位姿）；
- **回归器是对的**：``Y(q)·π`` 与 ``∂U/∂q`` 的数值偏导、法兰点质量的 ``−J_vᵀ·m·g`` 一致，
  符号错了现场会「越补越沉」；
- **参数文件**：MJCF 指纹与当前运动学不一致必须拒装；
- **运行期**：占位 / 停用 / 读数异常一律本拍 0（不中断控制），限幅只收紧不放宽。
"""

import argparse
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from robot.calibration.gravity import SettleDetector, fit_gravity, load_samples, save_samples
from robot.dynamics.gravity import (
    GRAVITY_VECTOR,
    N_PARAMS,
    PI_PER_LINK,
    T_FF_LIMIT_NM,
    GravityCompensator,
    GravityModel,
    gravity_regressor,
    load_gravity_params,
    resolve_arm_config,
    save_gravity_params,
    validate_gravity_config,
)
from robot.kinematics import PiperKinematics

DOF = 6
#: 数值偏导步长：MJCF 读回的连杆位姿是 float32，步长再小就被量化噪声淹没（1e-6 反而更差）。
FD_STEP = 1e-3
SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"


def _load_script(name: str):
    path = SCRIPTS_DIR / name
    spec = importlib.util.spec_from_file_location(f"test_{path.stem}", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def kinematics():
    return PiperKinematics()


@pytest.fixture(scope="module")
def synthetic_params():
    """每连杆「质量 + 质量矩」，量级取 Piper 真实量级（~0.2–2 kg / 厘米级偏置）。"""
    rng = np.random.default_rng(0)
    mass = rng.uniform(0.2, 2.0, size=DOF)
    com = rng.uniform(-0.12, 0.12, size=(DOF, 3))
    return np.concatenate([mass.reshape(-1, 1), mass.reshape(-1, 1) * com], axis=1)


def potential(q, params, kinematics) -> float:
    """``U = -Σ gᵀ·(m_l·o_l + R_l·(m_l·c_l))``（连杆 k 的位姿 = ``prefix_transforms`` 的第 k+1 个变换）。

    注意 ``params[k, 1:]`` 已经是 ``m·c``（质量矩），不能再乘一次质量。
    """
    transforms = kinematics.prefix_transforms(q)
    total = 0.0
    for link in range(DOF):
        transform = transforms[link + 1]
        total += float(GRAVITY_VECTOR @ (params[link, 0] * transform[:3, 3] + transform[:3, :3] @ params[link, 1:]))
    return -total


# ---- 运动学契约（回归器依赖的接口）------------------------------------------------


def test_importing_kinematics_does_not_read_model_asset():
    code = """
from pathlib import Path

original_read_bytes = Path.read_bytes

def reject_model_read(path):
    if path.name == "piper.xml":
        raise AssertionError("kinematics import must not read the model asset")
    return original_read_bytes(path)

Path.read_bytes = reject_model_read
import robot.kinematics
"""
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    completed = subprocess.run(
        [sys.executable, "-c", code],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )

    assert completed.returncode == 0, completed.stderr


def test_kinematics_exposes_model_fingerprint_and_prefix_transforms(kinematics):
    assert len(kinematics.model_sha256) == 64
    transforms = kinematics.prefix_transforms(np.zeros(DOF))
    assert len(transforms) == DOF + 1
    assert np.allclose(transforms[0], np.eye(4))
    for transform in transforms:
        assert transform.shape == (4, 4)
        assert np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0])
        assert np.allclose(transform[:3, :3] @ transform[:3, :3].T, np.eye(3), atol=1e-6)


def test_regressor_shape(kinematics):
    assert gravity_regressor(np.zeros(DOF), kinematics).shape == (DOF, N_PARAMS)


# ---- 回归器数学 -----------------------------------------------------------------


@pytest.mark.parametrize(
    "q",
    [
        np.array([0.2, 0.6, 0.3, -0.2, 0.1, -0.3]),
        np.zeros(DOF),
        np.array([-1.2, 1.4, -0.9, 0.7, -1.1, 2.0]),
    ],
)
def test_regressor_equals_numerical_potential_gradient(kinematics, synthetic_params, q):
    """``Y(q)·π`` 必须等于 ``∂U/∂q``——对不上就说明某连杆的位姿 / 力臂取错了（符号错了会越补越沉）。"""
    analytic = gravity_regressor(q, kinematics) @ synthetic_params.reshape(-1)
    numeric = np.zeros(DOF)
    basis = np.eye(DOF)
    for joint in range(DOF):
        numeric[joint] = (
            potential(q + FD_STEP * basis[joint], synthetic_params, kinematics)
            - potential(q - FD_STEP * basis[joint], synthetic_params, kinematics)
        ) / (2 * FD_STEP)
    assert np.allclose(analytic, numeric, atol=5e-3)
    assert np.max(np.abs(numeric)) > 1.0  # 位形确实有力矩，避免「全 0 也通过」


def test_flange_point_mass_matches_jacobian(kinematics):
    """法兰上的点质量：``τ = −J_vᵀ·m·g``（``jacobian`` 原生顺序 → 线性速度块是后 3 行）。"""
    q = np.array([0.2, 0.6, 0.3, -0.2, 0.1, -0.3])
    point_mass = np.zeros((DOF, PI_PER_LINK))
    point_mass[DOF - 1, 0] = 1.7
    got = gravity_regressor(q, kinematics) @ point_mass.reshape(-1)
    expected = -(kinematics.jacobian(q)[3:].T @ (1.7 * GRAVITY_VECTOR))
    assert np.allclose(got, expected, atol=1e-4)


# ---- 拟合与参数文件 -------------------------------------------------------------


def test_fit_recovers_synthetic_params(kinematics, synthetic_params):
    """样本 = 回归器算出的精确力矩 → 拟合残差 ≈ 0（拟合器自身没写错）。"""
    rng = np.random.default_rng(1)
    samples = [
        {"label": f"s{index}", "q": q, "tau": gravity_regressor(q, kinematics) @ synthetic_params.reshape(-1)}
        for index, q in enumerate(rng.uniform(-0.8, 0.8, size=(24, DOF)))
    ]
    fit = fit_gravity(samples, kinematics=kinematics)
    assert fit.residual_rms < 1e-9
    assert fit.n_params == N_PARAMS
    assert fit.underdetermined  # 6 关节只能激励 24 维参数空间的一部分：秩天然不足
    assert np.isfinite(fit.cond)
    assert "结构性不可辨识" in fit.report()


def test_save_then_load_round_trip(tmp_path, kinematics, synthetic_params):
    model = GravityModel(synthetic_params, kinematics=kinematics)
    path = save_gravity_params(tmp_path / "gravity" / "piper.json", model, extra={"robot": "piper"})
    loaded = load_gravity_params(path, kinematics=kinematics)
    assert np.array_equal(loaded.params, synthetic_params)
    assert loaded.is_placeholder is False
    assert loaded.source_name == "piper.json"
    payload = json.loads(path.read_text(encoding="utf-8"))
    assert payload["version"] == 2
    assert payload["model_sha256"] == kinematics.model_sha256
    assert not (path.parent / f".{path.name}.tmp").exists()


def test_parameter_save_keeps_previous_file_when_replace_fails(tmp_path, kinematics, synthetic_params, monkeypatch):
    target = tmp_path / "piper.json"
    target.write_text("previous\n", encoding="utf-8")

    def fail_replace(_self, _target):
        raise OSError("replace failed")

    monkeypatch.setattr(Path, "replace", fail_replace)
    with pytest.raises(OSError, match="replace failed"):
        save_gravity_params(target, GravityModel(synthetic_params, kinematics=kinematics))
    assert target.read_text(encoding="utf-8") == "previous\n"
    assert not (target.parent / f".{target.name}.tmp").exists()


def test_load_rejects_model_mismatch(tmp_path, kinematics, synthetic_params):
    path = save_gravity_params(tmp_path / "piper.json", GravityModel(synthetic_params, kinematics=kinematics))
    payload = json.loads(path.read_text(encoding="utf-8"))
    payload["model_sha256"] = "0" * 64
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError, match="MJCF"):
        load_gravity_params(path, kinematics=kinematics)


@pytest.mark.parametrize("key", ["version", "dof"])
@pytest.mark.parametrize("value", [None, True, 2.0, "2"])
def test_load_rejects_non_integer_metadata(tmp_path, kinematics, synthetic_params, key, value):
    path = save_gravity_params(tmp_path / "piper.json", GravityModel(synthetic_params, kinematics=kinematics))
    payload = json.loads(path.read_text(encoding="utf-8"))
    payload[key] = value
    path.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ValueError, match=rf"{key} 必须是整数"):
        load_gravity_params(path, kinematics=kinematics)


def test_shipped_params_load_with_current_kinematics(kinematics):
    """随包参数文件（实机标定产物）必须能装上：MJCF 或 dof 漂了就在这里暴露。"""
    shipped = Path(__file__).resolve().parents[1] / "src" / "config" / "gravity" / "piper_6dof.json"
    model = load_gravity_params(shipped, kinematics=kinematics)
    assert model.is_placeholder is False
    assert np.all(np.isfinite(model.torque(np.zeros(DOF))))


# ---- 运行期 ---------------------------------------------------------------------


@pytest.fixture(scope="module")
def model(kinematics, synthetic_params):
    return GravityModel(synthetic_params, kinematics=kinematics)


def test_placeholder_short_circuits(model):
    """显式装载的全 0 参数 = 占位：连读数都不取。"""
    placeholder = GravityCompensator(GravityModel(np.zeros((DOF, PI_PER_LINK)), kinematics=model.kinematics))
    assert placeholder.active is False
    assert np.array_equal(placeholder.torque([float("nan")] * DOF), np.zeros(DOF))
    assert placeholder.last_note is None


def test_disabled_zero_alpha_and_zero_limit_are_inactive(model):
    for compensator in (
        GravityCompensator(model, enabled=False),
        GravityCompensator(model, alpha=0.0),
        GravityCompensator(model, limit=0.0),
    ):
        assert compensator.active is False
        assert np.array_equal(compensator.torque(np.zeros(DOF)), np.zeros(DOF))


@pytest.mark.parametrize("alpha", [float("nan"), float("inf"), -1.0])
def test_alpha_must_be_finite_and_non_negative(model, alpha):
    with pytest.raises(ValueError, match="finite non-negative"):
        GravityCompensator(model, alpha=alpha)


def test_alpha_scales_and_limit_only_tightens(model):
    q = np.zeros(DOF)
    assert np.allclose(GravityCompensator(model, alpha=0.5).torque(q), 0.5 * model.torque(q))
    # 配置只能收紧固件天花板：给 999 也被压到 T_FF_LIMIT_NM。
    assert GravityCompensator(model, limit=999.0).limit == T_FF_LIMIT_NM

    heavy = np.concatenate([np.full((DOF, 1), 40.0), np.full((DOF, 3), 0.3)], axis=1)
    limited = GravityCompensator(GravityModel(heavy, kinematics=model.kinematics), limit=2.0)
    assert np.max(np.abs(limited.torque(q))) <= 2.0 + 1e-12
    assert "前馈限幅" in limited.last_note


def test_scaled_overflow_degrades_instead_of_clipping_to_full_torque():
    class HugeFiniteModel:
        DOF = DOF
        is_placeholder = False

        @staticmethod
        def torque(_q):
            return np.full(DOF, 1e308)

    compensator = GravityCompensator(HugeFiniteModel(), alpha=2.0)
    assert np.array_equal(compensator.torque(np.zeros(DOF)), np.zeros(DOF))
    assert "非有限值" in compensator.last_note


@pytest.mark.parametrize("limit", [float("nan"), float("inf"), -1.0])
def test_limit_must_be_finite_and_non_negative(model, limit):
    with pytest.raises(ValueError, match="finite non-negative"):
        GravityCompensator(model, limit=limit)


@pytest.mark.parametrize(
    ("reading", "expected_note"),
    [
        ([float("nan")] * DOF, "包含 NaN/Inf"),
        ([0.0] * (DOF - 1), f"dim={DOF - 1}，期望 {DOF}"),
        (["x"] * DOF, "无法解析为数值"),
    ],
)
def test_bad_readings_degrade_to_zero(model, reading, expected_note):
    """任何异常读数 / 模型异常 → 本拍 0（退回纯位置环），控制链路不中断。"""
    compensator = GravityCompensator(model)
    assert np.array_equal(compensator.torque(reading), np.zeros(DOF))
    assert expected_note in compensator.last_note


def test_note_failure_clears_everything(model):
    compensator = GravityCompensator(model)
    assert np.array_equal(compensator.note_failure("电机状态读不到"), np.zeros(DOF))
    assert "电机状态读不到" in compensator.last_note


def test_verify_params_prefers_explicit_existing_file(tmp_path, monkeypatch):
    script = _load_script("verify_gravity.py")
    params = tmp_path / "gravity.json"
    params.write_text("{}", encoding="utf-8")
    monkeypatch.setattr(
        script,
        "resolve_config_file",
        lambda _name: pytest.fail("explicit files must not use config resolution"),
    )

    assert script._resolve_params_file(params) == params.resolve()


def test_verify_params_falls_back_to_config_name(monkeypatch, tmp_path):
    script = _load_script("verify_gravity.py")
    expected = tmp_path / "config" / "gravity" / "piper.json"
    monkeypatch.setattr(script, "resolve_config_file", lambda name: expected if name == "gravity/piper.json" else None)

    assert script._resolve_params_file("gravity/piper.json") == expected


def test_settle_detector_invalidates_after_disturbance():
    detector = SettleDetector({"ticks": 2})
    q = np.zeros(DOF)
    tau = np.zeros(DOF)
    assert detector.update(q, np.zeros(DOF), tau) is False
    assert detector.update(q, np.zeros(DOF), tau) is True
    assert detector.update(q + 0.1, np.zeros(DOF), tau) is False


def test_settle_detector_invalidates_cross_tick_dimension_change():
    detector = SettleDetector({"ticks": 2})
    assert detector.update(np.zeros(DOF), np.zeros(DOF), np.zeros(DOF)) is False
    assert detector.update(np.zeros(DOF - 1), np.zeros(DOF - 1), np.zeros(DOF - 1)) is False
    assert detector.stable is False


def test_samples_are_strict_json_and_round_trip_atomically(tmp_path):
    target = tmp_path / "samples.json"
    save_samples(target, {"samples": [{"q": np.zeros(DOF), "tau": np.ones(DOF)}]})
    assert load_samples(target)["samples"][0]["tau"] == [1.0] * DOF
    with pytest.raises(ValueError):
        save_samples(target, {"bad": float("nan")})
    assert load_samples(target)["samples"][0]["tau"] == [1.0] * DOF


def test_sample_save_cleans_temporary_file_when_replace_fails(tmp_path, monkeypatch):
    target = tmp_path / "samples.json"
    target.write_text("previous\n", encoding="utf-8")

    def fail_replace(_self, _target):
        raise OSError("replace failed")

    monkeypatch.setattr(Path, "replace", fail_replace)
    with pytest.raises(OSError, match="replace failed"):
        save_samples(target, {"samples": []})
    assert target.read_text(encoding="utf-8") == "previous\n"
    assert not (target.parent / f".{target.name}.tmp").exists()


def test_fit_script_rejects_incomplete_samples_and_returns_metadata(tmp_path):
    script = _load_script("fit_gravity.py")
    target = tmp_path / "samples.json"
    model_sha256 = "a" * 64
    payload = {
        "samples": [{"q": [0.0] * DOF, "tau": [0.0] * DOF}],
        "model_sha256": model_sha256,
        "incomplete": True,
    }
    target.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ValueError, match="incomplete=true"):
        script._load_sample_list(target, expected_model_sha256=model_sha256)

    payload["incomplete"] = False
    target.write_text(json.dumps(payload), encoding="utf-8")
    samples, meta = script._load_sample_list(target, expected_model_sha256=model_sha256)
    assert len(samples) == 1
    assert meta["incomplete"] is False


@pytest.mark.parametrize(
    ("sample_model", "message"),
    [
        (None, "缺少 model_sha256"),
        ("b" * 64, "MJCF 指纹与当前运动学不一致"),
    ],
)
def test_fit_script_rejects_samples_from_unknown_or_different_model(tmp_path, sample_model, message):
    script = _load_script("fit_gravity.py")
    target = tmp_path / "samples.json"
    payload = {"samples": [{"q": [0.0] * DOF, "tau": [0.0] * DOF}]}
    if sample_model is not None:
        payload["model_sha256"] = sample_model
    target.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ValueError, match=message):
        script._load_sample_list(target, expected_model_sha256="a" * 64)


@pytest.mark.parametrize("value", ["nan", "inf", "-inf"])
def test_verify_script_rejects_non_finite_cli_numbers(value):
    script = _load_script("verify_gravity.py")
    with pytest.raises(argparse.ArgumentTypeError, match="有限数"):
        script._finite_float(value)


def test_verify_script_rejects_non_finite_home_vector():
    script = _load_script("verify_gravity.py")
    with pytest.raises(argparse.ArgumentTypeError, match="6 个有限数"):
        script._home_vector("[0, 0, 0, 0, 0, NaN]")


def test_hold_sign_check_includes_active_feedforward(monkeypatch):
    script = _load_script("verify_gravity.py")
    state = {"q": np.zeros(DOF), "vel": np.zeros(DOF), "tau": np.ones(DOF), "read_ms": 0.1}
    model = SimpleNamespace(is_placeholder=False, describe=lambda: "test model")

    class Feedforward:
        alpha = 1.0
        limit = 16.0

        def __init__(self, *_args, **_kwargs):
            pass

        def torque(self, _q):
            return np.ones(DOF)

    controller = SimpleNamespace(mit_profile=SimpleNamespace(joints=[SimpleNamespace(kp=10.0) for _ in range(DOF)]))
    monkeypatch.setattr(script, "resolve_config_file", lambda path: path)
    monkeypatch.setattr(script, "load_gravity_params", lambda path: model)
    monkeypatch.setattr(script, "GravityCompensator", Feedforward)
    monkeypatch.setattr(script, "_read_state", lambda _controller: state)
    monkeypatch.setattr(script, "_send_and_wait_stable", lambda *_args, **_kwargs: [state])

    assert script._mode_hold(controller, hz=30.0, alpha=1.0, params="params.json") == 0


def test_verify_sweep_target_is_rate_limited_per_tick():
    script = _load_script("verify_gravity.py")
    current = np.zeros(DOF)
    target = np.full(DOF, 0.6)
    command = script.step_toward(current, target, 0.02)
    assert np.allclose(command, 0.02)


def test_verify_wait_reaches_rate_limited_target_before_settling(monkeypatch):
    script = _load_script("verify_gravity.py")
    state = {"q": np.zeros(DOF), "vel": np.zeros(DOF), "tau": np.zeros(DOF), "read_ms": 0.1}
    commands = []
    controller = SimpleNamespace(
        set_joint=lambda joint, torque_ff=None: commands.append(np.asarray(joint, dtype=np.float64).copy())
    )

    class AlwaysStable:
        def reset(self):
            pass

        def update(self, *_args):
            return True

    monkeypatch.setattr(script, "_read_state", lambda _controller: state)
    monkeypatch.setattr(script.time, "sleep", lambda _seconds: None)
    window = script._send_and_wait_stable(
        controller, np.full(DOF, 0.3), AlwaysStable(), hz=30.0, max_step=0.05, timeout_s=1.0
    )

    assert len(window) == script.DEFAULT_WINDOW
    assert np.allclose(commands[:6], [np.full(DOF, step) for step in (0.05, 0.1, 0.15, 0.2, 0.25, 0.3)])
    assert np.max(np.abs(np.diff(np.stack(commands), axis=0))) <= 0.05 + 1e-12


def test_verify_cleanup_keeps_active_feedforward(monkeypatch):
    script = _load_script("verify_gravity.py")
    state = {"q": np.arange(DOF, dtype=np.float64), "vel": np.zeros(DOF), "tau": np.zeros(DOF), "read_ms": 0.1}
    sent = {}
    controller = SimpleNamespace(
        set_joint=lambda joint, torque_ff=None: sent.update(joint=np.asarray(joint), torque_ff=np.asarray(torque_ff))
    )
    ff = SimpleNamespace(torque=lambda q: np.asarray(q) + 1.0)
    monkeypatch.setattr(script, "_read_state", lambda _controller: state)
    monkeypatch.setattr(script.time, "sleep", lambda _seconds: None)

    script._anchor_current_position(controller, ff)

    assert np.array_equal(sent["joint"], state["q"])
    assert np.array_equal(sent["torque_ff"], state["q"] + 1.0)


@pytest.mark.parametrize(
    "name",
    ["", ".", "..", "../gravity.json", "/tmp/gravity.json", "dual_piper.yml", "params.json", "gravity/params.yml"],
)
def test_fit_install_target_cannot_escape_config_directory(name):
    script = _load_script("fit_gravity.py")
    with pytest.raises(ValueError, match="gravity/ 下"):
        script._install_target(name)


def test_fit_install_target_allows_gravity_subdirectory(monkeypatch, tmp_path):
    script = _load_script("fit_gravity.py")
    monkeypatch.setattr(script, "config_path", lambda name: tmp_path / "config" / name)
    assert script._install_target("gravity/piper.json") == tmp_path / "config" / "gravity" / "piper.json"


def test_interrupted_sweep_stays_incomplete_and_returns_interrupted_status(tmp_path, monkeypatch):
    script = _load_script("verify_gravity.py")
    state = {"q": np.zeros(DOF), "vel": np.zeros(DOF), "tau": np.ones(DOF), "read_ms": 0.1}
    calls = 0

    def sample_then_interrupt(*_args, **_kwargs):
        nonlocal calls
        assert _kwargs["max_step"] == 0.02
        calls += 1
        if calls == 1:
            return [state]
        raise KeyboardInterrupt

    monkeypatch.setattr(script, "_read_state", lambda _controller: state)
    monkeypatch.setattr(script, "plan_waypoints", lambda *_args, **_kwargs: ([("j1+", np.zeros(DOF))], []))
    monkeypatch.setattr(script, "_send_and_wait_stable", sample_then_interrupt)
    output = tmp_path / "samples.json"
    args = SimpleNamespace(
        home=None,
        span=0.3,
        combined=0,
        seed=0,
        hz=30.0,
        max_step=0.02,
        out=str(output),
        port="can0",
        payload="bare",
    )
    kinematics = SimpleNamespace(joint_limits=np.tile([-1.0, 1.0], (DOF, 1)), model_sha256="a" * 64)

    assert script._mode_sweep(object(), kinematics, args) == 130
    saved = json.loads(output.read_text(encoding="utf-8"))
    assert saved["incomplete"] is True
    assert saved["model_sha256"] == kinematics.model_sha256
    assert len(saved["samples"]) == 1


@pytest.mark.parametrize("section", [{"arms": []}, {"arms": {"left": []}}])
def test_arm_overrides_must_be_mappings(section):
    with pytest.raises(ValueError, match="must be a mapping"):
        resolve_arm_config(section, "left")


def test_arm_config_defaults_to_enabled():
    assert resolve_arm_config({}, "left")["enabled"] is True


@pytest.mark.parametrize("enabled", ["false", 0, 1, None, []])
def test_arm_config_enabled_must_be_boolean(enabled):
    with pytest.raises(ValueError, match="enabled must be a bool"):
        resolve_arm_config({"enabled": enabled}, "left")


@pytest.mark.parametrize(
    "section",
    [
        {"enabledd": False},
        {"arms": {"left": {"alhpa": 0.2}}},
    ],
)
def test_gravity_config_rejects_unknown_keys(section):
    with pytest.raises(ValueError, match="unknown keys"):
        validate_gravity_config(section, ("left", "right"))


def test_gravity_config_rejects_unknown_arm():
    with pytest.raises(ValueError, match="unknown arms"):
        validate_gravity_config({"arms": {"rihgt": {"enabled": False}}}, ("left", "right"))


def test_gravity_config_requires_params_for_every_arm():
    with pytest.raises(ValueError, match="must define arm 'right' or 'default'"):
        validate_gravity_config({"params": {"left": "gravity/left.json"}}, ("left", "right"))


def test_gravity_config_accepts_per_arm_override_with_default():
    validate_gravity_config(
        {
            "params": {"left": "gravity/left.json", "default": "gravity/shared.json"},
            "arms": {"right": {"alpha": 0.5}},
        },
        ("left", "right"),
    )


@pytest.mark.parametrize("key", ["alpha", "t_ff_limit"])
def test_gravity_config_rejects_boolean_numbers(key):
    with pytest.raises(ValueError, match=rf"robot\.gravity\.{key} 必须是数字"):
        validate_gravity_config({key: True}, ("follower",))
