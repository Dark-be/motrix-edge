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

"""标定第 2 步：把采样样本拟合为重力参数 ``π̂``（**不碰硬件**，任意机器上都能跑）。

输入是 ``scripts/verify_gravity.py --sweep`` 落盘的样本 JSON（实测 ``q`` + 实测 ``tau``），输出是
控制器读的那份参数文件（``config/gravity/*.json``）。用法::

    python scripts/fit_gravity.py --samples gravity_samples.json                 # 报告 + 写 gravity_params.json
    python scripts/fit_gravity.py --samples gravity_samples.json --ridge 1e-3    # 可辨识子空间病态时加岭正则
    python scripts/fit_gravity.py --samples gravity_samples.json --install       # 写运行根 <根>/config/gravity/

判读（这三条决定这次标定**能不能用**）：

- **残差 RMS** 应落在摩擦量级以下（否则采样里有被碰 / 未停稳的点，看下面「残差最大的位形」）；
- **秩** 不满可能来自模型的结构性不可辨识，不能单凭它判定缺少位形；若**可辨识子空间条件数**仍很大，
  再结合关节覆盖范围判断是否需要补采，加岭正则只能抑制病态；
- 样本里的**最大 ``|τ̂_g|``** 若接近 ±16 N·m，现场那台机器在该位形会被固件削顶，前馈限幅要留意。

⚠️ 参数只在**标定时的负载状态**下成立：负载或机械臂类型变化后必须重标，否则前馈本身就是错的。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from config import config_path  # noqa: E402
from robot.calibration.gravity import fit_gravity, load_samples  # noqa: E402
from robot.dynamics.gravity import (  # noqa: E402
    DEFAULT_PARAMS_RELATIVE,
    T_FF_LIMIT_NM,
    default_kinematics,
    gravity_regressor,
    save_gravity_params,
)

WORST_SAMPLES = 5  # 报告里列出残差最大的几个位形（现场据此判断哪个点被碰过 / 没停稳）


def _install_target(name: str) -> Path:
    """把 ``--name`` 约束为运行配置目录内的 ``gravity/*.json`` 标定文件。"""
    path = Path(name)
    if (
        not name
        or path in {Path("."), Path("..")}
        or path.is_absolute()
        or ".." in path.parts
        or len(path.parts) < 2
        or path.parts[0] != "gravity"
        or path.suffix != ".json"
    ):
        raise ValueError(f"--name 必须是 gravity/ 下的相对 JSON 路径，不能是绝对路径或包含 ..：{name!r}")
    return config_path(name)


def _load_sample_list(path: Path, *, expected_model_sha256: str) -> tuple[list[dict], dict]:
    """一次读取样本 JSON → ``(samples, 元信息)``；拒绝半份数据或错误模型的样本。"""
    payload = load_samples(path)
    if not isinstance(payload, dict) or "samples" not in payload:
        raise ValueError(f"{path}: 不是采样脚本的产物（缺 samples 字段）")
    if payload.get("incomplete") is True:
        raise ValueError(f"{path}: 采样未完成（incomplete=true），不能用于拟合或安装")
    sample_model_sha256 = payload.get("model_sha256")
    if sample_model_sha256 is None:
        raise ValueError(f"{path}: 缺少 model_sha256，无法确认样本对应的运动学模型（请重新采样）")
    if sample_model_sha256 != expected_model_sha256:
        raise ValueError(f"{path}: MJCF 指纹与当前运动学不一致（模型变更后必须重新采样并标定）")
    samples = payload["samples"]
    if not samples:
        raise ValueError(f"{path}: samples 为空——采样时是不是全部位形都未判稳？")
    meta = {key: value for key, value in payload.items() if key != "samples"}
    return samples, meta


def _per_sample_residual(samples: list[dict], model, kinematics=None) -> np.ndarray:
    """逐位形残差（``|Y(q)π̂ − τ|`` 的最大分量）——报告里按大小排序找坏点。"""
    residual = []
    for item in samples:
        q = np.asarray(item["q"], dtype=np.float64).reshape(-1)
        tau = np.asarray(item["tau"], dtype=np.float64).reshape(-1)
        residual.append(float(np.max(np.abs(gravity_regressor(q, kinematics) @ model.params.reshape(-1) - tau))))
    return np.asarray(residual)


def main() -> int:
    parser = argparse.ArgumentParser(description="重力参数拟合：样本 JSON → π̂（标定产物）")
    parser.add_argument("--samples", default=None, help="--sweep 采出来的样本 JSON")
    parser.add_argument("--out", default="gravity_params.json", help="参数输出路径（默认当前目录）")
    parser.add_argument(
        "--install", action="store_true", help=f"写到控制器实际读的参数文件（{DEFAULT_PARAMS_RELATIVE}），不用再手动拷"
    )
    parser.add_argument("--name", default=DEFAULT_PARAMS_RELATIVE, help="--install 时的相对配置目录路径")
    parser.add_argument("--ridge", type=float, default=0.0, help="岭正则系数（0 = 普通最小二乘；病态时用 1e-3 量级）")
    parser.add_argument("--robot", default="", help="标定机器名（写进 calibrated_on，便于归档）")
    args = parser.parse_args()

    if not args.samples:
        parser.error("需要 --samples <样本 JSON>")

    kinematics = default_kinematics()
    samples, meta = _load_sample_list(Path(args.samples), expected_model_sha256=kinematics.model_sha256)
    fit = fit_gravity(samples, kinematics=kinematics, ridge=args.ridge)
    residual = _per_sample_residual(samples, fit.model, kinematics=kinematics)
    predicted = []
    for item in samples:
        q = np.asarray(item["q"], dtype=np.float64).reshape(-1)
        predicted.append(gravity_regressor(q, kinematics) @ fit.model.params.reshape(-1))
    predicted = np.stack(predicted)

    print(f"\n[拟合] {args.samples}（负载备注：{meta.get('payload_note', '—')}）")
    print(fit.report())
    print(f"  样本内 |τ̂_g|max = {float(np.max(np.abs(predicted))):.3f} N·m（t_ff 限幅 ±{T_FF_LIMIT_NM:g} N·m）")
    if float(np.max(np.abs(predicted))) > T_FF_LIMIT_NM:
        print(f"  ⚠️ 有被拟合的位形超过 ±{T_FF_LIMIT_NM:g} N·m：现场前馈会在那里被固件削顶")

    worst = np.argsort(residual)[::-1][:WORST_SAMPLES]
    print(f"  残差最大的 {len(worst)} 个位形（被碰 / 未停稳 / 负载变过的点看这里）：")
    for index in worst:
        item = samples[index]
        print(
            f"    {item.get('label', f'#{index}')}[{item.get('direction', '?')}] "
            f"|r|max={residual[index]:.4f} N·m  tau_std_max={np.max(np.asarray(item.get('tau_std', [0.0]))):.4f}"
        )

    # --install 一律写运行根 <根>/config/gravity/*.json：包内同名文件是只读兜底（可能是 site-packages），
    # 写完本地副本即被 resolve_config_file 优先命中。
    target = _install_target(args.name) if args.install else Path(args.out)
    save_gravity_params(
        target,
        fit.model,
        extra={
            "robot_model": "piper_6dof",
            "calibrated_on": args.robot,
            "payload": meta.get("payload_note"),
            "source_samples": Path(args.samples).name,
            "source_hz": meta.get("hz"),
            "fit": {
                "n_samples": fit.n_samples,
                "n_equations": fit.n_equations,
                "n_params": fit.n_params,
                "rank": fit.rank,
                "cond": fit.cond if np.isfinite(fit.cond) else None,
                "ridge": fit.ridge,
                "residual_rms": fit.residual_rms,
                "residual_max": fit.residual_max,
                "residual_rms_per_joint": fit.residual_rms_per_joint.tolist(),
                "torque_abs_max": float(np.max(np.abs(predicted))),
                "report": fit.report(),
            },
        },
    )
    print(f"\n[产物] {target}")
    print(f"  {fit.model.describe()}")
    if not args.install:
        print(f"  提示：用 --install 直接写控制器读的参数文件（{config_path(args.name)}）")
    else:
        print("  已写运行根下的参数文件（控制器优先读它）：下次启动即生效；现场首跑建议先 α=0.2 逐档验收")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
