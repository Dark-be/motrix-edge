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

"""现场标定：重力力矩采样（``t_ff`` 重力前馈的辨识数据来源）。

重力补偿要的是 ``τ_g(q)``——**关节角的函数**，与外力无关。本脚本负责**取数**：让臂停稳在若干
位形上，读「实测关节角 + 实测电机力矩」，正反两遍落盘（拟合在 ``scripts/fit_gravity.py``，见
``wiki/design/robot_pipeline_impedance.md``）。

三种模式（**默认只读**）::

    python scripts/verify_gravity.py --port left                       # ① 只读：读数是否可用 / 噪声 / 开销
    python scripts/verify_gravity.py --port left --hold                 # ② 符号单位自检（只维持当前位形）
    python scripts/verify_gravity.py --port left --sweep --out /tmp/g.json   # ③ 扫位形采样（会运动）

判读：

- ① 每位关节的 ``|torque|`` 应远小于 ±16 N·m、标准差小；**单次读取耗时**决定 6 次/拍能否放进 30 Hz；
- ② ``τ_meas`` 应与 ``k_p·(q_des − q_meas)`` **同号、同量级**（同一个量从两侧算出来），不一致说明
  读数符号 / 单位 / 关节序与下发不一致——**这一步不过就不能上前馈**（方向错等于主动推机器人）；
- ③ 汇总里的「最大 ``|τ|`` 是否超 ±16 N·m」和「每关节行程」是后续拟合与限幅的依据；
- ④ ``--hold --params <参数文件> --alpha 1.0``：**同一姿态**下对比 ``α=0`` 与 ``α>0`` 的
  ``k_p·|Δq|``——这就是重力前馈的逐档验收（先 0.2 → 0.5 → 1.0）；`--sweep` 采样期间**必须** α=0
  （否则采到的是「残差力矩」而不是 τ_g，拟合出来会是一片 0）。

⚠️ ``--sweep`` **会让机械臂运动**：请在**无人、无负载（或记录当前负载）、急停可达**的前提下使用，
并确认点位已按当前限位过滤（越界的一个都不发）。``--hold`` 不下发位移，只持续重发当前位形。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from config import resolve_config_file  # noqa: E402
from robot.calibration.gravity import (  # noqa: E402
    DEFAULT_SETTLE,
    DEFAULT_WINDOW,
    SettleDetector,
    plan_waypoints,
    save_samples,
    window_stats,
)
from robot.dynamics.gravity import (  # noqa: E402
    DEFAULT_PARAMS_RELATIVE,
    T_FF_LIMIT_NM,
    GravityCompensator,
    load_gravity_params,
)
from robot.kinematics import PiperKinematics  # noqa: E402


def step_toward(current: np.ndarray, target: np.ndarray, max_step: float) -> np.ndarray:
    """Advance one bounded joint command step during the calibration sweep."""
    current = np.asarray(current, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    return current + np.clip(target - current, -max_step, max_step)


from utils.data_handler import debug_print  # noqa: E402

DEFAULT_HZ = 30.0
SETTLE_TIMEOUT_S = 5.0  # 单个位形的判稳上限（超时 → 丢弃该点）
# 与 ArmRobot.step_rad 的运行时缺省值一致；部署配置覆盖后，扫掠时须通过 --max-step 传入同值。
DEFAULT_MAX_COMMAND_STEP_RAD = 0.1


def _finite_float(value: str) -> float:
    """argparse 浮点类型：拒绝 NaN / Inf，避免非有限频率或力矩比例进入硬件流程。"""
    parsed = float(value)
    if not np.isfinite(parsed):
        raise argparse.ArgumentTypeError("必须是有限数")
    return parsed


def _home_vector(value: str) -> np.ndarray:
    """解析 ``--home`` 的 6 维有限关节向量；在连接硬件前完成校验。"""
    try:
        home = np.asarray(json.loads(value), dtype=np.float64).reshape(-1)
    except (json.JSONDecodeError, TypeError, ValueError) as exc:
        raise argparse.ArgumentTypeError("需要 JSON 格式的 6 个有限数") from exc
    if home.size != 6 or not np.all(np.isfinite(home)):
        raise argparse.ArgumentTypeError("需要 JSON 格式的 6 个有限数")
    return home


def _read_state(controller) -> dict | None:
    """读一次 6 个关节的 ``q`` / ``vel`` / ``tau``（含本次读取耗时 ms）。

    读数走 :meth:`PiperController.get_motor_state_snapshot`（不再自己摸 SDK）：它读的是 SDK 后台
    读取线程已解析好的**缓存帧**，不是请求 / 应答；快照携带六次读取的区间，现场仍要看它能否
    放进 30 Hz。任一关节返回 ``None`` → 本次读数作废（返回 ``None``）。
    """
    states = controller.get_motor_state_snapshot()
    if states is None:
        return None
    return {"q": states.q, "vel": states.vel, "tau": states.tau, "read_ms": states.read_duration_s * 1e3}


def _send_and_wait_stable(
    controller,
    q_target,
    detector,
    *,
    hz,
    max_step=DEFAULT_MAX_COMMAND_STEP_RAD,
    ff=None,
    timeout_s=SETTLE_TIMEOUT_S,
) -> list[dict]:
    """以 ``hz`` 持续重发 ``q_target`` 直到判稳 → 再采一窗样本；超时返回空列表。

    ``move_mit`` 是**直通、无平滑**模式：不重发就等于不通讯，所以判稳前每一拍都要发；本函数
    以上一条已发命令为基准逐拍推进，抵达最终目标前不允许判稳。

    ``ff`` = 可选的 :class:`GravityCompensator`（标定采样时**必须不传**）：传了就按「先读实测 q →
    再算前馈 → 下发」的顺序跑，与运行时控制拍一致。
    """
    detector.reset()
    deadline = time.monotonic() + timeout_s
    command = None
    while time.monotonic() < deadline:
        state = _read_state(controller)
        if state is None:
            debug_print("GRAVITY", "读取电机状态失败，本次读数作废", "ERROR")
            return []
        if command is None:
            command = state["q"].copy()
        command = step_toward(command, q_target, max_step)
        controller.set_joint(command, torque_ff=None if ff is None else ff.torque(state["q"]))
        if not np.array_equal(command, np.asarray(q_target, dtype=np.float64)):
            detector.reset()
        elif detector.update(state["q"], state["vel"], state["tau"]):
            break
        time.sleep(1.0 / hz)
    else:
        return []

    window: list[dict] = []
    for _ in range(DEFAULT_WINDOW):
        state = _read_state(controller)
        if state is None:
            return []
        controller.set_joint(q_target.copy(), torque_ff=None if ff is None else ff.torque(state["q"]))
        if not detector.update(state["q"], state["vel"], state["tau"]):
            debug_print("GRAVITY", "稳态窗口受到运动或力矩扰动，本点作废", "WARNING")
            return []
        window.append(state)
        time.sleep(1.0 / hz)
    return window


def _mode_read(controller, *, seconds, hz) -> int:
    """只读：不发送任何指令，报告读数统计与单次读取耗时。"""
    samples: list[dict] = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        state = _read_state(controller)
        if state is None:
            print("读取失败（某关节返回 None）", file=sys.stderr)
            return 1
        samples.append(state)
        time.sleep(1.0 / hz)
    if not samples:
        print("没有采到样本", file=sys.stderr)
        return 1

    q = np.stack([item["q"] for item in samples])
    vel = np.stack([item["vel"] for item in samples])
    tau = np.stack([item["tau"] for item in samples])
    read_ms = np.array([item["read_ms"] for item in samples])
    print(f"\n[只读 {len(samples)} 拍]")
    for joint in range(6):
        print(
            f"  J{joint + 1}: q={q[:, joint].mean():+.4f}±{q[:, joint].std():.4f} rad  "
            f"|v|max={np.abs(vel[:, joint]).max():.4f} rad/s  "
            f"tau={tau[:, joint].mean():+.3f}±{tau[:, joint].std():.3f} N·m"
        )
    print(
        f"  读取耗时: {read_ms.min():.2f} / {read_ms.mean():.2f} / {read_ms.max():.2f} ms "
        f"(min/mean/max，6 关节一次)；30 Hz 预算 = 33.3 ms"
    )
    print(f"  |tau|max = {np.abs(tau).max():.3f} N·m（t_ff 限幅 ±{T_FF_LIMIT_NM:g} N·m）")
    return 0


def _resolve_params_file(params=None) -> Path:
    """解析 ``--params``：显式存在的文件优先，否则按运行配置名称查找。"""
    if params is None:
        return resolve_config_file(DEFAULT_PARAMS_RELATIVE)
    candidate = Path(params).expanduser()
    if candidate.is_file():
        return candidate.resolve()
    if candidate.is_absolute():
        raise FileNotFoundError(f"参数文件不存在：{candidate}")
    return resolve_config_file(str(params))


def _load_hold_feedforward(alpha, params=None):
    """装载 ``--hold`` 使用的前馈模型；连接硬件前即可完成。"""
    path = _resolve_params_file(params)
    model = load_gravity_params(path)
    if model.is_placeholder:
        print(f"⚠️ {path} 还是占位参数（全 0）：α={alpha:g} 不会有任何效果", file=sys.stderr)
    ff = GravityCompensator(model, alpha=alpha)
    print(f"[前馈] {model.describe()}；α={ff.alpha:g}，限幅 ±{ff.limit:g} N·m")
    return ff


def _mode_hold(controller, *, hz, alpha=0.0, params=None, ff=None) -> int:
    """符号 / 单位自检 + **前馈验收**：以当前实测位形为目标，对比 ``τ_meas`` 与 ``k_p·Δq``。

    ``alpha > 0``（需 ``--params``）时每拍下发 ``t_ff = α·τ̂_g(q_meas)``：同一姿态下跑 α=0 与
    α=1 两次，看 ``k_p·|Δq|`` 降多少——这就是设计里的逐档验收。
    """
    if alpha > 0:
        ff = _load_hold_feedforward(alpha, params) if ff is None else ff
    else:
        if params:
            print("提示：给了 --params 但没有 --alpha > 0，仍按 α=0（纯位置环）跑", file=sys.stderr)
        ff = None

    state = _read_state(controller)
    if state is None:
        print("读取初始位形失败", file=sys.stderr)
        return 1
    target = state["q"].copy()
    window = _send_and_wait_stable(controller, target, SettleDetector(), hz=hz, ff=ff)
    if not window:
        print("未判稳（超时）——检查是否有人 / 外力干扰，或放宽判稳阈值", file=sys.stderr)
        return 1

    stats = window_stats(window)
    kp = np.array([joint.kp for joint in controller.mit_profile.joints], dtype=np.float64)
    sag = target - stats["q"]
    position_torque = kp * sag
    feedforward = np.zeros(6, dtype=np.float64) if ff is None else ff.torque(stats["q"])
    commanded_torque = position_torque + feedforward
    label = f"α={alpha:g}" if ff is not None else "α=0（纯位置环）"
    print(f"\n[符号单位自检 / 前馈验收 {label}] 判稳后窗口 {stats['n']} 拍")
    print("  J   q_des−q_meas(rad)   k_p*(Δq)+t_ff   τ_meas(N·m)   τ_std   同号?")
    agree = 0
    for joint in range(6):
        same_sign = bool(np.sign(commanded_torque[joint]) == np.sign(stats["tau"][joint])) or (
            abs(commanded_torque[joint]) < 0.05 and abs(stats["tau"][joint]) < 0.05
        )
        agree += int(same_sign)
        print(
            f"  {joint + 1}   {sag[joint]:+.4f}            {commanded_torque[joint]:+.3f}         "
            f"{stats['tau'][joint]:+.3f}      {stats['tau_std'][joint]:.3f}   {'✓' if same_sign else '✗'}"
        )
    print(f"  同号关节 {agree}/6；|tau|max={np.abs(stats['tau']).max():.3f} N·m")
    print(
        f"  残余 Σ|k_p·Δq| = {np.sum(np.abs(position_torque)):.3f} N·m，关节 |Δq|max = "
        f"{np.max(np.abs(sag)):.4f} rad（摩擦量级是关键参照）"
    )
    if ff is not None:
        print(f"  窗口均值位形上的 t_ff = {np.round(feedforward, 3).tolist()}")
        print("  ⚠️ 这是**同一姿态**下的对比：请用 α=0 再跑一次本模式，比上面那行「残余 / |Δq|max」")
    if agree < 6:
        print("  ⚠️ 存在不同号关节：读数符号 / 关节序 / 单位需要核对，先不要上重力前馈")
        return 1
    return 0


def _anchor_current_position(controller, ff=None) -> None:
    """退出运动模式前保持当前位形；前馈验收模式继续使用同一补偿，避免突然卸载。"""
    state = _read_state(controller)
    if state is None:
        return
    torque_ff = None if ff is None else ff.torque(state["q"])
    controller.set_joint(state["q"].copy(), torque_ff=torque_ff)
    time.sleep(0.5)


def _mode_sweep(controller, kinematics, args) -> int:
    """扫位形采样（正反两遍）→ 汇总 → 落盘。"""
    state = _read_state(controller)
    if state is None:
        print("读取初始位形失败", file=sys.stderr)
        return 1
    if args.home is not None:
        home = args.home.copy()
    else:
        home = state["q"].copy()

    points, dropped = plan_waypoints(
        home, span=args.span, limits=kinematics.joint_limits, combined=args.combined, seed=args.seed
    )
    print(f"\n[采样] 基准位形: {np.round(home, 4).tolist()}")
    print(
        f"  规划位形 {len(points)} 个（越界丢弃 {len(dropped)} 个: {dropped[:8]}{'...' if len(dropped) > 8 else ''}）"
    )
    print("  ⚠️ 机械臂即将运动：确认无人、急停可达")
    if not points:
        print("没有可用位形（span 太大或基准位形贴近限位）", file=sys.stderr)
        return 2

    samples: list[dict] = []
    dropped_points: list[str] = []
    detector = SettleDetector(DEFAULT_SETTLE)
    interrupted = False
    try:
        for tag, sequence in (("fwd", points), ("rev", list(reversed(points)))):
            for label, target in sequence:
                window = _send_and_wait_stable(controller, target, detector, hz=args.hz, max_step=args.max_step)
                if not window:
                    dropped_points.append(f"{label}[{tag}]")
                    print(f"  · {label}[{tag}] 未判稳 → 丢弃")
                    continue
                stats = window_stats(window)
                samples.append(
                    {
                        "label": label,
                        "direction": tag,
                        "q": stats["q"],
                        "tau": stats["tau"],
                        "tau_std": stats["tau_std"],
                        "vel_absmax": stats["vel_absmax"],
                        "target": target,
                    }
                )
                save_samples(
                    args.out,
                    {
                        "version": 1,
                        "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                        "port": args.port,
                        "role": "follower",
                        "model_sha256": kinematics.model_sha256,
                        "hz": args.hz,
                        "span": args.span,
                        "payload_note": args.payload,
                        "home": home,
                        "limits": np.asarray(kinematics.joint_limits, dtype=np.float64),
                        "samples": samples,
                        "dropped_points": dropped_points,
                        "incomplete": True,
                    },
                )
                print(
                    f"  · {label}[{tag}] q={np.round(stats['q'], 4).tolist()} "
                    f"tau={np.round(stats['tau'], 3).tolist()} std={np.round(stats['tau_std'], 4).tolist()}"
                )
    except KeyboardInterrupt:
        interrupted = True
        print("\n⚠️ 收到中断：已采样本仍会落盘", file=sys.stderr)

    q_values = np.stack([item["q"] for item in samples]) if samples else np.empty((0, 6))
    tau_values = np.stack([item["tau"] for item in samples]) if samples else np.empty((0, 6))
    tau_abs_max = float(np.max(np.abs(tau_values))) if samples else 0.0
    summary = {
        "n": len(samples),
        "tau_abs_max": tau_abs_max,
        "tau_abs_max_joint": int(np.argmax(np.abs(tau_values)) % 6 + 1) if samples else None,
        "tau_abs_max_headroom": T_FF_LIMIT_NM - tau_abs_max,
        "exceeds_t_ff_limit": tau_abs_max > T_FF_LIMIT_NM,
        "q_spread": np.stack([q_values.min(axis=0), q_values.max(axis=0)]) if samples else None,
    }
    payload = {
        "version": 1,
        "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "port": args.port,
        "role": "follower",
        "model_sha256": kinematics.model_sha256,
        "hz": args.hz,
        "span": args.span,
        "payload_note": args.payload,
        "home": home,
        "limits": np.asarray(kinematics.joint_limits, dtype=np.float64),
        "samples": samples,
        "dropped_points": dropped_points,
        "summary": summary,
        "incomplete": interrupted,
    }
    out = save_samples(args.out, payload)
    print(f"\n[汇总] 样本 {summary['n']} 条（丢弃 {len(dropped_points)} 点）→ {out}")
    print(
        f"  |tau|max        : {summary['tau_abs_max']:.3f} N·m @ J{summary['tau_abs_max_joint']}"
        f"（限幅 ±{T_FF_LIMIT_NM:g}，余量 {summary['tau_abs_max_headroom']:+.3f}）"
    )
    if samples:
        spread = np.asarray(summary["q_spread"])
        for joint in range(6):
            print(f"  J{joint + 1} 行程     : {spread[0, joint]:+.3f} … {spread[1, joint]:+.3f} rad")
    if summary["exceeds_t_ff_limit"]:
        print(f"  ⚠️ 有样本 |tau| 超过 ±{T_FF_LIMIT_NM:g} N·m：前馈会被固件削顶（该位形的静差无法靠重力项消除）")
    return 130 if interrupted else (0 if summary["n"] else 1)


def main() -> int:
    parser = argparse.ArgumentParser(description="重力力矩采样：t_ff 重力前馈的辨识数据来源（现场用）")
    parser.add_argument("--port", default="can0", help="CAN 口名（默认 can0；双臂按现场接线填）")
    parser.add_argument(
        "--hz", type=_finite_float, default=DEFAULT_HZ, help=f"下发 / 采样频率（默认 {DEFAULT_HZ:g} Hz）"
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--read", action="store_true", help="只读：不发送任何指令（默认）")
    mode.add_argument("--hold", action="store_true", help="符号单位自检：维持当前位形并比对 τ_meas 与 k_p·Δq")
    mode.add_argument("--sweep", action="store_true", help="扫位形采样（⚠️ 会运动）")
    parser.add_argument("--seconds", type=_finite_float, default=3.0, help="--read 的采样时长（秒）")
    parser.add_argument("--span", type=_finite_float, default=0.3, help="--sweep 每关节摆动幅度（rad）")
    parser.add_argument(
        "--max-step",
        type=_finite_float,
        default=DEFAULT_MAX_COMMAND_STEP_RAD,
        help=("--sweep 每拍最大关节步长（rad；默认 0.1；若部署覆盖 robot.step_rad，必须传入相同值）"),
    )
    parser.add_argument("--combined", type=int, default=0, help="--sweep 额外采的多关节组合点数")
    parser.add_argument("--seed", type=int, default=0, help="多关节组合的随机种子（可复现）")
    parser.add_argument(
        "--home", type=_home_vector, default=None, help="--sweep 基准位形（JSON 6 个数；缺省用当前位形）"
    )
    parser.add_argument(
        "--payload", default="unknown", help="负载备注（bare / gripper / 工件名）：决定这份样本的适用范围"
    )
    parser.add_argument("--out", default="gravity_samples.json", help="--sweep 样本输出路径（JSON）")
    parser.add_argument(
        "--alpha", type=_finite_float, default=0.0, help="--hold 时按 t_ff = α·τ̂_g(q_meas) 下发（0 = 纯位置环对照）"
    )
    parser.add_argument(
        "--params", default=None, help=f"--hold --alpha>0 用的参数文件（缺省 {DEFAULT_PARAMS_RELATIVE}）"
    )
    args = parser.parse_args()
    if args.hz <= 0 or args.seconds <= 0 or args.span <= 0 or args.max_step <= 0 or args.combined < 0 or args.alpha < 0:
        parser.error("--hz / --seconds / --span / --max-step 必须 > 0，--combined / --alpha 必须 >= 0")

    from robot.controller.piper_controller import PiperController  # 现场依赖：仅本机可用

    kinematics = PiperKinematics()
    controller = PiperController("gravity")
    moving = args.hold or args.sweep
    hold_ff = None
    if args.sweep and args.alpha > 0:
        print("⚠️ 标定采样不能开前馈（会采到残差力矩而不是 τ_g）：请用 α=0", file=sys.stderr)
        return 2

    try:
        if args.hold and args.alpha > 0:
            hold_ff = _load_hold_feedforward(args.alpha, args.params)
        controller.connect(port=args.port, role="follower" if moving else "observer")
        if args.hold:
            return _mode_hold(controller, hz=args.hz, alpha=args.alpha, params=args.params, ff=hold_ff)
        if args.sweep:
            return _mode_sweep(controller, kinematics, args)
        return _mode_read(controller, seconds=args.seconds, hz=args.hz)
    finally:
        try:
            if moving and controller.robot is not None:
                _anchor_current_position(controller, hold_ff)
        except Exception as exc:  # noqa: BLE001 清理失败仍必须断开 SDK
            print(f"⚠️ 清理保持失败：{exc}", file=sys.stderr)
        finally:
            try:
                controller.disconnect()
            except Exception as exc:  # noqa: BLE001 不覆盖采样阶段的原始异常
                print(f"⚠️ 断开 SDK 失败：{exc}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
