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

import functools
import math
import time
from typing import Any, NamedTuple

import numpy as np
from config import resolve_config_file
from utils.data_handler import debug_print, set_log_level
from utils.recording_contract import recording_real_array

from robot.dynamics.gravity import (
    DEFAULT_ALPHA,
    DEFAULT_PARAMS_RELATIVE,
    T_FF_LIMIT_NM,
    GravityCompensator,
    load_gravity_params,
    resolve_arm_config,
)
from robot.kinematics import IkResult, PiperKinematics, pose6_to_pose7, pose7_to_pose6, solve_ik

from .controller import Controller
from .piper_mit_profiles import DEFAULT_MIT_PROFILE, MitProfile, resolve_mit_profiles

# The hardware SDK is optional for configuration, discovery and offline control tests.
AgxArmFactory = None
ArmModel = None
create_agx_arm_config = None

# 单个共享 MotrixSim MJCF 模型：位姿→关节解算、关节→位姿正解和下发前裁切共用它。
# SceneData 按线程隔离，因此双臂的观察线程与控制线程不会共享可变仿真状态。
_KINEMATICS = PiperKinematics()


def _scalar(value) -> float:
    """保留控制/标定路径的 SDK 标量解码约定。"""
    return float(np.asarray(value, dtype=np.float64).reshape(-1)[0])


def _recording_scalar(value) -> float:
    """接收 SDK 的实数标量或一维单元素序列，拒绝有损转换。"""
    values = recording_real_array(value)
    if values.shape not in ((), (1,)):
        raise ValueError("motor state field must be a real scalar or one-element vector")
    result = float(values.item())
    if not np.isfinite(result):
        raise ValueError("motor state field must be finite")
    return result


class MotorStateSnapshot(NamedTuple):
    """控制器组装的一次电机状态读取；不是硬件原子快照。

    ``read_started_s`` / ``read_finished_s`` 使用单调时钟，界定六个 SDK 缓存读取发生的区间；
    它们不代表 CAN 帧自身的采样时间。位置单位 rad、速度 rad·s⁻¹、力矩 N·m。
    """

    q: np.ndarray
    vel: np.ndarray
    tau: np.ndarray
    read_started_s: float
    read_finished_s: float

    @property
    def read_duration_s(self) -> float:
        return self.read_finished_s - self.read_started_s


def _require_robot(method):
    """方法装饰器：调用前统一校验 self.robot 已连接，未连接则抛出统一错误。

    避免每个方法里重复 ``if self.robot is None: raise ...``。
    """

    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        if self.robot is None:
            raise RuntimeError(f"{self.name}: Piper is not set up. Call connect() first.")
        return method(self, *args, **kwargs)

    return wrapper


class PiperController(Controller):
    """Piper component: route targets, tick rate limits, and communicate with the SDK.

    Pose targets use the same FK/IK model and joint command path as joint targets.
    ``set_joint`` applies joint limits and optional MIT gravity feed-forward.
    """

    KIND = "arm"
    REQUIRES_TICK = True
    OBSERVATIONS = ("joint", "gripper", "pose", "control", "motor_telemetry")
    FRAMES = {"pose": "arm_base"}
    OPERATIONS = ("joint_target", "joint_delta", "gripper_target", "pose_target", "pose_delta")

    def __init__(self, name="piper_controller", config: dict[str, Any] | None = None):
        super().__init__(name)
        self._assembly_config = config
        if config is not None:
            if not isinstance(config, dict) or set(config) - {"driver", "port", "role", "firmware", "control"}:
                raise ValueError(f"controller {name!r} has invalid config")
            if config.get("driver", "piper") != "piper":
                raise ValueError(f"controller {name!r} requires driver piper")
            port = config.get("port")
            if not isinstance(port, str) or not port.strip():
                raise ValueError(f"controller {name!r} requires a nonempty port")
            role = config.get("role", "follower")
            self.configured_role = role
            self.firmware = config.get("firmware", "v188")
            if role not in {"leader", "follower", "observer"}:
                raise ValueError(f"controller {name!r} has invalid role {role!r}")
            control = config.get("control", {})
            if not isinstance(control, dict) or set(control) - {
                "mode",
                "max_joint_speed_rad_s",
                "init_joint",
                "mit",
                "gravity",
                "ik",
            }:
                raise ValueError(f"controller {name!r} has invalid control config")
            self.configured_mode = control.get("mode", "mit")
            if self.configured_mode not in {"mit", "joint"}:
                raise ValueError(f"controller {name!r} has invalid mode {self.configured_mode!r}")
            speed = control.get("max_joint_speed_rad_s")
            if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not math.isfinite(speed) or speed <= 0:
                raise ValueError(f"controller {name!r} requires positive finite max_joint_speed_rad_s")
            self.max_joint_speed_rad_s = float(speed)
            self.init_joint = self._vector(control["init_joint"], 6, "init_joint") if "init_joint" in control else None
            if self.init_joint is not None and (role != "follower" or not _KINEMATICS.within_limits(self.init_joint)):
                raise ValueError(f"controller {name!r} init_joint requires a follower and valid joint limits")
            self.configured_mit_profile = resolve_mit_profiles({"mit": control.get("mit", {})}, (name,))[name]
            self.configured_gravity = control.get("gravity")
            self.ik_config = control.get("ik", {})
            if not isinstance(self.ik_config, dict):
                raise ValueError(f"controller {name!r} control.ik must be a mapping")
        else:
            self.ik_config = {}
            self.init_joint = None
        self._target_joint: np.ndarray | None = None
        self._commanded_joint: np.ndarray | None = None
        self._target_gripper: float | None = None
        self._commanded_gripper: float | None = None
        self.robot = None
        self.gripper = None
        self.port: str = port if config is not None else "can0"
        self.ctrl_mode: str = "mit"  # 下发通路：``mit``（缺省，力矩环）或 ``joint``（SDK 位置速度模式）
        self.mit_profile: MitProfile = DEFAULT_MIT_PROFILE
        self.role: str = role if config is not None else "follower"
        self.OPERATIONS = type(self).OPERATIONS if self.role == "follower" else ()
        self._limit_warned: tuple[int, ...] | None = None  # 限位告警去重（同一组超限关节只打一条）
        # 重力前馈（可选，缺省 None = 纯位置环）：装载见 enable_gravity_compensation()
        self.gravity: GravityCompensator | None = None
        self._gravity_warned: str | None = None  # 前馈降级 / 限幅告警去重（同一原因只打一条）
        self._motor_state_warning_at = float("-inf")
        self.last_tau_ff: np.ndarray | None = None
        self.tau_ff_valid = False

    def connect(
        self,
        port: str = "can0",
        ctrl_mode: str = "mit",
        role: str = "follower",
        firmware: str = "v188",
        mit_profile: MitProfile = DEFAULT_MIT_PROFILE,
        gravity: dict | None = None,
    ):
        if self._assembly_config is not None:
            port = self.port
            ctrl_mode = self.configured_mode
            role = self.configured_role
            firmware = self.firmware
            mit_profile = self.configured_mit_profile
            gravity = self.configured_gravity
        if role not in {"leader", "follower", "observer"}:
            raise ValueError(f"Unknown Piper role {role!r}; expected leader, follower or observer")
        if ctrl_mode not in {"mit", "joint"}:
            raise ValueError(f"Unknown Piper control mode {ctrl_mode!r}; expected mit or joint")
        self.port = port
        self.ctrl_mode = ctrl_mode
        self.mit_profile = mit_profile

        # 配置解析 / 参数装载不依赖 SDK，必须在接触硬件前完成。配置错误应当让启动直接失败，
        # 而不是在 follower 已切模式并使能后才抛异常。未配置时也清掉旧状态，避免重连沿用前次前馈。
        self.gravity = None
        self._gravity_warned = None
        self._motor_state_warning_at = float("-inf")
        self.last_tau_ff = None
        self.tau_ff_valid = False
        if gravity is not None and role == "follower":
            self.enable_gravity_compensation(gravity)

        global AgxArmFactory, ArmModel, create_agx_arm_config
        if AgxArmFactory is None:
            from pyAgxArm import AgxArmFactory as factory
            from pyAgxArm import ArmModel as model
            from pyAgxArm import create_agx_arm_config as create_config

            AgxArmFactory, ArmModel, create_agx_arm_config = factory, model, create_config
        cfg = create_agx_arm_config(robot=ArmModel.PIPER, firmeware_version=firmware, channel=port)
        self.robot = AgxArmFactory.create_arm(cfg)
        try:
            if role != "observer":
                self.robot.set_joint_limits_enabled(True)
                self.gripper = self.robot.init_effector(self.robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
            self.robot.connect(start_read_thread=True)
            self.role = role
            self.OPERATIONS = type(self).OPERATIONS if role == "follower" else ()

            if role == "leader":
                self.robot.set_leader_mode()
                debug_print(self.name, f"Connected to Piper on port {port} as LEADER", "INFO")
            elif role == "follower":
                self.robot.set_follower_mode()
                while not self.robot.enable():
                    time.sleep(0.01)
                debug_print(self.name, f"Connected to Piper on port {port} as FOLLOWER", "INFO")
            else:
                debug_print(self.name, f"Connected to Piper on port {port} as read-only OBSERVER", "INFO")
        except BaseException:
            try:
                self.disconnect()
            except Exception as cleanup_error:  # noqa: BLE001 保留原始连接异常；句柄仍在，可由上层重试
                debug_print(self.name, f"Piper connect rollback failed on port {port}: {cleanup_error}", "ERROR")
            raise

    @_require_robot
    def set_leader_mode(self):
        """切换为 Leader（主臂）模式：之后用 get_leader_joint_angles() 读取主臂关节。"""
        self._require_role_switchable()
        self.tau_ff_valid = False
        self.robot.set_leader_mode()
        self.role = "leader"
        self.OPERATIONS = ()
        debug_print(self.name, f"Piper on port {self.port} switched to leader mode", "INFO")

    @_require_robot
    def set_follower_mode(self):
        """切换为 Follower（从臂）模式：接收总线上 Leader（主臂）的角度用于跟随。"""
        self._require_role_switchable()
        self.tau_ff_valid = False
        self.robot.set_follower_mode()
        self.role = "follower"
        self.OPERATIONS = type(self).OPERATIONS
        debug_print(self.name, f"Piper on port {self.port} switched to follower mode", "INFO")

    @_require_robot
    def get_leader_joint_angles(self):
        angles = self.robot.get_leader_joint_angles()
        if angles is None:
            debug_print(self.name, "Failed to get leader joint angles")
            return None
        return np.array(angles.msg)

    @_require_robot
    def move_leader_to_home(self):
        self._require_writable_connection()
        self.tau_ff_valid = False
        self.robot.move_leader_to_home()
        debug_print(self.name, "Leader moving to home (0 point)", "INFO")

    @_require_robot
    def restore_leader_drag_mode(self):
        self._require_writable_connection()
        self.tau_ff_valid = False
        self.robot.restore_leader_drag_mode()
        debug_print(self.name, "Leader restored to zero-gravity drag mode", "INFO")

    @_require_robot
    def set_speed_percent(self, percent: int = 100):
        """设置运行速度百分比（位置速度模式 move_j/move_p/move_l/move_c 生效，范围 0~100）。"""
        self._require_writable_connection()
        self.robot.set_speed_percent(percent)
        debug_print(self.name, f"Set speed percent to {percent}", "INFO")

    @_require_robot
    def get_arm_status(self):
        return self.robot.get_arm_status()

    def disconnect(self):
        self._target_joint = None
        self._commanded_joint = None
        self._target_gripper = None
        self._commanded_gripper = None
        self.tau_ff_valid = False
        if self.robot is not None:
            robot = self.robot
            robot.disconnect()
            self.robot = None
            self.gripper = None
            debug_print(self.name, f"Disconnected from Piper on port {self.port}", "INFO")

    @staticmethod
    def _vector(value: Any, length: int, label: str) -> np.ndarray:
        vector = np.asarray(value, dtype=np.float64)
        if vector.shape != (length,) or not np.all(np.isfinite(vector)):
            raise ValueError(f"{label} must contain exactly {length} finite values")
        return vector.copy()

    def capture_sample(self) -> tuple[np.ndarray, np.ndarray]:
        """Return measured state and the most recently submitted command."""
        joint = self.read("joint")
        gripper = self.read("gripper")
        state = np.append(joint, gripper)
        command = np.append(
            self._commanded_joint if self._commanded_joint is not None else joint,
            self._commanded_gripper if self._commanded_gripper is not None else gripper,
        )
        return state, command

    def read(self, observation: str) -> Any:
        if observation == "joint":
            return self._vector(self.get_joint(), 6, "joint observation")
        if observation == "gripper":
            value = float(self.get_gripper())
            if not math.isfinite(value):
                raise ValueError("gripper observation must be finite")
            return value
        if observation == "pose":
            return self._vector(self.joint_to_pose(self.read("joint")), 6, "pose observation")
        if observation == "control":
            return self.control_detail
        if observation == "motor_telemetry":
            snapshot = self.get_motor_telemetry_snapshot()
            if snapshot is None:
                return None
            tau_ff = self.last_tau_ff if self.tau_ff_valid else None
            return {
                "position": snapshot.q.tolist(),
                "velocity": snapshot.vel.tolist(),
                "torque": snapshot.tau.tolist(),
                "tau_ff": None if tau_ff is None else tau_ff.tolist(),
            }
        raise ValueError(f"unknown observation {observation!r}")

    def execute(self, operation: str, target: Any) -> dict[str, str]:
        if operation not in self.OPERATIONS:
            raise ValueError(f"unknown operation {operation!r}")
        if operation == "joint_target":
            self._target_joint = self._vector(target, 6, "joint target")
        elif operation == "joint_delta":
            current = self._target_joint if self._target_joint is not None else self.read("joint")
            self._target_joint = current + self._vector(target, 6, "joint delta")
        elif operation in {"pose_target", "pose_delta"}:
            pose = self._vector(target, 6, "pose target")
            seed = self._commanded_joint if self._commanded_joint is not None else self.read("joint")
            if operation == "pose_delta":
                base_joint = self._target_joint if self._target_joint is not None else seed
                pose += self._vector(self.joint_to_pose(base_joint), 6, "target pose")
                pose[3:] = (pose[3:] + np.pi) % (2 * np.pi) - np.pi
                seed = base_joint
            result = self.pose_to_joint(pose, seed=seed, **self.ik_config)
            if not result.ok or result.q is None:
                raise ValueError(f"IK failed: {result.describe()}")
            self._target_joint = self._vector(result.q, 6, "IK result")
        elif operation == "gripper_target":
            if isinstance(target, bool) or not isinstance(target, (int, float)) or not math.isfinite(target):
                raise ValueError("gripper target must be finite")
            if not 0 <= target <= 1:
                raise ValueError("gripper target must be within [0, 1]")
            self._target_gripper = float(target)
        return {"state": "accepted"}

    def tick(self, dt: float) -> None:
        if self._target_joint is not None:
            current = self._commanded_joint if self._commanded_joint is not None else self.read("joint")
            max_step = self.max_joint_speed_rad_s * dt
            candidate = current + np.clip(self._target_joint - current, -max_step, max_step)
            applied = self.set_joint(candidate)
            self._commanded_joint = self._vector(applied, 6, "applied joint")
            limits = _KINEMATICS.joint_limits
            reachable_target = np.clip(self._target_joint, limits[:, 0], limits[:, 1])
            if np.array_equal(self._commanded_joint, reachable_target):
                self._target_joint = None
        if self._target_gripper is not None:
            self.set_gripper(self._target_gripper)
            self._commanded_gripper = self._target_gripper
            self._target_gripper = None

    def stop(self) -> None:
        self._target_joint = None
        self._target_gripper = None

    def reset(self) -> bool:
        if self.init_joint is None or self.role != "follower":
            return False
        self.stop()
        self.execute("joint_target", self.init_joint)
        return True

    @_require_robot
    def get_joint(self):
        joint_angles = None
        if self.role == "leader":
            joint_angles = self.robot.get_leader_joint_angles()
        elif self.role in {"follower", "observer"}:
            joint_angles = self.robot.get_joint_angles()

        if joint_angles is None:
            debug_print(self.name, "Failed to get joint angles")
            return None
        return np.array(joint_angles.msg)

    @_require_robot
    def get_position(self):
        """读取 SDK 法兰位姿（米 / 弧度；兼容 / 标定接口；运行时应使用同源 FK）。"""
        flange_pose = self.robot.get_flange_pose()
        if flange_pose is None:
            debug_print(self.name, "Failed to get flange pose")
            return None
        return np.array(flange_pose.msg)

    @_require_robot
    def get_motor_state_snapshot(self) -> MotorStateSnapshot | None:
        """组装一次 6 关节实测 ``q`` / ``vel`` / ``tau``；任一关节拿不到 → ``None``。

        读取 SDK 缓存，返回六次读取的单调时钟区间；不保证硬件原子同拍。
        """
        return self._read_motor_state_snapshot(_scalar)

    @_require_robot
    def get_motor_telemetry_snapshot(self) -> MotorStateSnapshot | None:
        """录制专用严格解码；不改变重力/标定快照的兼容行为。"""
        return self._read_motor_state_snapshot(_recording_scalar)

    def _read_motor_state_snapshot(self, decode) -> MotorStateSnapshot | None:
        q = np.zeros(6, dtype=np.float64)
        vel = np.zeros(6, dtype=np.float64)
        tau = np.zeros(6, dtype=np.float64)
        read_started_s = time.monotonic()
        try:
            for index in range(6):
                state = self.robot.get_motor_states(index + 1)
                if state is None:
                    raise RuntimeError(f"J{index + 1} state unavailable")
                for field, values in (("position", q), ("velocity", vel), ("torque", tau)):
                    try:
                        values[index] = decode(getattr(state.msg, field))
                    except Exception as exc:  # noqa: BLE001 SDK 帧字段异常同样属于单拍读失败
                        raise ValueError(f"J{index + 1} {field}: {exc}") from exc
            if not all(np.all(np.isfinite(values)) for values in (q, vel, tau)):
                raise ValueError("motor state contains non-finite values")
        except Exception as exc:  # noqa: BLE001 SDK / 缓存帧异常属于可恢复的单拍读失败
            reason = str(exc) or exc.__class__.__name__
            now = time.monotonic()
            if now - self._motor_state_warning_at >= 5.0:
                self._motor_state_warning_at = now
                debug_print(self.name, f"Failed to read motor states: {reason}", "WARNING")
            return None
        read_finished_s = time.monotonic()
        return MotorStateSnapshot(
            q=q,
            vel=vel,
            tau=tau,
            read_started_s=read_started_s,
            read_finished_s=read_finished_s,
        )

    # ---- 运动学转换（**静态纯函数**，无实例状态；robot 层调用）------------------------
    @staticmethod
    def joint_to_pose(q: np.ndarray) -> np.ndarray:
        """正解：关节角 → 末端位姿 ``[x, y, z, roll, pitch, yaw]``（米 / 弧度）。

        与 ``pose_to_joint()`` 共用同一个运动学模型，所以「读到的位姿」与「下发的目标」同系可闭合。
        """
        values = np.asarray(q, dtype=np.float64).reshape(-1)
        if values.shape != (_KINEMATICS.DOF,) or not np.all(np.isfinite(values)):
            raise ValueError("joint vector must contain exactly six finite values")
        return pose7_to_pose6(_KINEMATICS.pose(values))

    @staticmethod
    def pose_to_joint(
        pose: np.ndarray,
        seed: np.ndarray | None = None,
        fallback_seeds: tuple[np.ndarray, ...] = (),
        **ik_config,
    ) -> IkResult:
        """位姿 → 关节目标（**只解算、不下发**）：调用方拿 ``IkResult.q`` 去写控制目标，
        之后逐拍 ``set_joint()``——位姿目标与关节目标因此在控制链路上走**同一条**通路，
        且解算只发生在这个调用里（不进控制拍）。

        解算失败不抛错（返回 ``ok=False`` + 原因，由调用方决定拒绝还是保持原目标）；
        ``seed`` 缺省零位形（离当前位形越近，解越“就近”），``ik_config`` 可覆盖
        ``solve_ik`` 的缺省参数（``pos_tol`` / ``rot_tol`` / ``max_iters`` / ``step_size`` / ``damping``）。
        """
        start = np.zeros(_KINEMATICS.DOF) if seed is None else seed
        try:
            target = pose6_to_pose7(pose)
        except (TypeError, ValueError, OverflowError):
            return IkResult(False, None, float("inf"), float("inf"), 0, "bad_input")
        return solve_ik(_KINEMATICS, target, start, fallback_seeds=fallback_seeds, **ik_config)

    @_require_robot
    def set_pose(self, pose: np.ndarray) -> None:
        """兼容旧接口：用 SDK ``move_p`` 下发法兰位姿（米 / 弧度）。

        新运行时应先用 ``pose_to_joint()`` 解算，再走 ``set_joint()``；该包装仅为不破坏既有
        控制器调用方。SDK 自己负责位姿范围校验与运动模式切换。
        """
        self._require_motion_connection()
        values = np.asarray(pose, dtype=np.float64).reshape(-1)
        if values.size != 6 or not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: pose must contain six finite values in metres/radians")
        self.tau_ff_valid = False
        self.robot.move_p(values.tolist())
        self.last_tau_ff = None
        debug_print(self.name, f"set pose to {values}", "DEBUG")

    @_require_robot
    def get_gripper(self):
        gripper_state = None
        if self.role == "leader":
            gripper_state = self.gripper.get_gripper_ctrl_states()
        elif self.role == "follower":
            gripper_state = self.gripper.get_gripper_status()

        if gripper_state is None:
            debug_print(self.name, "Failed to get gripper status")
            return None
        return np.clip(gripper_state.msg.value * 10, 0, 1)

    @_require_robot
    def set_joint(self, joint: np.ndarray, torque_ff: np.ndarray | None = None) -> np.ndarray:
        """下发关节命令（MIT：``p_des`` + 固定 ``kp`` / ``kd``）。

        ``torque_ff`` = 可选的**前馈力矩**（6 维，Nm）：显式传入优先；不传则用**重力前馈**
        （已装载时每拍取实测 ``q`` 算 ``α·τ̂_g(q)``），两者都没有则用 MIT 配置的 ``t_ref``（= 0）。
        新运行时关节链路与 ``move_p`` 无关（``move_mit`` 与 ``move_j`` / ``move_p`` 是 SDK 的互斥
        运动模式，不应与仅供旧调用方使用的 ``set_pose()`` 兼容入口交替下发）。

        **下发前逐关节裁到软限位**（``_KINEMATICS.joint_limits``，与解算/正解同一份表）：SDK 的
        ``set_joint_limits_enabled(True)`` 对越界值会报错并打印，先裁切就不给它报错的机会；
        确实裁到时打一条 WARNING（同一组超限关节只打一条，30Hz 调用不会刷屏）。
        关节与前馈力矩任一值为 NaN / Inf 时整条拒绝，绝不把非有限数交给硬件 SDK；
        ``torque_ff`` 仅在 MIT 模式有效，其他控制模式传入时显式拒绝。
        输入会先规范化为 float64 副本，避免整型动作在软限位裁切时截断浮点边界。
        返回值是经过软限位裁切、实际交给 SDK 的关节命令。
        """
        self._require_motion_connection()
        joint = np.asarray(joint, dtype=np.float64).reshape(-1)
        if joint.shape[0] != 6:
            raise ValueError(f"{self.name}: set_joint() input size must be 6")
        if not np.all(np.isfinite(joint)):
            raise ValueError(f"{self.name}: refusing non-finite joint target")
        if torque_ff is None and self.gravity is not None and self.gravity.active and self.ctrl_mode == "mit":
            # 重力前馈：只有真正生效时才覆盖 profile.t_ref；异常时本拍前馈降级为 0。
            torque_ff = self._gravity_torque_ff()
        if torque_ff is not None:
            torque_ff = np.asarray(torque_ff, dtype=np.float64).reshape(-1)
            if torque_ff.shape[0] != 6:
                raise ValueError(f"{self.name}: set_joint() torque_ff size must be 6")
            if not np.all(np.isfinite(torque_ff)):
                raise ValueError(f"{self.name}: refusing non-finite torque feed-forward")
            if self.ctrl_mode != "mit":
                raise ValueError(f"{self.name}: torque feed-forward is only supported in mit mode")
        # 显式限位判断（越界值一帧都不下发给 SDK）
        limits = _KINEMATICS.joint_limits
        clipped = np.clip(joint, limits[:, 0], limits[:, 1])
        if not np.array_equal(clipped, joint):
            self._warn_joint_limits(joint, clipped)
            joint = clipped
        else:
            self._limit_warned = None  # 回到限位内：下次超限重新告警一条

        if self.ctrl_mode == "mit":
            effective_tau_ff = np.asarray(
                [
                    params.t_ref if torque_ff is None else float(torque_ff[i])
                    for i, params in enumerate(self.mit_profile.joints)
                ],
                dtype=np.float64,
            )
            self.tau_ff_valid = False
            for i in range(6):
                params = self.mit_profile.joints[i]
                self.robot.move_mit(
                    joint_index=i + 1,
                    p_des=joint[i],
                    v_des=params.vel_ref,
                    kp=params.kp,
                    kd=params.kd,
                    t_ff=float(effective_tau_ff[i]),
                )
            self.last_tau_ff = effective_tau_ff.copy()
            self.tau_ff_valid = True
        elif self.ctrl_mode == "joint":
            self.tau_ff_valid = False
            self.robot.move_j(joint.tolist())
            self.last_tau_ff = None
        else:
            raise RuntimeError(f"{self.name}: unsupported control mode {self.ctrl_mode!r}")

        debug_print(self.name, f"set joint to {joint}", "DEBUG")
        return joint.copy()

    def _warn_joint_limits(self, requested: np.ndarray, clipped: np.ndarray) -> None:
        """关节目标超出软限位：告警一条（**同一组超限关节只打一条**，避免 30Hz 刷屏）。

        日志里同时给原始值与裁剪后的值——现场一眼能看出是「模型给的目标越界」而不是「机械臂没动」。
        """
        over = tuple(index for index in range(6) if requested[index] != clipped[index])
        if over == self._limit_warned:
            return
        self._limit_warned = over
        names = [f"j{index + 1}" for index in over]
        debug_print(
            self.name,
            f"joint target clipped to limits on {names}: "
            f"{np.round(np.asarray(requested, dtype=np.float64), 4).tolist()} -> "
            f"{np.round(np.asarray(clipped, dtype=np.float64), 4).tolist()}",
            "WARNING",
        )

    # ---- 重力前馈（可选：t_ff = α·τ̂_g(q_meas)，见 wiki/design/robot_pipeline_impedance.md）----
    def enable_gravity_compensation(self, section: dict | None) -> bool:
        """按 ``robot.gravity`` 配置装载重力前馈。

        配置形状或数值非法时立即抛出 ``ValueError``，避免带着错误安全参数启动；参数文件缺失、
        不兼容或无法读取时才降级为「无前馈」并告警一条。

        配置形状（``robot.gravity``；同型号 Piper 可共享一份参数，需要更高精度时再逐臂覆盖）：

        - ``enabled``（缺省 true）、``alpha``（缺省 1.0）、``t_ff_limit``（缺省 16 N·m，只能收紧）；
        - ``params``：参数文件路径（相对配置目录）；可写成字符串（各臂共用）或
          ``{<臂名>: 路径, default: 路径}``（逐臂覆盖）；缺省 ``gravity/piper_6dof.json``；
        - ``arms.<控制器名>``：该臂的覆盖（如 ``arms.left.params``）。

        返回是否装载了模型（**显式提供的全 0 占位参数也返回 True**，但
        ``GravityCompensator.active`` 为 False）。随包参数是实机标定产物（秩不足，采样域内可用）；
        缺文件或模型不匹配会直接禁用前馈，不会自动选择另一份占位文件。
        """
        self.gravity = None
        resolved = resolve_arm_config(section, self.name)
        if not resolved["enabled"]:
            debug_print(self.name, "重力前馈未启用（robot.gravity.enabled = false）：t_ff 恒为 0", "INFO")
            return False
        alpha = resolved.get("alpha", DEFAULT_ALPHA)
        limit = resolved.get("t_ff_limit", T_FF_LIMIT_NM)
        if limit > T_FF_LIMIT_NM:
            debug_print(
                self.name,
                f"重力前馈上限配置 {limit:g} N·m > 固件限幅 {T_FF_LIMIT_NM:g} N·m，已收紧到固件限幅",
                "WARNING",
            )
        params_name = resolved.get("params", DEFAULT_PARAMS_RELATIVE)
        try:
            path = resolve_config_file(params_name)
        except ValueError as exc:
            raise ValueError(f"robot.gravity.params 路径不合法：{params_name!r}") from exc
        except Exception as exc:  # noqa: BLE001 参数缺失属于可恢复的装载失败
            debug_print(self.name, f"重力前馈未启用（参数装载失败：{exc}）：t_ff 恒为 0", "WARNING")
            return False
        try:
            model = load_gravity_params(path, source_name=params_name)
        except Exception as exc:  # noqa: BLE001 参数不可用不是致命错误：不装前馈也要能跑
            debug_print(self.name, f"重力前馈未启用（参数装载失败：{exc}）：t_ff 恒为 0", "WARNING")
            return False
        self.gravity = GravityCompensator(model, alpha=alpha, limit=limit, enabled=True)
        debug_print(
            self.name,
            f"重力前馈已装载：{model.describe()}；α={self.gravity.alpha:g}，限幅 ±{self.gravity.limit:g} N·m",
            "WARNING" if model.is_placeholder else "INFO",
        )
        return True

    # ---- 控制模式（采集 JSON 的单一出处：ArmRobot.control_layout() 取它）--------------------
    @property
    def control_mode(self) -> str:
        """本控制器的控制模式：``read_only`` / ``joint`` / ``mit+gravity`` / ``mit``。

        **先判通路再判前馈**：``joint`` 走 ``move_j``、**不下发 ``t_ff``**（重力前馈在该通路
        不生效），所以不能只看是否装载了重力模型。``read_only`` = 主手或 observer，从不由
        ``set_joint`` 下发——采集 JSON 只记录执行控制器（主手不入表，见
        ``ArmRobot.control_layout()``）。
        """
        if self.role in {"leader", "observer"}:
            return "read_only"
        if self.ctrl_mode == "joint":
            return "joint"
        if self.gravity is not None and self.gravity.active:
            return "mit+gravity"
        return "mit"

    @property
    def control_detail(self) -> dict:
        """控制模式明细（→ 采集 JSON 的 ``control``）：模式 + 通路 + 角色 + 前馈决策依据。

        ``gravity`` 只报可复现的静态配置事实，不把运行期诊断计数写进 episode 元信息。
        """
        return {
            "mode": self.control_mode,
            "ctrl_mode": self.ctrl_mode,
            "role": self.role,
            "mit_profile": self.mit_profile.name if self.ctrl_mode == "mit" else None,
            "mit_params": self.mit_profile.params() if self.ctrl_mode == "mit" else None,
            "gravity": None
            if self.gravity is None
            else {
                "active": self.gravity.active,
                "alpha": self.gravity.alpha,
                "limit_nm": self.gravity.limit,
                "params": self.gravity.model.source_name,
                "placeholder": self.gravity.model.is_placeholder,
            },
        }

    def _gravity_torque_ff(self) -> np.ndarray:
        """取本拍重力前馈（6 维，N·m）。

        本方法只在补偿器生效时调用；读数不可用或模型异常时返回全 0，
        本拍退回纯位置环并告警一条（同一原因只打一条）。
        """
        assert self.gravity is not None and self.gravity.active
        states = self.get_motor_state_snapshot() if self.robot is not None else None
        tau = self.gravity.note_failure("电机状态不可用") if states is None else self.gravity.torque(states.q)
        self._warn_gravity_note()
        return tau

    def _warn_gravity_note(self) -> None:
        """前馈降级 / 限幅时告警一条（**只在原因变化时**打印，30 Hz 不刷屏）。"""
        assert self.gravity is not None
        note = self.gravity.last_note
        if note == self._gravity_warned:
            return
        self._gravity_warned = note
        if note is not None:
            debug_print(self.name, f"重力前馈：{note}", "WARNING")

    @_require_robot
    def set_gripper(self, gripper: float):
        """下发夹爪目标：入参为归一化开合度 [0, 1]（越界裁切，policy 输出无界属常态）。

        ``move_gripper_m`` 取米（行程 0.1 m）→ 归一化值 / 10；与 ``get_gripper`` 的
        ``* 10`` 互为逆变换。
        """
        self._require_motion_connection()
        gripper = float(gripper)
        if not np.isfinite(gripper):
            raise ValueError("gripper target must be finite")
        gripper = float(np.clip(gripper, 0, 1))
        self.gripper.move_gripper_m(gripper / 10)
        debug_print(self.name, f"set gripper to {gripper}", "DEBUG")

    def _require_motion_connection(self) -> None:
        if self.role != "follower":
            raise RuntimeError(f"{self.name}: {self.role} connection is read-only")

    def _require_writable_connection(self) -> None:
        if self.role == "observer":
            raise RuntimeError(f"{self.name}: observer connection is read-only")

    def _require_role_switchable(self) -> None:
        if self.role == "observer":
            raise RuntimeError(f"{self.name}: observer connection cannot switch hardware roles; reconnect instead")

    @_require_robot
    def emergency_stop(self):
        """硬件急停（断电 e-stop）：安全例外，observer 也允许触发；当前无调用方，保留待后续接入。"""
        self.tau_ff_valid = False
        self.robot.electronic_emergency_stop()


if __name__ == "__main__":
    set_log_level("DEBUG")

    controller = PiperController("robot_controller")
    controller.connect(port="can_left")

    state = controller.get_joint()
    print(f"Initial joint: {state}")

    controller.set_gripper(0.99)
    for i in range(40):
        controller.set_joint(np.array([0.036, 0.046, -0.407, -0.081, 0.471, 0.216]))
        time.sleep(0.05)  # Wait for the commands to take effect

    controller.set_joint(np.array([0.036, 0.046, -0.407, -0.081, 0.471, 0.216]))
    time.sleep(1)  # Wait for the commands to take effect
    state = controller.get_joint()
    print(f"Joint after commands: {state}")
