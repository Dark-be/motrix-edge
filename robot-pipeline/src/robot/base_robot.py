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

"""BaseRobot —— 机器人基类（**无 profile**；obs/action 形态由各机器人类常量固定）。

机器人是「会动」的一层：持有 ``action``（当前指令）与 ``target_action``（目标），由运行
环境（env）控制线程每拍调用 ``step()``，关节限速接近 target、夹爪直接跟随并执行。本基类**不依赖
motrix_edge.profile**——每个机器人的 obs/action 形态（动作维度 / 相机布局）由子类
**类常量固定声明**，与对应 adapter 协定一致。

约定：
- **扁平动作**：公开兼容向量按臂交错为 ``[joint..., gripper]``；内部关节段和夹爪段分开保存。
  例：双臂内部为 ``JOINT = 12``、``GRIPPER = 2``，公开向量仍为 14 维。
- **原始观测缓存**：``sample_state()`` / ``build_observation()``（单线程调试可用 ``get_observation()``）
  产出 ``{observations/qpos, action, timestamp}``，支持位姿的机器人另含 ``observations/pose``；
  支持位姿动作的机器人还含 ``observations/pose_target``——
  ``observations/qpos``（**状态**）与 ``action``（**本拍实际执行指令**）**同维同布局**：都按**每臂「关节 + 夹爪」**
  交错展开；实测位姿另占公开键（每臂 6 维、不交错）。键名复用
  adapter 契约常量（``KEY_QPOS`` / ``KEY_POSE`` / ``KEY_POSE_TARGET`` / ``CAMERA_PREFIX`` /
  ``KEY_TIMESTAMP``）；
  robot server（contract_server）据此组装 standard_obs 并写入共享内存。
- **多频运行时**：控制线程按低频主臂目标逐拍 ``step()`` 限速推进，并在同一 worker 的状态拍
  调用 ``sample_state_event()``；逐相机 worker 读取 raw RGB 与源头时间，观测线程用
  ``build_observation(frames)`` 组合最新缓存。运行时没有观测线程现场整帧取相机的回退路径。
- **名字**：展示名取配置 ``robot.name``，缺省回退类常量 ``NAME``（机型默认名）——同型号多机在
  配置里命名区分（如 ``dual_piper_pc16``）。
- **硬件接线只在配置里**：控制器端口 / 相机设备来自 ``robot.ports`` / ``robot.cameras``（键清单
  由子类声明）；**值必填**，缺失 / 空串 → 构造即报错。代码不内置现场值，**也不虚构占位值**
  （写假序列号只会把错误推迟到 SDK「找不到设备」）。详见 ``robot-pipeline/README.md``。
- **控制**：``reset()`` / ``execute()`` / ``rollout()`` / ``safe_stop()`` 只修改
  ``target_action``；实际运动由 env 控制线程每拍 ``step()`` 推进，关节段按 ``step_rad`` 限速，
  夹爪段钳到 ``[0, 1]`` 后直接跟随（单一目标模型）。
- **遥操作优先于推理**：``teleop_enabled`` 期间 ``rollout()`` **一律被拒绝**（不分模式：
  遥操作即人工接管，推理让位，返回 False）；``execute()`` / ``reset()`` / ``safe_stop()``
  仍是程控 / 安全优先，执行即结束遥操作。
- **遥操作**：``teleop_enabled`` 默认 **False**（adapter 通讯控制中暂时均处于 false）；
  子类分别用 ``_get_teleop_target()`` / ``_get_teleop_gripper()`` 提供主臂关节与夹爪读数，
  ``step()`` 仅在开启时刷新 ``target_action``。
- **两种遥操作模式**（``teleop_mode``）：``absolute`` 主臂绝对位姿直连从臂 target（示教采集）；
  ``delta``（**人工接管**）``target = slave_ref + (master_now − master_ref)``——锚点在接管后
  首拍采样（主臂读数与从臂位姿同一拍），增量恒从 0 开始，从臂不会因主从位姿差突变；关节与
  夹爪同一套增量映射语义，关节逐拍限速仍由 ``step_rad`` 唯一负责，夹爪直接跟随。详
  ``wiki/design/robot_pipeline_teleop.md``。
"""

import threading
import time
from dataclasses import dataclass
from typing import Callable

import numpy as np
from utils.data_handler import debug_print
from utils.observation_time import KEY_TIMESTAMP_METADATA, KEY_TIMESTAMP_NS, KEY_TIMESTAMPS_NS

from robot.kinematics import tcp, wrap_angles

CommitGuard = Callable[[Callable[[], None]], None]


class CameraReadError(RuntimeError):
    """A camera read failed, preserving the source camera name."""

    def __init__(self, camera_name: str, cause: Exception):
        self.camera_name = camera_name
        self.cause = cause
        super().__init__(f"camera {camera_name} read failed: {type(cause).__name__}: {cause}")


def step_toward(current: np.ndarray, target: np.ndarray, max_step: float) -> np.ndarray:
    """逐元素限速插值：每拍最多向目标推进 ``max_step``。"""
    current = np.asarray(current, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    if current.shape != target.shape or not all(np.all(np.isfinite(value)) for value in (current, target)):
        raise ValueError("step_toward requires matching finite vectors")
    if not np.isfinite(max_step) or max_step <= 0:
        raise ValueError("max_step must be finite and positive")
    delta = target - current
    return np.where(np.abs(delta) <= max_step, target, current + np.clip(delta, -max_step, max_step))


class CartesianActionError(ValueError):
    """位姿动作不可用，或无法在保持既有目标不变的前提下完成解算。"""


@dataclass(frozen=True)
class LayoutPlan:
    """一次下发的只读校验结果。"""

    segments: tuple[tuple[str, int], ...]
    scope: list[str]
    blocks: np.ndarray


@dataclass(frozen=True)
class ExecutorActionPlan:
    """动作组中一个已解析的 executor 动作；当前只落地 ``arm/<name>``。"""

    executor: str
    plan: LayoutPlan


class BaseRobot:
    DEFAULT_MAX_JOINT_SPEED_RAD_S = float(np.pi)

    # ---- 身份 / 能力（对齐 adapter 契约；子类覆盖）----
    NAME = "base_robot"  # 展示名缺省值（配置 robot.name 可覆盖）
    ADAPTER_TYPE = "base_robot"  # 本机器人对应的 adapter 类型（entry point 名）
    ROBOT_MODEL_ID = "base-robot"
    ROBOT_MODEL_VERSION = "0.0.0"
    CAPABILITIES: dict[str, bool] = {}

    # ---- 布局 / 特性（子类覆盖）----
    # 每个动作空间的值**按臂展开**（每臂等长），维度 = 每臂维数 × 臂数：
    JOINT = 12  # ``joint`` 空间维度（每臂 6 关节角）
    # 位姿是可选观测：只有真正实现 FK 的机器人显式覆盖为非零，避免发布全零伪位姿。
    POSE = 0  # 末端位姿观测维度（每臂 xyz + rpy）；0 = 本机器人不提供位姿
    POSE_DIM_PER_ARM = 6
    GRIPPER = 2  # ``gripper`` 空间维度（每臂 1 夹爪）
    ARM_NAMES: tuple[str, ...] = ()
    ARM_CONTROLLERS: dict[str, str] = {}
    JOINTS_PER_ARM = 0
    IMAGE_NAMES: list[str] = []  # 相机名（observations/images/<name>）
    PORT_ROLES: tuple[str, ...] = ()
    PORT_KINDS: dict[str, str] = {}
    CAMERA_KINDS: dict[str, str] = {}
    INDEPENDENT_CAMERA_READS = False  # 多频模式要求子类按名称独占读取单路相机
    IMAGES: dict[str, tuple[int, int]] = {name: (640, 480) for name in IMAGE_NAMES}  # 相机名 -> (w, h)
    DEPTH_CAMERAS: tuple[str, ...] = ()  # 具备深度硬件能力的 IMAGE_NAMES 子集
    WRIST_CAMERAS: dict[str, str] = {}  # 腕部相机 -> 承载臂（装配事实；装在法兰上，随臂动）
    DEPTH_MODE_OFF = "off"
    DEPTH_MODE_STREAM_ONLY = "stream_only"
    DEPTH_MODE_ALIGNED = "aligned"
    DEPTH_MODES = (DEPTH_MODE_OFF, DEPTH_MODE_STREAM_ONLY, DEPTH_MODE_ALIGNED)
    SHM_NAME = "robot_obs"  # 观测共享内存名（server 侧发布）

    ACTION_SPACE_JOINT = "joint"
    ACTION_SPACE_JOINT_DELTA = "joint_delta"
    ACTION_SPACE_POSE = "pose"
    ACTION_SPACE_POSE_DELTA = "pose_delta"
    ACTION_SPACE_GRIPPER = "gripper"
    # #68 的 BaseRobot 公开动作恒含这两个段；顺序只影响枚举展示，不定义省略 layout 的 wire 语义。
    ACTION_SPACES: tuple[str, ...] = (ACTION_SPACE_JOINT, ACTION_SPACE_GRIPPER)
    STATE_SPACE = ACTION_SPACE_JOINT
    VALUE_LABELS = {
        ACTION_SPACE_JOINT: ("j1", "j2", "j3", "j4", "j5", "j6"),
    }
    LAYOUT_SEPARATOR = "+"

    # ---- 臂与取数 / 下发（子类按自己的接线实现）----
    # 机器人只做两件事：**从控制器 / 传感器取数**（``get_observation_joint`` / ``get_observation_gripper`` /
    # ``get_observation_images``）与**下发目标**（``_apply_action``）。
    # 运动学与限位都在控制器里（``robot/controller``），本层不碰。

    # ---- 观测键（adapter 契约约定，与 Edge 侧 / robot server 保持一致；勿改）----
    # ``observations/qpos`` = **状态向量**（每臂「关节 + 夹爪」）：夹爪是每臂块的最后一位，
    # 不再单独成键（``action`` 同维同布局）。
    KEY_QPOS = "observations/qpos"
    KEY_POSE = "observations/pose"  # 实测末端位姿键（POSE > 0 时写入；每臂 xyz + rpy，**不交错**）
    KEY_POSE_TARGET = "observations/pose_target"  # 目标关节段的 FK（支持位姿动作时写入）
    KEY_ACTION = "action"  # 本拍实际执行向量键（每臂「关节 + 夹爪」；尚未执行时回退 qpos）
    KEY_JOINT_TARGET = "observations/joint_target"  # 最终关节及夹爪目标，与 action 分开
    KEY_JOINT_VELOCITY = "observations/joint_velocity"
    KEY_TORQUE = "observations/torque"
    KEY_TAU_FF = "observations/tau_ff"
    CAMERA_PREFIX = "observations/images/"  # 相机图像键前缀（<prefix><cam_name>）
    DEPTH_PREFIX = "observations/depth/"  # 在线深度观测；独立于采集图片前缀
    KEY_TIMESTAMP = "timestamp"  # 观测帧时刻（观测线程打帧时写入，非控制拍采样时刻）

    # ---- 状态向量（``observations/qpos`` / ``action``）的布局 ----
    # 状态 / 实际执行向量 = 每臂「**关节 + 夹爪**」交错展开（双臂 7 + 7 = 14、单臂 7）。

    @classmethod
    def state_observation(cls, observation: dict) -> dict:
        """Return the non-image part of a complete observation for the state queue."""
        return {
            key: value
            for key, value in observation.items()
            if not key.startswith((cls.CAMERA_PREFIX, cls.DEPTH_PREFIX))
        }

    # ---- 遥操作模式（取值与 /v1/teleop 的 mode 同名；子类一般不用覆盖）----
    TELEOP_MODE_ABSOLUTE = "absolute"  # 主臂绝对位姿直连从臂 target（示教采集）
    TELEOP_MODE_DELTA = "delta"  # 锚点增量：target = slave_ref + (master_now − master_ref)（人工接管）
    TELEOP_MODES = (TELEOP_MODE_ABSOLUTE, TELEOP_MODE_DELTA)
    TELEOP_FOLLOW_JOINT = "joint"
    TELEOP_FOLLOW_POSE = "pose"
    TELEOP_FOLLOW_SPACES = (TELEOP_FOLLOW_JOINT, TELEOP_FOLLOW_POSE)
    TELEOP_POSE_AXES = ("x", "y", "z", "roll", "pitch", "yaw")

    def __init__(self, robot_config: dict | None = None):
        self.robot_config = dict(robot_config or {})
        # 展示名：配置 ``robot.name`` 覆盖，None / 空串回退类常量 ``NAME``（机型默认名）
        self.name = str(self.robot_config.get("name") or self.NAME).strip() or self.NAME
        # 速度配置与控制频率解耦；兼容旧 step_rad 时按历史 30Hz 换算；两者都缺失时统一用 π rad/s。
        if "max_joint_speed_rad_s" in self.robot_config:
            self._joint_speed_config_key = "robot.max_joint_speed_rad_s"
            configured_speed = self.robot_config["max_joint_speed_rad_s"]
            speed_scale = 1.0
        elif "step_rad" in self.robot_config:
            self._joint_speed_config_key = "robot.step_rad"
            configured_speed = self.robot_config["step_rad"]
            speed_scale = 30.0
        else:
            self._joint_speed_config_key = "robot.max_joint_speed_rad_s"
            configured_speed = self.DEFAULT_MAX_JOINT_SPEED_RAD_S
            speed_scale = 1.0
        if isinstance(configured_speed, bool):
            raise ValueError(f"{self._joint_speed_config_key} must be finite and non-negative")
        try:
            self.max_joint_speed_rad_s = float(configured_speed) * speed_scale
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{self._joint_speed_config_key} must be finite and non-negative") from exc
        self._validate_joint_speed_config()
        self.step_rad = self.max_joint_speed_rad_s / 30.0
        self.ready = False
        self.last_error = None

        # 控制状态：**单条底层向量** ``[关节段 | 夹爪段]``（关节段在前，长度 JOINT / GRIPPER）——
        # 底层始终是关节控制，夹爪只是同一向量里的另一段。
        #   action / target_action：当前位置 / 目标（reset / execute / rollout 都只覆盖对应段）
        self.action: np.ndarray | None = None
        self.target_action: np.ndarray | None = None
        self._validate_state_layout()
        # 位姿读写原点：Piper 机型配置为工具末端时，读写统一在 TCP 系；无位姿机型仅保留配置供后续能力启用。
        tcp_section = self.robot_config.get(tcp.SECTION)
        self.tcp_offsets = tcp.resolve_tcp(tcp_section, self.ARM_NAMES)
        self.pose_frame = tcp.FRAME_TCP if self.tcp_offsets else tcp.FRAME_FLANGE
        if bool((tcp_section or {}).get("enabled", False)) and self.POSE <= 0:
            debug_print(self.name, "robot.tcp 已开启但当前机型不提供位姿，配置暂不参与动作换算", "WARNING")
        self._migrate_legacy_init_qpos()
        if "depth" in self.robot_config:
            raise ValueError("robot.depth is no longer supported; configure depth_mode in streams camera profiles")
        self.depth_modes: dict[str, str] = {}
        self.depth_stream_cameras: list[str] = []
        self.depth_cameras: list[str] = []
        self._configure_depth_modes({})
        # 复位目标：关节段（init_joint，必填）+ 夹爪段（init_gripper，缺省全 1 = 张开）
        self.init_joint = self._init_vector("init_joint", self.JOINT, required=True)
        self.init_gripper = self._init_vector("init_gripper", self.GRIPPER, required=False, fill=1.0)

        # 遥操作：开关 + 映射模式 + 增量锚点（锚点在接管后首拍采样，见 _capture_teleop_anchor）
        self.teleop_enabled = False
        self.teleop_mode = self.TELEOP_MODE_ABSOLUTE
        self.teleop_follow_space = self.TELEOP_FOLLOW_JOINT
        self.teleop_follow_axes: tuple[str, ...] = ()
        self.teleop_master_ref: np.ndarray | None = None  # 主臂锚点读数（delta 模式）
        self.teleop_slave_ref: np.ndarray | None = None  # 从臂锚点位姿（delta 模式，接管瞬间）
        self.teleop_master_pose_ref: np.ndarray | None = None
        self.teleop_slave_pose_ref: np.ndarray | None = None
        self._teleop_target_error: str | None = None  # 非法主手读数原因（同原因只告警一次）
        # 控制线程最近一次通过维度 / 有限性校验的主手读数；整对原子替换，观测线程只读，
        # 用于采集开始后的首段静止帧闸门，不额外访问主手硬件。
        self._teleop_master_sample: tuple[np.ndarray, np.ndarray] | None = None
        # 逐臂记录最近一次夹爪目标是否越界：scoped 命令只能更新自己的作用域，不能清掉
        # 其他臂仍在持续的裁剪状态。
        self._gripper_target_clipped_arms: set[str] = set()
        self.motor_telemetry_enabled = False

        # 帧计数（get_observation() 每帧自增；server 组装 standard_obs 时附带）
        self.seq = 0

        # 控制器 / 传感器（真实机器人填充；虚拟机器人可为空）
        self.controllers: dict = {}
        self.sensors: dict = {}
        self.camera_profiles: dict[str, dict] = {}

        # 机械臂侧状态缓存（状态采样路径原子替换；观测线程在锁内选取）
        self.motion_state: dict | None = None
        self._motion_lock = threading.Lock()

    # ---- 末端 TCP 帧换算（位姿读 / 写各自的唯一进出口）----
    def tcp_offset_of(self, arm: str) -> np.ndarray | None:
        """返回该臂法兰系 TCP 偏移；未启用时返回 ``None``。"""
        return self.tcp_offsets.get(str(arm))

    def pose_to_tcp(self, pose: np.ndarray) -> np.ndarray:
        """法兰系扁平位姿转为当前位姿系；TCP 未启用时保持数值不变。"""
        offsets = [self.tcp_offset_of(arm) for arm in self.ARM_NAMES]
        return tcp.to_tcp(pose, offsets, per_arm=self.POSE_DIM_PER_ARM)

    def tcp_to_flange(self, pose: np.ndarray) -> np.ndarray:
        """当前位姿系扁平位姿还原到法兰系，供 FK/IK 边界使用。"""
        offsets = [self.tcp_offset_of(arm) for arm in self.ARM_NAMES]
        return tcp.from_tcp(pose, offsets, per_arm=self.POSE_DIM_PER_ARM)

    def tcp_status(self) -> dict:
        """返回可上报的 TCP 位姿系与逐臂偏移。"""
        return {
            "pose_frame": self.pose_frame,
            "tcp_offset": None
            if not self.tcp_offsets
            else {arm: [float(value) for value in offset] for arm, offset in self.tcp_offsets.items()},
        }

    def set_tcp(self, enabled: bool, offset=None) -> None:
        """运行期切换位姿原点；先完整校验，再原子替换运行状态。"""
        section = dict(self.robot_config.get(tcp.SECTION) or {})
        if offset is not None:
            section["offset"] = list(offset)
        section["enabled"] = bool(enabled)
        offsets = tcp.resolve_tcp(section, self.ARM_NAMES)
        self.tcp_offsets, self.pose_frame = offsets, (tcp.FRAME_TCP if offsets else tcp.FRAME_FLANGE)

    def _validate_state_layout(self) -> None:
        """在启动期校验状态/动作布局常量，避免 discover 成功后才暴露不一致。"""
        if self.GRIPPER <= 0:
            raise ValueError(f"{type(self).__name__}.GRIPPER must be positive, got {self.GRIPPER}")
        if self.JOINT <= 0 or self.JOINT % self.GRIPPER != 0:
            raise ValueError(
                f"{type(self).__name__}.JOINT {self.JOINT} must be positive and divisible by GRIPPER {self.GRIPPER}"
            )
        required_spaces = {self.ACTION_SPACE_JOINT, self.ACTION_SPACE_GRIPPER}
        declared_spaces = set(self.ACTION_SPACES)
        if not required_spaces.issubset(declared_spaces) or len(declared_spaces) != len(self.ACTION_SPACES):
            raise ValueError(
                f"{type(self).__name__}.ACTION_SPACES must declare joint and gripper exactly once;"
                f" got {self.ACTION_SPACES}"
            )
        supported_spaces = {
            self.ACTION_SPACE_JOINT,
            self.ACTION_SPACE_JOINT_DELTA,
            self.ACTION_SPACE_POSE,
            self.ACTION_SPACE_POSE_DELTA,
            self.ACTION_SPACE_GRIPPER,
        }
        unknown_spaces = sorted(declared_spaces - supported_spaces)
        if unknown_spaces:
            raise ValueError(
                f"{type(self).__name__}.ACTION_SPACES contains unsupported spaces {unknown_spaces};"
                f" supported spaces are {sorted(supported_spaces)}"
            )
        if self.POSE > 0 and type(self).get_observation_pose is BaseRobot.get_observation_pose:
            raise ValueError(f"{type(self).__name__} must implement pose observation when POSE > 0")
        cartesian_spaces = {self.ACTION_SPACE_POSE, self.ACTION_SPACE_POSE_DELTA} & declared_spaces
        if cartesian_spaces:
            if self.POSE_DIM_PER_ARM <= 0:
                raise ValueError(
                    f"{type(self).__name__}.POSE_DIM_PER_ARM must be positive when declaring {sorted(cartesian_spaces)}"
                )
            if self.POSE_DIM_PER_ARM != 6:
                raise ValueError(
                    f"{type(self).__name__}.POSE_DIM_PER_ARM must equal 6 (xyz + rpy)"
                    f" when declaring {sorted(cartesian_spaces)}; got {self.POSE_DIM_PER_ARM}"
                )
            expected_pose = self.POSE_DIM_PER_ARM * self.state_arm_count()
            if self.POSE != expected_pose:
                raise ValueError(
                    f"{type(self).__name__}.POSE {self.POSE} must equal POSE_DIM_PER_ARM"
                    f" {self.POSE_DIM_PER_ARM} × {self.state_arm_count()} arms when declaring"
                    f" {sorted(cartesian_spaces)}"
                )
            if type(self)._prepare_target is BaseRobot._prepare_target:
                raise ValueError(
                    f"{type(self).__name__} must implement Cartesian target preparation"
                    f" when declaring {sorted(cartesian_spaces)}"
                )
            if type(self).get_target_pose is BaseRobot.get_target_pose:
                raise ValueError(
                    f"{type(self).__name__} must implement target FK when declaring {sorted(cartesian_spaces)}"
                )
        if not self.ARM_NAMES:
            return  # 自定义读取/下发的机器人只需满足状态段维度约束
        if len(self.ARM_NAMES) != self.GRIPPER:
            raise ValueError(
                f"{type(self).__name__}.ARM_NAMES has {len(self.ARM_NAMES)} arms, expected GRIPPER {self.GRIPPER}"
            )
        if len(set(self.ARM_NAMES)) != len(self.ARM_NAMES):
            raise ValueError(f"{type(self).__name__}.ARM_NAMES must contain unique names; got {self.ARM_NAMES}")
        if self.JOINTS_PER_ARM <= 0 or self.JOINTS_PER_ARM * len(self.ARM_NAMES) != self.JOINT:
            raise ValueError(
                f"{type(self).__name__}.JOINTS_PER_ARM {self.JOINTS_PER_ARM} × {len(self.ARM_NAMES)} arms"
                f" must equal JOINT {self.JOINT}"
            )
        missing = [arm for arm in self.ARM_NAMES if arm not in self.ARM_CONTROLLERS]
        if missing:
            raise ValueError(f"{type(self).__name__}.ARM_CONTROLLERS is missing arms {missing}")

    def _migrate_legacy_init_qpos(self) -> None:
        """兼容旧配置的逐臂 ``[joint..., gripper]`` 复位向量。

        新键始终优先；旧键只补齐缺失的 ``init_joint`` / ``init_gripper``，使现场配置升级时
        不会启动失败，更不会像单臂默认值那样静默丢掉用户声明的 home。
        """
        legacy = self.robot_config.get("init_qpos")
        if legacy is None:
            return
        if "init_joint" in self.robot_config and "init_gripper" in self.robot_config:
            return
        values = np.asarray(legacy, dtype=np.float64).reshape(-1)
        arms = self.state_arm_count()
        per_arm = self.JOINT // arms
        expected = arms * (per_arm + 1)
        if values.size != expected or not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: legacy init_qpos must contain exactly {expected} finite values")
        blocks = values.reshape(arms, per_arm + 1)
        self.robot_config.setdefault("init_joint", blocks[:, :per_arm].reshape(-1).tolist())
        self.robot_config.setdefault("init_gripper", blocks[:, per_arm].tolist())
        debug_print(
            self.name,
            "robot.init_qpos is deprecated; use separate init_joint and init_gripper values",
            "WARNING",
        )

    # ---- 硬件接线（robot.ports / robot.cameras：**值必填**，代码内不存现场值）----
    def _required_devices(self, section: str, keys: tuple[str, ...] | list[str]) -> dict[str, str]:
        """读取**必填**的硬件接线 ``robot.<section>.<key>``；缺失 / 空串 → ValueError。

        端口（CAN 接口名 / 串口设备节点）与相机设备（RealSense 序列号 / V4L2 节点）都只在
        配置里给——代码不保存现场值（避免「改了接线忘改代码」），**也不替现场编一个**：没有
        就报错，让问题停在启动时而不是 SDK 连接时。未知键名打 WARNING（发现拼写错误，
        不影响启动）。
        """
        values = self.robot_config.get(section) or {}
        unknown = [key for key in values if key not in keys]
        if unknown:
            debug_print(self.name, f"robot.{section} 未知键 {unknown}（可用：{list(keys)}），已忽略", "WARNING")
        missing = [key for key in keys if not str(values.get(key) or "").strip()]
        if missing:
            raise ValueError(f"配置缺少 robot.{section}：{missing}（必填，无代码缺省值；请按现场接线填写）")
        return {key: str(values[key]).strip() for key in keys}

    def _exact_vector(self, value, dim: int, label: str) -> np.ndarray:
        """把控制器读数转为一维向量，并拒绝缺维或超长反馈。"""
        values = np.asarray(value, dtype=np.float64)
        if values.ndim == 0 and dim == 1:
            values = values.reshape(1)
        if values.shape != (dim,):
            raise RuntimeError(f"{self.name}: {label} shape {values.shape} != ({dim},)")
        return values

    def _controller_for_arm(self, arm: str):
        """按子类 ``ARM_CONTROLLERS`` 映射取得执行控制器。"""
        key = self.ARM_CONTROLLERS.get(arm)
        if key is None or key not in self.controllers:
            raise RuntimeError(f"{self.name}: controller {key!r} for arm {arm!r} is not assembled")
        return self.controllers[key]

    def _read_joints(self) -> np.ndarray:
        """逐臂读取精确维度的关节反馈。"""
        if not self.ARM_NAMES or self.JOINTS_PER_ARM <= 0:
            raise NotImplementedError(
                f"{type(self).__name__} must declare ARM_NAMES and JOINTS_PER_ARM or override get_observation_joint()"
            )
        parts = []
        for arm in self.ARM_NAMES:
            joint = self._controller_for_arm(arm).get_joint()
            if joint is None:
                raise RuntimeError(f"{self.name}: arm {arm!r} joint read failed (None)")
            parts.append(self._exact_vector(joint, self.JOINTS_PER_ARM, f"{arm} joint"))
        return np.concatenate(parts)

    # ---- 布局 / 解析（无 profile；obs/action 形态由类常量固定）------------------
    def _init_vector(self, key: str, dim: int, *, required: bool, fill: float = 0.0) -> np.ndarray:
        """读复位向量（「空间名」结尾：``init_joint`` 关节段 / ``init_gripper`` 夹爪段）。

        长度必须等于该空间维度（``JOINT`` / ``GRIPPER``）；夹爪已独立为 ``gripper`` 空间，
        不再拼在关节维度里，故旧的 14 维 ``init_joint`` 在这里就被拦住（在启动期报错，
        而不是等控制拍拿到错长度的目标）。
        """
        raw = self.robot_config.get(key)
        if raw is None:
            if required:
                raise ValueError(f"Robot {self.name} {key} is not set in robot_config.")
            return np.full(dim, float(fill))
        values = np.asarray(raw, dtype=np.float64).reshape(-1)
        if values.shape[0] != dim:
            raise ValueError(
                f"{self.name}: {key} dim {values.shape[0]} != {dim}"
                "（夹爪已独立为 gripper 动作空间，不再拼在关节维度里）"
            )
        if not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: {key} must contain only finite values")
        if key == "init_gripper":
            clipped = np.clip(values, 0.0, 1.0)
            if not np.allclose(clipped, values):
                debug_print(self.name, f"init_gripper clipped to [0, 1]: {values.tolist()}", "WARNING")
            values = clipped
        return values

    @classmethod
    def action_dim(cls) -> int:
        """公开交错动作向量的兼容维度。"""
        return cls.state_vector_dim()

    @classmethod
    def action_dims(cls) -> dict[str, int]:
        """已声明动作空间的总维度。"""
        dims = cls.segment_dims()
        arms = cls.state_arm_count()
        return {space: dims[space] * arms for space in cls.ACTION_SPACES}

    @classmethod
    def pose_target_dim(cls) -> int:
        """目标位姿观测维度；未声明位姿动作的机器人不发布目标位姿。"""
        cartesian_spaces = {cls.ACTION_SPACE_POSE, cls.ACTION_SPACE_POSE_DELTA}
        return int(cls.POSE) if cartesian_spaces.intersection(cls.ACTION_SPACES) else 0

    @classmethod
    def segment_dims(cls) -> dict[str, int]:
        """每个动作段的单臂维度。"""
        arms = cls.state_arm_count()
        dims = {
            cls.ACTION_SPACE_JOINT: cls.JOINT // arms,
            cls.ACTION_SPACE_JOINT_DELTA: cls.JOINT // arms,
            cls.ACTION_SPACE_POSE: cls.POSE_DIM_PER_ARM,
            cls.ACTION_SPACE_POSE_DELTA: cls.POSE_DIM_PER_ARM,
            cls.ACTION_SPACE_GRIPPER: cls.GRIPPER // arms,
        }
        return {kind: dim for kind, dim in dims.items() if kind in cls.ACTION_SPACES and dim > 0}

    @classmethod
    def action_layouts(cls) -> dict[str, tuple[tuple[str, int], ...]]:
        """支持的段布局，布局名中的顺序即单臂块内顺序。"""
        dims = cls.segment_dims()
        gripper = cls.ACTION_SPACE_GRIPPER
        layouts = {kind: ((kind, dim),) for kind, dim in dims.items()}
        if gripper in dims:
            for kind, dim in dims.items():
                if kind != gripper:
                    layouts[f"{kind}+{gripper}"] = ((kind, dim), (gripper, dims[gripper]))
                    layouts[f"{gripper}+{kind}"] = ((gripper, dims[gripper]), (kind, dim))
        return layouts

    @classmethod
    def parse_layout(cls, layout: str | None) -> tuple[tuple[str, int], ...]:
        """解析并校验 layout；缺省固定为公开交错向量的 joint+gripper。"""
        name = f"{cls.ACTION_SPACE_JOINT}+{cls.ACTION_SPACE_GRIPPER}" if layout is None else str(layout).strip()
        parts = [part.strip() for part in name.split(cls.LAYOUT_SEPARATOR)]
        dims = cls.segment_dims()
        value_kinds = set(dims) - {cls.ACTION_SPACE_GRIPPER}
        if (
            not parts
            or any(not part for part in parts)
            or len(set(parts)) != len(parts)
            or any(part not in dims for part in parts)
            or sum(part in value_kinds for part in parts) > 1
        ):
            raise ValueError(f"{cls.__name__}: invalid layout {name!r} (available: {sorted(cls.action_layouts())})")
        return tuple((part, dims[part]) for part in parts)

    @classmethod
    def normalize_action_space(cls, action_space: str | None) -> str:
        """校验内部单段语义名；缺省仅用于内部 joint 路径。"""
        space = cls.ACTION_SPACE_JOINT if action_space is None else str(action_space)
        if space not in cls.ACTION_SPACES:
            raise ValueError(f"action space {space!r} not supported (available: {list(cls.ACTION_SPACES)})")
        return space

    # ---- 状态向量（``observations/qpos`` / ``action``）：每臂「值 + 夹爪」-----------------
    # 值段 / 夹爪段在**内部**是分段排布（关节段在前、夹爪段在后，见 ``target_action``），对外观测
    # 按**臂**交错——与 RPent 的「每臂值 + 夹爪」同构，也让数采拿到的状态 / 动作自解释。
    @classmethod
    def state_arm_count(cls) -> int:
        """状态向量的臂数：每臂 1 夹爪，故恒等于 ``GRIPPER`` 维数（1 维 = 单臂）。"""
        return max(int(cls.GRIPPER), 1)

    @classmethod
    def state_value_dim_per_arm(cls) -> int:
        """状态向量关节段的每臂维数。"""
        return int(cls.JOINT) // cls.state_arm_count()

    @classmethod
    def state_vector_dim(cls) -> int:
        """状态向量总维数 = 臂数 × （值每臂维数 + 1 夹爪）：双臂 14、单臂 7。"""
        return cls.state_arm_count() * (cls.state_value_dim_per_arm() + 1)

    @classmethod
    def interleave_state(cls, values, gripper) -> np.ndarray:
        """「值段（每臂等长）+ 夹爪段（每臂 1，分段排布）」→ 状态向量（每臂「值 + 夹爪」交错）。"""
        values = np.asarray(values, dtype=np.float64).reshape(-1)
        gripper = np.asarray(gripper, dtype=np.float64).reshape(-1)
        arms, per_arm = cls.state_arm_count(), cls.state_value_dim_per_arm()
        if values.size != arms * per_arm or gripper.size != arms:
            raise ValueError(
                f"{cls.__name__}: state vector needs values {arms * per_arm} + gripper {arms},"
                f" got values {values.size} + gripper {gripper.size}"
            )
        return np.concatenate(
            [
                np.concatenate([values[index * per_arm : (index + 1) * per_arm], [gripper[index]]])
                for index in range(arms)
            ]
        )

    @classmethod
    def split_state(cls, vector) -> tuple[np.ndarray, np.ndarray]:
        """状态向量 → ``(值段扁平, 夹爪段扁平)``（``interleave_state()`` 的逆）。"""
        values = np.asarray(vector, dtype=np.float64).reshape(-1)
        arms, per_arm = cls.state_arm_count(), cls.state_value_dim_per_arm()
        if values.size != arms * (per_arm + 1):
            raise ValueError(f"{cls.__name__}: state vector dim {values.size} != {arms * (per_arm + 1)}")
        blocks = values.reshape(arms, per_arm + 1)
        return blocks[:, :per_arm].reshape(-1), blocks[:, per_arm].copy()

    def state_arms(self) -> list[str]:
        """状态向量的物理臂顺序。"""
        names = [str(arm) for arm in self.ARM_NAMES]
        if len(names) == self.state_arm_count():
            return names
        return [f"arm_{index + 1}" for index in range(self.state_arm_count())]

    @classmethod
    def state_value_labels(cls) -> tuple[str, ...]:
        """按实际每臂值宽度返回逐维名称；缺少的名称使用稳定通用名补齐。"""
        width = cls.state_value_dim_per_arm()
        configured = tuple(cls.VALUE_LABELS.get(cls.STATE_SPACE, ()))
        labels = list(configured[:width])
        labels.extend(f"{cls.STATE_SPACE}_{index + 1}" for index in range(len(labels), width))
        return tuple(labels)

    def state_layout(self) -> dict:
        """返回状态与动作公开交错向量的逐维含义。"""
        labels = self.state_value_labels()
        per_arm = self.state_value_dim_per_arm()

        def dims() -> list[dict]:
            entries = []
            for arm_index, arm in enumerate(self.state_arms()):
                base = arm_index * (per_arm + 1)
                entries.extend(
                    {"index": base + offset, "arm": arm, "kind": self.STATE_SPACE, "name": name}
                    for offset, name in enumerate(labels)
                )
                entries.append(
                    {"index": base + len(labels), "arm": arm, "kind": self.ACTION_SPACE_GRIPPER, "name": "gripper"}
                )
            return entries

        dimensions = dims()
        public_layout = self.LAYOUT_SEPARATOR.join((self.STATE_SPACE, self.ACTION_SPACE_GRIPPER))
        layout = {
            "state_layout": public_layout,
            "state_dims": dimensions,
            "action_layout": public_layout,
            "action_dims": [entry.copy() for entry in dimensions],
        }
        if self.motor_telemetry_enabled:
            joint_dims = [
                {"index": arm_index * per_arm + offset, "arm": arm, "kind": kind, "name": name}
                for kind in ("joint_velocity", "torque", "tau_ff")
                for arm_index, arm in enumerate(self.state_arms())
                for offset, name in enumerate(labels)
            ]
            width = self.JOINT
            layout["signal_layouts"] = {
                "observations/joint_velocity": {
                    "space": "joint_velocity",
                    "unit": "rad/s",
                    "dims": [dict(entry, index=index) for index, entry in enumerate(joint_dims[:width])],
                },
                "observations/torque": {
                    "space": "joint_torque",
                    "unit": "N.m",
                    "dims": [dict(entry, index=index) for index, entry in enumerate(joint_dims[width : 2 * width])],
                },
                "observations/tau_ff": {
                    "space": "joint_torque_feedforward",
                    "unit": "N.m",
                    "dims": [dict(entry, index=index) for index, entry in enumerate(joint_dims[2 * width :])],
                },
            }
        return layout

    def configure_motor_telemetry(self, enabled: bool) -> None:
        """启停仅录制的 Piper 电机遥测；不支持的机型保持关闭。"""
        self.motor_telemetry_enabled = bool(enabled and self.supports_motor_telemetry())

    def supports_motor_telemetry(self) -> bool:
        if not self.ARM_NAMES:
            return False
        try:
            controllers = [self._controller_for_arm(arm) for arm in self.ARM_NAMES]
        except (KeyError, ValueError):
            return False
        return all(callable(getattr(controller, "get_motor_state_snapshot", None)) for controller in controllers)

    def get_motor_telemetry(self) -> dict[str, np.ndarray] | None:
        """同拍读取执行臂速度/实测力矩，并附最近一次成功提交的 MIT 前馈。"""
        velocities, torques, feedforwards = [], [], []
        for arm in self.ARM_NAMES:
            controller = self._controller_for_arm(arm)
            snapshot = controller.get_motor_state_snapshot()
            tau_ff = getattr(controller, "last_tau_ff", None)
            if snapshot is None or tau_ff is None:
                return None
            velocity = np.asarray(snapshot.vel, dtype=np.float64).reshape(-1)
            torque = np.asarray(snapshot.tau, dtype=np.float64).reshape(-1)
            feedforward = np.asarray(tau_ff, dtype=np.float64).reshape(-1)
            if any(values.shape != (self.JOINTS_PER_ARM,) for values in (velocity, torque, feedforward)):
                return None
            if not all(np.all(np.isfinite(values)) for values in (velocity, torque, feedforward)):
                return None
            velocities.append(velocity)
            torques.append(torque)
            feedforwards.append(feedforward)
        return {
            self.KEY_JOINT_VELOCITY: np.concatenate(velocities),
            self.KEY_TORQUE: np.concatenate(torques),
            self.KEY_TAU_FF: np.concatenate(feedforwards),
        }

    @classmethod
    def layout_name(cls, segments) -> str:
        """段序列对应的规范 layout 名。"""
        return cls.LAYOUT_SEPARATOR.join(kind for kind, _ in segments)

    def control_layout(self) -> dict:
        """各**执行控制器**的控制配置：``{"arms": {<控制器名>: {...}}}``。

        ``arms`` 写进采集 JSON 与 ``/v1/capture/status`` 的 ``meta.control``——
        下游据此判断这一段数据是「MIT 纯位置环」（``mit``）「MIT + 重力前馈」（``mit+gravity``）
        还是「joint 通路」（``joint``，该通路**不下发 t_ff**，故重力前馈不生效）。

        **主手不记录**：只有能提供 ``control_detail`` 且 ``role == "follower"`` 的控制器入表
        （leader 主手与没有控制通路的 AliciaTeachController / TestArmController 一律跳过）。
        没有可记录的执行控制器（如 ``test_robot``）时 ``arms`` 为空。
        """
        arms: dict = {}
        for name, ctrl in (getattr(self, "controllers", {}) or {}).items():
            if hasattr(ctrl, "robot") and ctrl.robot is None:
                continue  # Piper 尚未连接，构造期的缺省 role 不能当成已生效的执行角色
            detail = getattr(ctrl, "control_detail", None)
            if isinstance(detail, dict) and detail.get("role") == "follower":
                arms[str(getattr(ctrl, "name", name))] = detail
        return {"arms": arms}

    def plan_layout(self, action, layout: str | None = None, arms: list[str] | None = None) -> LayoutPlan:
        """只读校验 layout、臂作用域和动作块。"""
        segments = self.parse_layout(layout)
        names = self.state_arms()
        scope = list(names) if arms is None else [str(arm).strip() for arm in arms]
        if not scope or len(set(scope)) != len(scope) or any(arm not in names for arm in scope):
            raise ValueError(f"{self.name}: arms must be a nonempty unique subset of {names} (got {arms})")
        width = sum(dim for _, dim in segments)
        values = np.asarray(action, dtype=np.float64)
        if values.ndim != 1:
            raise ValueError(f"{self.name}: action must be a flat 1-D vector (got shape {values.shape})")
        expected = width * len(scope)
        if values.shape[0] != expected:
            raise ValueError(
                f"{self.name}: action dim {values.shape[0]} != layout {self.layout_name(segments)!r}"
                f" ({width}/arm) × arms {len(scope)} = {expected}"
            )
        if not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: action contains non-finite values (NaN / inf)")
        return LayoutPlan(segments, scope, values.reshape(len(scope), width))

    def plan_action_group(self, actions) -> tuple[ExecutorActionPlan, ...]:
        """完整校验 executor 动作组，不修改目标。

        ``base`` / ``twist`` 是协议预留；具体机器人未注册底盘执行器时明确拒绝。
        """
        if not isinstance(actions, (list, tuple)) or not actions:
            raise ValueError(f"{self.name}: actions must be a nonempty list")
        plans: list[ExecutorActionPlan] = []
        seen: set[str] = set()
        for item in actions:
            if not isinstance(item, dict):
                raise ValueError(f"{self.name}: each action must be an object")
            executor = str(item.get("executor", "")).strip()
            if not executor or executor in seen:
                raise ValueError(f"{self.name}: executors must be nonempty and unique (got {executor!r})")
            seen.add(executor)
            plans.append(self.plan_executor_action(executor, item.get("layout"), item.get("values")))
        return tuple(plans)

    def plan_executor_action(self, executor: str, layout, values) -> ExecutorActionPlan:
        """解析一个 executor；底盘机器人可覆盖此扩展点实现 ``base`` / ``twist``。"""
        if not executor.startswith("arm/"):
            hint = " (base + twist is reserved; wheeled base driver is not implemented)" if executor == "base" else ""
            raise ValueError(f"{self.name}: unsupported executor {executor!r}{hint}")
        arm = executor.removeprefix("arm/")
        if not arm or "/" in arm:
            raise ValueError(f"{self.name}: invalid arm executor {executor!r}")
        return ExecutorActionPlan(executor=executor, plan=self.plan_layout(values, layout, [arm]))

    def _target_snapshot(self) -> np.ndarray:
        """取得可局部覆盖的内部 ``[joint | gripper]`` 目标副本。"""
        if self.target_action is not None:
            return self.target_action.copy()
        if self.action is not None:
            return self.action.copy()
        return self._read_control_state()

    def apply_layout(
        self,
        action,
        layout: str | None = None,
        arms: list[str] | None = None,
        *,
        commit_guard: CommitGuard,
    ) -> None:
        """按 layout 和 arms 原子覆盖内部关节/夹爪目标段。"""
        plan = self.plan_layout(action, layout, arms)
        target, gripper_update = self._prepare_layout_plan(plan)

        def commit_target():
            if gripper_update is not None:
                scope, gripper_values = gripper_update
                self._update_gripper_clip_state(scope, gripper_values)
            self.target_action = target

        commit_guard(commit_target)

    def _prepare_layout_plan(
        self,
        plan: LayoutPlan,
        target: np.ndarray | None = None,
    ) -> tuple[np.ndarray, tuple[list[str], np.ndarray] | None]:
        """把已校验布局合成到目标副本；不产生机器人状态副作用。"""
        offsets = {}
        cursor = 0
        for kind, dim in plan.segments:
            offsets[kind] = (cursor, dim)
            cursor += dim
        names = self.state_arms()
        covers_complete_target = set(plan.scope) == set(names) and set(offsets) == {
            self.ACTION_SPACE_JOINT,
            self.ACTION_SPACE_GRIPPER,
        }
        if target is None:
            target = (
                np.empty(self.JOINT + self.GRIPPER, dtype=np.float64)
                if covers_complete_target
                else self._target_snapshot()
            )
        else:
            target = np.asarray(target, dtype=np.float64).copy()
        per_arm = self.state_value_dim_per_arm()
        gripper_values = None
        clipped_values = None
        value_kind = next((kind for kind in offsets if kind != self.ACTION_SPACE_GRIPPER), None)
        if value_kind is not None:
            offset, dim = offsets[value_kind]
            delta = value_kind == self.ACTION_SPACE_JOINT_DELTA
            if value_kind in (self.ACTION_SPACE_JOINT, self.ACTION_SPACE_JOINT_DELTA):
                full = target[: self.JOINT].copy()
            else:
                full = np.zeros(self.POSE, dtype=np.float64)
            for row, arm in enumerate(plan.scope):
                index = names.index(arm)
                span = slice(index * dim, (index + 1) * dim)
                if delta:
                    full[span] += plan.blocks[row, offset : offset + dim]
                else:
                    full[span] = plan.blocks[row, offset : offset + dim]
            if delta:
                solved = full
            else:
                seed = None if value_kind == self.ACTION_SPACE_JOINT else target[: self.JOINT]
                solved = self._prepare_target(full, value_kind, scope=plan.scope, seed=seed)
            for arm in plan.scope:
                index = names.index(arm)
                span = slice(index * per_arm, (index + 1) * per_arm)
                target[span] = solved[span]
        if self.ACTION_SPACE_GRIPPER in offsets:
            offset, _ = offsets[self.ACTION_SPACE_GRIPPER]
            gripper_values = plan.blocks[:, offset]
            clipped_values = np.clip(gripper_values, 0.0, 1.0)
            for row, arm in enumerate(plan.scope):
                target[self.JOINT + names.index(arm)] = clipped_values[row]

        gripper_update = None if gripper_values is None else (list(plan.scope), gripper_values.copy())
        return target, gripper_update

    def apply_action_group(self, actions, *, commit_guard: CommitGuard) -> None:
        """在同一控制拍合成 executor 动作组，并且只提交一次最终目标。"""
        plans = self.plan_action_group(actions)
        target = None
        gripper_updates: list[tuple[list[str], np.ndarray]] = []
        for item in plans:
            target, gripper_update = self._prepare_layout_plan(item.plan, target)
            if gripper_update is not None:
                gripper_updates.append(gripper_update)

        def commit_group():
            for scope, values in gripper_updates:
                self._update_gripper_clip_state(scope, values)
            self.target_action = target

        commit_guard(commit_group)

    def execute_actions(self, actions, *, commit_guard: CommitGuard) -> None:
        """程控抢回并原子应用 executor 动作组。"""
        self.apply_action_group(actions, commit_guard=commit_guard)
        self.disable_teleop()

    def rollout_actions(self, actions, *, commit_guard: CommitGuard) -> bool:
        """推理动作组；遥操作中让位。"""
        if self.teleop_enabled:
            debug_print(self.name, "rollout actions refused: teleop (human takeover) active.", "WARNING")
            return False
        self.execute_actions(actions, commit_guard=commit_guard)
        return True

    def _prepare_target(
        self,
        values: np.ndarray,
        kind: str | None,
        *,
        scope: list[str] | None = None,
        seed: np.ndarray | None = None,
    ) -> np.ndarray:
        """将语义目标转换为内部关节段目标。"""
        del scope, seed
        space = self.normalize_action_space(kind)
        if space != self.ACTION_SPACE_JOINT:
            raise CartesianActionError(f"{self.name}: action space {space!r} is not implemented")
        joints = np.asarray(values, dtype=np.float64).reshape(-1)
        if joints.shape != (self.JOINT,):
            raise ValueError(f"{self.name}: joint action dim {joints.size} != JOINT {self.JOINT}")
        return joints

    def _absolute_pose_target(self, space: str, values: np.ndarray, *, seed: np.ndarray | None = None) -> np.ndarray:
        """将绝对或增量位姿请求转换为绝对目标位姿。"""
        target = np.asarray(values, dtype=np.float64).reshape(-1)
        if target.shape != (self.POSE,) or not np.all(np.isfinite(target)):
            raise CartesianActionError(f"{self.name}: {space} action must contain {self.POSE} finite values")
        if space == self.ACTION_SPACE_POSE:
            return target
        base = self.get_target_pose(seed)
        if base is None or np.asarray(base).shape != (self.POSE,) or not np.all(np.isfinite(base)):
            raise CartesianActionError(f"{self.name}: {space} needs a valid target pose")
        target = np.asarray(base, dtype=np.float64) + target
        for start in range(0, self.POSE, self.POSE_DIM_PER_ARM):
            target[start + 3 : start + 6] = wrap_angles(target[start + 3 : start + 6])
        return target

    def _target_joints(self) -> np.ndarray:
        """返回作为 FK 基准和 IK 起点的当前指令关节段。"""
        return self._target_snapshot()[: self.JOINT]

    # ---- 控制：HTTP（reset/execute/rollout/safe_stop）只修改两段目标 ----------------
    def reset(self):
        """程序复位到 home：设置关节段 = ``init_joint``、夹爪段 = ``init_gripper``。

        目标立即生效（物理由控制循环推进）；只覆盖两段目标。
        """
        self.disable_teleop()
        self.target_action = np.concatenate(
            [np.asarray(self.init_joint, dtype=np.float64), np.asarray(self.init_gripper, dtype=np.float64)]
        )
        self._gripper_target_clipped_arms.clear()

    def execute(
        self,
        action: np.ndarray,
        *,
        layout: str | None = None,
        arms: list[str] | None = None,
        commit_guard: CommitGuard,
    ):
        """直接下发动作；未指定 layout/arms 时保留公开交错向量兼容入口。"""
        self.apply_layout(action, layout, arms, commit_guard=commit_guard)
        self.disable_teleop()  # 完整校验并写入目标后才交回程控

    def _prepare_interleaved_target(self, action: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """校验并构造交错动作对应的内部目标，不产生机器人状态副作用。"""
        action = np.asarray(action, dtype=np.float64)
        if action.shape != (self.action_dim(),):
            raise ValueError(f"{self.name}: action shape {action.shape} != ({self.action_dim()},)")
        joints, gripper = self.split_state(action)
        if not np.all(np.isfinite(joints)) or not np.all(np.isfinite(gripper)):
            raise ValueError(f"{self.name}: action must contain only finite values")
        clipped = np.clip(gripper, 0.0, 1.0)
        return np.concatenate([joints, clipped]), gripper

    def _set_interleaved_target(self, action: np.ndarray) -> None:
        """把公开逐臂交错动作转换为内部分段目标，不改变遥操作开关。"""
        target, gripper = self._prepare_interleaved_target(action)
        self._commit_interleaved_target(target, gripper)

    def _update_gripper_clip_state(self, arms: list[str], values: np.ndarray) -> None:
        """按本次作用域更新逐臂裁剪状态，并在每臂连续裁剪开始时告警一次。"""
        raw = np.asarray(values, dtype=np.float64).reshape(-1)
        clipped = np.clip(raw, 0.0, 1.0)
        clipped_arms = {arm for arm, value, bounded in zip(arms, raw, clipped, strict=True) if value != bounded}
        newly_clipped = clipped_arms - self._gripper_target_clipped_arms
        if newly_clipped:
            debug_print(self.name, f"gripper target clipped to [0, 1]: {raw.tolist()}", "WARNING")
        self._gripper_target_clipped_arms.difference_update(arms)
        self._gripper_target_clipped_arms.update(clipped_arms)

    def _commit_interleaved_target(self, target: np.ndarray, gripper: np.ndarray) -> None:
        """Write a prepared target and its clipping state at the side-effect boundary."""
        self._update_gripper_clip_state(self.state_arms(), gripper)
        self.target_action = target

    def set_target_action(self, target_action: np.ndarray | None) -> None:
        """兼容旧 Python 调用：写公开逐臂交错目标；``None`` 清空目标。

        新代码应使用语义更明确的 ``execute()`` / ``rollout()`` / ``safe_stop()``。本入口不改变
        遥操作开关，保持旧调用行为。
        """
        if target_action is None:
            self.target_action = None
            self._gripper_target_clipped_arms.clear()
            return
        self._set_interleaved_target(target_action)

    def rollout(
        self,
        action: np.ndarray,
        *,
        layout: str | None = None,
        arms: list[str] | None = None,
        commit_guard: CommitGuard,
    ) -> bool:
        """推理闭环：**遥操作（人工接管）进行中则拒绝**（返回 False）。

        遥操作开启即视为人工接管（不区分 ``absolute`` / ``delta``）：从臂 target 由人工决定，
        推理下发必须让位——本方法**不改 target、也不退出遥操作**（与 ``execute()`` 的「程控抢回」
        相反），遥操作关闭（``disable_teleop()``）后自动恢复。
        """
        if self.teleop_enabled:
            debug_print(self.name, "rollout refused: teleop (human takeover) active.", "WARNING")
            return False
        self.execute(action, layout=layout, arms=arms, commit_guard=commit_guard)
        return True

    def safe_stop(self):
        """安全停止（幂等、失败安全）：退出遥操作并清空目标，step() 不再推进。

        **本接口是「软停」**：停止下发新目标并保持当前位姿（关节仍带力矩），**不断电**，
        因此机械臂不会失力下垂。硬件急停（断电 e-stop，`PiperController.emergency_stop`）
        **不在这条路径上**——由现场急停按钮 / 作业流程负责；待实现「掉力后受控阻尼下坠」
        流程后再评估是否接入，届时本契约需同步更新。
        """
        self.disable_teleop()  # 退出遥操作（含清空增量锚点）
        self.target_action = None  # 清空整条目标：不再下发新目标（保持当前位姿）
        self._gripper_target_clipped_arms.clear()
        debug_print(self.name, "Safe stop executed.", "WARNING")

    # ---- 遥操作（模式 / 锚点；adapter 通讯控制中暂时均为 False）-------------------------
    def resolve_teleop_follow(self, follow_space=None, follow_axes=None) -> tuple[str, tuple[str, ...]]:
        """校验遥操作跟随空间和 Pose 轴白名单，不改变运行状态。"""
        space = self.TELEOP_FOLLOW_JOINT if follow_space is None else str(follow_space).strip().lower()
        if space not in self.TELEOP_FOLLOW_SPACES:
            raise ValueError(f"{self.name}: unknown teleop follow_space {follow_space!r}")
        if space == self.TELEOP_FOLLOW_JOINT:
            if follow_axes is not None:
                raise ValueError(f"{self.name}: follow_axes is only valid for pose teleop")
            return space, ()
        if self.ACTION_SPACE_POSE not in self.ACTION_SPACES or self.POSE <= 0:
            raise ValueError(f"{self.name}: pose teleop is not supported")
        axes = (
            self.TELEOP_POSE_AXES if follow_axes is None else tuple(str(axis).strip().lower() for axis in follow_axes)
        )
        if not axes or len(set(axes)) != len(axes) or any(axis not in self.TELEOP_POSE_AXES for axis in axes):
            raise ValueError(f"{self.name}: follow_axes must be a nonempty unique subset of {self.TELEOP_POSE_AXES}")
        return space, tuple(axes)

    def enable_teleop(
        self,
        mode: str = TELEOP_MODE_ABSOLUTE,
        follow_space: str | None = None,
        follow_axes: list[str] | None = None,
    ) -> bool:
        """启用遥操作（``mode`` 决定主臂读数 → 从臂 target 的映射）。

        - ``absolute``（缺省）：主臂**绝对**位姿直连从臂 target——主从同构、位姿已对齐的示教采集。
        - ``delta``（**人工接管**）：主臂**增量**映射——``target = slave_ref + (master_now − master_ref)``；
          锚点在启用后的下一拍 ``step()`` 采样（主臂读数与从臂位姿**同一拍**），该拍增量恒 0、
          target = 从臂当时位姿，故接管不会让从臂突变；此后主臂推多少、从臂走多少，主臂回
          锚点则从臂回锚点。关节与夹爪同一套增量语义。**遥操作开启期间 ``rollout()`` 一律被拒**
          （遥操作即人工接管，推理让位），仅 ``execute()`` / ``reset()`` / ``safe_stop()`` 能抢回程控。

        返回是否切换成功（模式名非法 → False，保持原模式与 target 不变）。
        """
        if mode not in self.TELEOP_MODES:
            debug_print(self.name, f"Unknown teleop mode {mode!r} (expect {self.TELEOP_MODES})", "ERROR")
            return False
        space, axes = self.resolve_teleop_follow(follow_space, follow_axes)
        self.teleop_mode = mode
        self.teleop_follow_space = space
        self.teleop_follow_axes = axes
        self._clear_teleop_anchor()
        self.teleop_enabled = True
        debug_print(self.name, f"Teleop enabled (mode={mode}, follow_space={space}, axes={list(axes)})", "INFO")
        return True

    def disable_teleop(self):
        """关闭遥操作：回到程序控制，``step()`` 不再刷新 target_action（清空增量锚点）。"""
        if not self.teleop_enabled:
            return  # reset / execute / rollout 每次都会调用：未开启时静默，不刷日志
        self.teleop_enabled = False
        self._clear_teleop_anchor()
        debug_print(self.name, f"Teleop disabled (mode={self.teleop_mode})", "INFO")

    def set_target_action_delta(self, delta: np.ndarray) -> bool:
        """在**增量锚点**（接管瞬间的从臂位姿）上叠加增量，设置 target_action。

        ``target_action = teleop_slave_ref + delta``——增量遥操作写 target 的唯一入口
        （``delta`` = 主臂读数 − 主臂锚点；关节与夹爪同一套语义，逐元素相加）。
        ``step_rad`` 关节限速仍由 ``step()`` 完成；本接口不限制关节目标幅度，但夹爪目标仍按
        公开动作契约钳到 ``[0, 1]``。锚点未采样时返回 False 且不写 target（本拍保持原目标）。
        """
        if self.teleop_slave_ref is None:
            return False
        delta = np.asarray(delta, dtype=np.float64)
        if delta.shape != (self.action_dim(),) or not np.all(np.isfinite(delta)):
            raise ValueError(f"{self.name}: teleop delta must contain exactly {self.action_dim()} finite values")
        self._set_interleaved_target(self.teleop_slave_ref + delta)
        return True

    def _capture_teleop_anchor(self, master_now: np.ndarray, slave_now: np.ndarray):
        """采样增量接管锚点：主臂读数 + 从臂当前位姿（**同一拍**，即接管瞬间）。

        此后 ``target = slave_ref + (master_now − master_ref)``：增量恒从 0 开始，主从位姿差
        被一次性零化（人工把主臂摆到与从臂相近位姿后接管，二者叠加后动作连续）。
        """
        # 两端读数由调用方先备齐，再一起提交；不能留下只有一侧的半锚点。
        master_ref = np.asarray(master_now, dtype=np.float64).copy()
        slave_ref = np.asarray(slave_now, dtype=np.float64).copy()
        master_pose = slave_pose = None
        if self.teleop_follow_space == self.TELEOP_FOLLOW_POSE:
            master_joint, _ = self.split_state(master_ref)
            slave_joint, _ = self.split_state(slave_ref)
            master_pose = np.asarray(self._pose_of_joints(master_joint), dtype=np.float64).reshape(-1)
            slave_pose = np.asarray(self._pose_of_joints(slave_joint), dtype=np.float64).reshape(-1)
            if master_pose.shape != (self.POSE,) or slave_pose.shape != (self.POSE,):
                raise CartesianActionError(f"{self.name}: pose teleop anchor has invalid dimension")
            if not np.all(np.isfinite(master_pose)) or not np.all(np.isfinite(slave_pose)):
                raise CartesianActionError(f"{self.name}: pose teleop anchor contains non-finite values")
        self.teleop_master_ref = master_ref
        self.teleop_slave_ref = slave_ref
        self.teleop_master_pose_ref = None if master_pose is None else master_pose.copy()
        self.teleop_slave_pose_ref = None if slave_pose is None else slave_pose.copy()
        debug_print(self.name, "Teleop anchor captured (delta mode).", "INFO")

    def _clear_teleop_anchor(self):
        """清空增量锚点与最近主手读数（开启 / 关闭遥操作时调用）。"""
        self.teleop_master_ref = None
        self.teleop_slave_ref = None
        self.teleop_master_pose_ref = None
        self.teleop_slave_pose_ref = None
        self._teleop_target_error = None
        self._teleop_master_sample = None

    def _pose_teleop_target(self, master_joint: np.ndarray) -> np.ndarray:
        """按 absolute/delta 与轴白名单生成从臂关节目标；位姿在各臂自身 base 中表达。"""
        if self.teleop_master_pose_ref is None or self.teleop_slave_pose_ref is None or self.teleop_slave_ref is None:
            raise CartesianActionError(f"{self.name}: pose teleop anchor is unavailable")
        master_pose = np.asarray(self._pose_of_joints(master_joint), dtype=np.float64).reshape(-1)
        if master_pose.shape != (self.POSE,) or not np.all(np.isfinite(master_pose)):
            raise CartesianActionError(f"{self.name}: master pose is invalid")
        target_pose = self.teleop_slave_pose_ref.copy()
        followed = set(self.teleop_follow_axes)
        for start in range(0, self.POSE, self.POSE_DIM_PER_ARM):
            for offset, axis in enumerate(self.TELEOP_POSE_AXES):
                if axis not in followed:
                    continue
                index = start + offset
                if self.teleop_mode == self.TELEOP_MODE_DELTA:
                    delta = master_pose[index] - self.teleop_master_pose_ref[index]
                    if offset >= 3:
                        delta = float(wrap_angles(np.asarray([delta]))[0])
                    target_pose[index] = self.teleop_slave_pose_ref[index] + delta
                else:
                    target_pose[index] = master_pose[index]
            target_pose[start + 3 : start + 6] = wrap_angles(target_pose[start + 3 : start + 6])
        seed, _ = self.split_state(self.teleop_slave_ref)
        return self._prepare_target(target_pose, self.ACTION_SPACE_POSE, seed=seed)

    def _refresh_teleop_target(self, control_state: np.ndarray):
        """本拍遥操作 target 刷新（``step()`` 在遥操作开启时调用；主臂读不到 → 保持原 target）。

        ``absolute`` 直连主臂读数；``delta`` 走锚点增量——锚点尚未采样时**本拍先采样**
        （增量恒 0，target = 从臂当前位姿），保证接管瞬间不突变。关节与夹爪两段必须同拍
        读到并通过校验，才会原子替换完整目标。
        """
        try:
            master_joint = self._get_teleop_target()
            master_gripper = self._get_teleop_gripper()
            if master_joint is None or master_gripper is None:
                return  # 主臂任一段读取失败 / 未连接：保持原 target，不突变（下一拍重试）
            master_joint = np.asarray(master_joint, dtype=np.float64)
            master_gripper = np.asarray(master_gripper, dtype=np.float64)
            if master_joint.shape != (self.JOINT,) or not np.all(np.isfinite(master_joint)):
                raise ValueError(f"expected exactly {self.JOINT} finite joint values, got shape {master_joint.shape}")
            if master_gripper.shape != (self.GRIPPER,) or not np.all(np.isfinite(master_gripper)):
                raise ValueError(
                    f"expected exactly {self.GRIPPER} finite gripper values, got shape {master_gripper.shape}"
                )
            self._teleop_master_sample = (master_joint.copy(), master_gripper.copy())
            master_now = self.interleave_state(master_joint, master_gripper)
            self._teleop_target_error = None
            needs_anchor = (
                self.teleop_mode == self.TELEOP_MODE_DELTA or self.teleop_follow_space == self.TELEOP_FOLLOW_POSE
            )
            if needs_anchor and self.teleop_master_ref is None:
                slave_now = self.interleave_state(control_state[: self.JOINT], control_state[self.JOINT :])
                self._capture_teleop_anchor(master_now, slave_now)
            if self.teleop_follow_space == self.TELEOP_FOLLOW_POSE:
                target_joint = self._pose_teleop_target(master_joint)
                if self.teleop_mode == self.TELEOP_MODE_DELTA:
                    _, master_gripper_ref = self.split_state(self.teleop_master_ref)
                    _, slave_gripper_ref = self.split_state(self.teleop_slave_ref)
                    target_gripper = slave_gripper_ref + (master_gripper - master_gripper_ref)
                else:
                    target_gripper = master_gripper
                self._set_interleaved_target(self.interleave_state(target_joint, target_gripper))
                return
            if self.teleop_mode != self.TELEOP_MODE_DELTA:
                self._set_interleaved_target(master_now)
                return
            self.set_target_action_delta(master_now - self.teleop_master_ref)
        except (TypeError, ValueError, OverflowError) as exc:
            reason = str(exc) or exc.__class__.__name__
            if reason != self._teleop_target_error:
                self._teleop_target_error = reason
                debug_print(self.name, f"Ignoring invalid teleop target: {reason}", "WARNING")

    def teleop_master_sample(self) -> tuple[np.ndarray, np.ndarray] | None:
        """返回最近一次成功的主手关节 / 夹爪读数；未启用或尚无有效读数时返回 ``None``。

        样本由控制线程在刷新遥操作目标时更新，采集观测线程只读；调用方不得就地修改数组。
        """
        if not self.teleop_enabled:
            return None
        return self._teleop_master_sample

    def _get_teleop_target(self) -> np.ndarray | None:
        """遥操作关节目标源（主臂 → 从臂；返回 ``JOINT`` 维关节读数）；默认 None。

        子类实现「读主臂」这一件事即可：``absolute`` / ``delta`` 的差异全部由本基类映射。
        """
        return None

    def _get_teleop_gripper(self) -> np.ndarray | None:
        """遥操作夹爪目标源（主臂 → 从臂；返回 ``GRIPPER`` 维夹爪读数）；默认 None。"""
        return None

    def _read_teleop_grippers(self, controller_keys: tuple[str, ...]) -> np.ndarray | None:
        """按控制器顺序读取主手夹爪；缺失返回 None，非法值交由遥操作入口统一告警。"""
        values = []
        for key in controller_keys:
            value = self.controllers[key].get_gripper()
            if value is None:
                return None
            values.append(value)
        return np.asarray(values, dtype=np.float64)

    def _read_teleop_joint_segments(
        self, controller_keys: tuple[str, ...], segment_dim: int
    ) -> tuple[np.ndarray, ...] | None:
        """按控制器顺序读取主手关节段并返回独立副本；缺失返回 None，非法值统一告警。"""
        segments = []
        expected_shape = (segment_dim,)
        for key in controller_keys:
            value = self.controllers[key].get_joint()
            if value is None:
                return None
            segment = np.asarray(value, dtype=np.float64)
            if segment.shape != expected_shape:
                raise ValueError(f"master joint shape must be {expected_shape}, got {key}={segment.shape}")
            segments.append(segment.copy())
        return tuple(segments)

    # ---- 每帧推进 --------------------------------------------------------------------
    def _validate_joint_speed_config(self) -> None:
        if not np.isfinite(self.max_joint_speed_rad_s) or self.max_joint_speed_rad_s < 0:
            raise ValueError(f"{self._joint_speed_config_key} must be finite and non-negative")

    def configure_control_hz(self, control_hz: float) -> None:
        """按实际控制频率把 rad/s 限速换算为每拍最大关节增量。"""
        control_hz = float(control_hz)
        if not np.isfinite(control_hz) or control_hz <= 0:
            raise ValueError("control_hz must be finite and positive")
        self._validate_joint_speed_config()
        self.step_rad = self.max_joint_speed_rad_s / control_hz

    def _read_control_state(self) -> np.ndarray:
        """同拍读取并校验底层 ``[joint | gripper]`` 状态，用于控制重建与 delta 锚点。"""
        joints = np.asarray(self.get_observation_joint(), dtype=np.float64)
        gripper = np.asarray(self.get_observation_gripper(), dtype=np.float64)
        if joints.shape != (self.JOINT,) or gripper.shape != (self.GRIPPER,):
            raise RuntimeError(
                f"{self.name}: initial control state dims joint={joints.shape}, gripper={gripper.shape};"
                f" expected ({self.JOINT},), ({self.GRIPPER},)"
            )
        observed = np.concatenate([joints, gripper])
        if not np.all(np.isfinite(observed)):
            raise RuntimeError(f"{self.name}: refusing non-finite initial control state (dim={observed.shape[0]})")
        return observed

    def step(self, *, refresh_teleop: bool = True):
        """每拍：按需刷新遥操作 target → 关节段限速前进、夹爪段直接跟随，然后下发。

        **本 MR 的底层始终是关节控制**：本方法只碰
        ``action / target_action`` 这一条 ``[关节段 | 夹爪段]`` 向量，下发走 ``set_joint``。
        关节段按 ``step_rad`` 插值（防跳变）；夹爪段直接跟随目标（不插值，原行为）。
        首拍硬件反馈维度不符或含 NaN / Inf 时拒绝缓存与下发，下一拍重新读取，避免坏反馈
        经限速插值传播到硬件。
        """
        # 失败恢复或首次接管时可提前读取实测状态，但只有完整下发成功后才能提交到 self.action。
        control_state = self.action
        if control_state is None:
            if not self.teleop_enabled and self.target_action is None:
                return
            control_state = self._read_control_state()
        # 多频 env 只在 leader_read_hz 对应的控制拍读主臂；其余控制拍继续对缓存 target
        # 做限速推进。直接调用 step() 与兼容调度保留逐拍刷新的既有行为。
        if self.teleop_enabled and refresh_teleop:
            self._refresh_teleop_target(control_state)
        if self.target_action is None:
            return
        next_action = control_state.copy()
        next_action[: self.JOINT] = step_toward(
            control_state[: self.JOINT], self.target_action[: self.JOINT], self.step_rad
        )
        next_action[self.JOINT :] = self.target_action[self.JOINT :]  # 夹爪直接跟随（不插值）
        try:
            self._apply_action(next_action)
        except Exception:
            # 下发可能在任一控制器处中断，不能把候选值宣称为已执行，也不能继续拿旧值作插值锚点。
            # 下一次控制从硬件反馈重新初始化；若随后 safe_stop，观测 action 回退为实测 qpos。
            self.action = None
            raise
        self.action = next_action  # 只有完整下发成功后，才提交公开的实际执行值

    def _apply_action(self, action: np.ndarray):
        """把底层执行向量 ``[关节段 | 夹爪段]`` 下发到硬件（控制线程每拍；关节限速已在 ``step()`` 完成）
        ——**子类实现**。

        子类必须把控制器软限位、死区等规范化后的**真实下发值原地写回** ``action``；``step()``
        仅在所有下发成功后提交该数组为公开 ``self.action``，保证 SHM / 采集记录与硬件命令一致。

        典型实现：按自己的臂接线拆出每臂关节段（``action[i*每臂关节数 : ...]``）调
        ``controller.set_joint(关节)``（限位在控制器里），夹爪段（``action[JOINT + i]``）调
        ``controller.set_gripper(夹爪)``。
        """
        raise NotImplementedError

    # ---- 每拍状态采样 / 观测组装（**原始数据，无契约键**；由 robot server 组装 standard_obs）----
    def invalidate_motion_state(self) -> None:
        """使共享缓存失效；控制或采样失败时调用。"""
        with self._motion_lock:
            self.motion_state = None

    def sample_state(self) -> dict:
        """采样机械臂状态并原子更新缓存；失败时使已发布快照失效。"""
        return self._sample_state()

    def sample_state_event(self) -> dict:
        """采样多流状态事件，并附带读取反馈前取得的 qpos/action 共同源时间。"""
        return self._sample_state(time.time_ns())

    def _sample_state(self, sample_timestamp_ns: int | None = None) -> dict:
        """执行一次状态采样；仅多流事件传入源时间。"""
        self.seq += 1
        try:
            # _sample_motion_state() 在完整构造成功后才原子替换引用；采样期间保留上一份完整快照。
            return self._sample_motion_state(sample_timestamp_ns)
        except Exception:
            # 阻止相机取帧完成后的观测继续发布旧状态。
            self.invalidate_motion_state()
            raise

    def _sample_motion_state(self, sample_timestamp_ns: int | None = None) -> dict:
        """采样机械臂侧状态并缓存：状态、实际执行向量及可选实测 / 目标位姿。

        由 env 状态采样路径在控制 worker 调用；seq 自增，供 server 上报。
        〚observations/qpos〛= **状态向量**（每臂「值 + 夹爪」交错：关节角 + 夹爪，与动作空间无关——
        数采 / VLA 要的就是它）；〚action〛= **本拍实际执行向量**（同维同布局：关节 + 夹爪，尚未
        执行时回退状态）；实测位姿由**同一拍关节角**正解，支持位姿动作时另发布目标关节段的
        正解（``observations/pose`` / ``observations/pose_target``；``POSE = 0`` 的机器人不提供）；
        ``sample_state_event()`` 在读取反馈前记录 ``timestamps_ns``；单线程调试用的
        ``sample_state()`` 不扩展逐流时间字段。
        """
        joints = self.get_observation_joint()  # 纯关节反馈；qpos 只在契约边界拼装
        gripper = self.get_observation_gripper()  # 夹爪（每臂 1，分段排布）
        joints = np.asarray(joints, dtype=np.float64).reshape(-1)
        gripper = np.asarray(gripper, dtype=np.float64).reshape(-1)
        if joints.shape != (self.JOINT,) or gripper.shape != (self.GRIPPER,):
            raise RuntimeError(
                f"{self.name}: observed state dims joint={joints.shape}, gripper={gripper.shape};"
                f" expected ({self.JOINT},), ({self.GRIPPER},)"
            )
        if not np.all(np.isfinite(joints)) or not np.all(np.isfinite(gripper)):
            raise RuntimeError(f"{self.name}: observed joint/gripper state contains non-finite values")
        pose = self.get_observation_pose(joints)
        if pose is not None:
            pose = np.asarray(pose, dtype=np.float64).reshape(-1)
            if pose.shape != (self.POSE,) or not np.all(np.isfinite(pose)):
                raise RuntimeError(f"{self.name}: observed pose must contain exactly {self.POSE} finite values")
        qpos = self.interleave_state(joints, gripper)  # 状态向量（每臂「关节 + 夹爪」）
        action = self.get_action()
        if action is None:
            action = qpos.copy()  # 尚无可信执行值时回退实测状态（保证观测含有效 action）
        target = self._target_snapshot() if self.target_action is not None or self.action is not None else None
        state = {
            self.KEY_QPOS: qpos,
            self.KEY_ACTION: action,
            self.KEY_JOINT_TARGET: self.interleave_state(
                joints if target is None else target[: self.JOINT],
                gripper if target is None else target[self.JOINT :],
            ),
        }
        if sample_timestamp_ns is not None:
            state[KEY_TIMESTAMPS_NS] = {
                self.KEY_QPOS: sample_timestamp_ns,
                self.KEY_ACTION: sample_timestamp_ns,
            }
        if pose is not None:
            state[self.KEY_POSE] = pose
        if self.motor_telemetry_enabled:
            telemetry = self.get_motor_telemetry()
            if telemetry is not None:
                state.update(telemetry)
                if sample_timestamp_ns is not None:
                    state[KEY_TIMESTAMPS_NS].update({key: sample_timestamp_ns for key in telemetry})
        if self.pose_target_dim() > 0:
            # 初始帧尚无目标/实际指令时，目标位姿回退本拍已采样关节，禁止再次读取硬件。
            target_joints = joints if target is None else target[: self.JOINT]
            pose_target = self.get_target_pose(target_joints)
            if pose_target is None:
                raise RuntimeError(f"{self.name}: target pose is unavailable")
            pose_target = np.asarray(pose_target, dtype=np.float64).reshape(-1)
            if pose_target.shape != (self.POSE,) or not np.all(np.isfinite(pose_target)):
                raise RuntimeError(f"{self.name}: target pose must contain exactly {self.POSE} finite values")
            state[self.KEY_POSE_TARGET] = pose_target
        with self._motion_lock:
            self.motion_state = state
        return state

    def _configure_depth_modes(self, profiles: dict[str, dict]) -> None:
        """从逐相机 profile 派生硬件开流集合与在线发布集合。"""
        invalid = [name for name in self.DEPTH_CAMERAS if name not in self.IMAGE_NAMES]
        if invalid:
            raise ValueError(f"{type(self).__name__}.DEPTH_CAMERAS contains unknown cameras {invalid}")
        explicit = {name: profile["depth_mode"] for name, profile in profiles.items() if "depth_mode" in profile}
        invalid_modes = {name: mode for name, mode in explicit.items() if mode not in self.DEPTH_MODES}
        if invalid_modes:
            raise ValueError(f"camera depth_mode must be one of {list(self.DEPTH_MODES)}: {invalid_modes}")
        modes = {name: explicit.get(name, self.DEPTH_MODE_OFF) for name in self.IMAGE_NAMES}
        unsupported = [
            name for name, mode in modes.items() if mode != self.DEPTH_MODE_OFF and name not in self.DEPTH_CAMERAS
        ]
        if unsupported:
            raise ValueError(f"cameras without depth support cannot enable depth_mode: {unsupported}")
        self.depth_modes = modes
        self.depth_stream_cameras = [name for name, mode in modes.items() if mode != self.DEPTH_MODE_OFF]
        self.depth_cameras = [name for name, mode in modes.items() if mode == self.DEPTH_MODE_ALIGNED]

    def depth_stream_camera_names(self) -> list[str]:
        """本次启动硬件深度流的相机名；``stream_only`` 与 ``aligned`` 均可非空。"""
        return list(self.depth_stream_cameras)

    def depth_camera_names(self) -> list[str]:
        """实际发布在线深度观测的相机名；仅 ``aligned`` 模式可非空。"""
        return list(self.depth_cameras)

    def get_camera_info(self, name: str) -> dict:
        """单个相机的静态元数据（键名与 edge adapter 契约一致）——子类按需覆盖。

        缺省问 sensor 的 ``camera_information()``（尺寸 / 彩色内参 / 深度比例）；无 sensor
        或 sensor 未提供时回退 ``IMAGES`` 的尺寸，内参为空。
        """
        sensor = self.sensors.get(name)
        info = getattr(sensor, "camera_information", None)
        if callable(info):
            return dict(info())
        width, height = self.IMAGES.get(name, (0, 0))
        return {"name": name, "width": int(width), "height": int(height), "intrinsics": {}, "depth": None}

    def camera_mount(self, name: str) -> tuple[str, str | None]:
        """相机的安装方式 → ``(mount, arm)``（装配事实，取自 ``WRIST_CAMERAS``）。

        - ``("wrist", "<臂名>")``：装在末端法兰上，世界位姿随臂动（外参 = ``T_flange_cam``）；
        - ``("fixed", None)``：装在工作台 / 机身，外参是常数 ``T_world_cam``。
        """
        arm = self.WRIST_CAMERAS.get(name)
        return ("wrist", str(arm)) if arm else ("fixed", None)

    def camera_meta(self) -> list[dict]:
        """各相机静态元数据（顺序 = ``IMAGE_NAMES``）——robot server 的 ``GET /v1/cameras`` 用。

        深度段只对生效的深度相机保留（其余 ``depth: null``），另附安装方式（``mount`` / ``arm``）。
        标定外参另由 ``frames``（frames.json 原样）承载。
        """
        depth_names = set(self.depth_camera_names())
        infos = []
        for name in self.IMAGE_NAMES:
            info = self.get_camera_info(name)
            if name not in depth_names:
                info["depth"] = None
            mount, arm = self.camera_mount(name)
            info["mount"] = mount
            info["arm"] = arm
            infos.append(info)
        return infos

    def capture_images(self) -> dict:
        """批量读取各相机并组装为契约键，供单线程调试使用。

        运行时逐相机 worker 使用 ``get_observation_frame()``，不会调用本接口。
        """
        return {
            f"{self.CAMERA_PREFIX}{name}": image for name, image in zip(self.IMAGE_NAMES, self.get_observation_images())
        }

    def capture_frames(self) -> dict:
        """读取本拍彩色/深度帧并组装在线观测。"""
        frames = dict(zip(self.IMAGE_NAMES, self.get_observation_frames(), strict=True))
        return self.images_observation(
            {name: frame["color"] for name, frame in frames.items()},
            {name: frame.get("depth") for name, frame in frames.items()},
        )

    def get_observation_image(self, name: str):
        """读取单个相机；支持多频读取的子类必须实现单 sensor 访问。"""
        if name not in self.IMAGE_NAMES:
            raise KeyError(f"unknown camera {name!r}")
        raise NotImplementedError(f"{type(self).__name__} does not implement independent camera reads")

    def get_observation_frame(self, name: str) -> dict:
        """读取一个相机帧；子类可附带硬件 Unix 时间与来源。"""
        timestamp_ns = time.time_ns()
        return {
            "color": self.get_observation_image(name),
            "depth": None,
            KEY_TIMESTAMP_NS: timestamp_ns,
            KEY_TIMESTAMP_METADATA: {"color": {"source": "host_capture_start"}},
        }

    def images_observation(self, images: dict, depths: dict | None = None) -> dict:
        """把按相机名缓存的彩色与深度帧组装为契约键，不访问硬件。"""
        observation = {f"{self.CAMERA_PREFIX}{name}": image for name, image in images.items()}
        for name, depth in (depths or {}).items():
            if name in self.depth_cameras and depth is not None:
                observation[f"{self.DEPTH_PREFIX}{name}"] = depth
        return observation

    def frames_observation(self, frames: dict[str, dict]) -> dict:
        """把逐相机彩色/深度帧与源时间组装为录制事件，不访问硬件。"""
        timestamps = {}
        metadata = {}
        out = {KEY_TIMESTAMPS_NS: timestamps, KEY_TIMESTAMP_METADATA: metadata}
        for name, frame in frames.items():
            topic = f"{self.CAMERA_PREFIX}{name}"
            out[topic] = frame["color"]
            depth = frame.get("depth")
            if name in getattr(self, "depth_cameras", ()) and depth is not None:
                out[f"{self.DEPTH_PREFIX}{name}"] = depth
            stream_timestamp_ns = frame.get(KEY_TIMESTAMPS_NS, {}).get("color")
            timestamp_ns = frame.get(KEY_TIMESTAMP_NS)
            if stream_timestamp_ns is None and timestamp_ns is None:
                raise ValueError(f"camera frame {name!r} is missing a source timestamp")
            timestamps[topic] = int(timestamp_ns if stream_timestamp_ns is None else stream_timestamp_ns)
            source = frame.get(KEY_TIMESTAMP_METADATA, {}).get("color")
            if source is not None:
                metadata[topic] = source
        return out

    def configure_camera_profiles(self, profiles: dict | None) -> None:
        """绑定逐相机硬件 profile；具体机器人在 connect 时消费。"""
        values = {str(name): dict(profile or {}) for name, profile in (profiles or {}).items()}
        if values and set(values) != set(self.IMAGE_NAMES):
            raise ValueError("streams.cameras.profiles must match robot IMAGE_NAMES")
        self._configure_depth_modes(values)
        self.camera_profiles = values

    def build_observation(
        self,
        frames: dict[str, dict] | None = None,
    ) -> dict | None:
        """组装完整观测 = 最新缓存机械臂状态 + 本拍相机帧（**观测线程调用**）。

        首个机械臂快照尚未产生，或最近采样失败使共享缓存失效时 ``motion_state`` 为空，
        此时返回 None（本拍不出观测，由 env 观测线程跳过，下一拍重试）。正常采样更新期间
        继续读取上一份完整快照；相机取帧完成后，在锁内选择当时最新的完整快照并打点。
        """
        with self._motion_lock:
            if self.motion_state is None:
                return None  # 无状态时不阻塞读取相机；控制线程下一拍采样成功后再重试
        frames = frames or {}
        # Per-stream timing belongs to recorder events. Preview consumers only need image
        # payloads and the aggregate preview timestamp below.
        images = self.images_observation(
            {name: frame["color"] for name, frame in frames.items()},
            {name: frame.get("depth") for name, frame in frames.items()},
        )
        with self._motion_lock:
            state = self.motion_state  # 相机读取期间允许健康控制拍刷新状态，始终拼最新完整快照
            if state is None:
                return None
            # 先选定完整状态再打点：保证本帧所带状态已经在 timestamp 前发布，避免控制拍恰好
            # 在「打点 → 读快照」之间完成而产生反向时间关系。二者置于同一临界区，控制线程
            # 只能在本帧选定状态并打点之后再发布下一份快照。
            timestamp = time.time()
            preview_state = {key: value for key, value in state.items() if key != KEY_TIMESTAMPS_NS}
            observation = {
                **preview_state,
                **images,
                self.KEY_TIMESTAMP: timestamp,
            }
            return observation

    def get_observation(self) -> dict:
        """完整观测 = 现场采样机械臂状态 + 相机帧（**单线程调用**）。

        ⚠️ 相机取帧会阻塞，故**勿在控制 worker 调用**。本方法只供单线程脚本 / 调试整体取一帧。
        """
        state = self.sample_state()
        images = self.capture_frames() if self.depth_cameras else self.capture_images()
        timestamp = time.time()  # 帧时刻（取帧完成后打点，与 build_observation 同口径）
        return {**state, **images, self.KEY_TIMESTAMP: timestamp}

    def get_observation_joint(self) -> np.ndarray:
        """当前帧**纯关节角**（扁平 ``JOINT`` 维，每臂 6）——**子类实现**。

        本钩子不含夹爪；契约键 ``observations/qpos`` 由 ``sample_state()`` 将本结果与
        ``get_observation_gripper()`` 按臂交错后生成。
        读不到可信读数时应**响亮报错**（``RuntimeError``），而不是返回半个观测。
        """
        raise NotImplementedError

    def get_observation_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        """末端位姿（扁平 ``POSE`` 维：各臂 ``xyz + rpy``）——**子类按需实现**，缺省不提供。

        提供位姿的机器人（``POSE > 0``）用**同一拍关节角**让控制器的静态正解函数正算；
        关节读数缺失 / 非法时可返回 NaN 向量，
        ``sample_state()`` 会拒绝该帧，避免发布坏位姿或复用上一帧旧值。
        不提供位姿的机器人（``POSE = 0``）**不用覆盖**：此处返回 ``None``（观测里没有
        ``observations/pose`` 键）。
        """
        return None

    def get_target_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        """支持位姿动作时，返回 ``joints``（或当前目标）的正解位姿。"""
        del joints
        return None

    def get_observation_gripper(self) -> np.ndarray:
        """当前帧夹爪（扁平 ``GRIPPER`` 维 = 每臂 1，分段排布）。

        夹爪不再是独立观测键，而是**状态向量的每臂末位**（``observations/qpos``）；本钩子供
        ``sample_state()`` 拼装状态向量用，仍是控制器实测值。读不到时可返回 NaN 向量。
        """
        if not self.ARM_NAMES:
            raise NotImplementedError(
                f"{type(self).__name__} must declare ARM_NAMES and ARM_CONTROLLERS"
                " or override get_observation_gripper()"
            )
        values = []
        for arm in self.ARM_NAMES:
            gripper = self._controller_for_arm(arm).get_gripper()
            values.append(np.nan if gripper is None else float(self._exact_vector(gripper, 1, f"{arm} gripper")[0]))
        return np.asarray(values, dtype=np.float64)

    def get_observation_images(self) -> list:
        """读取各相机 raw RGB 帧（list，顺序对齐 IMAGE_NAMES；子类实现）。

        由 ``capture_images()`` 组装为 observations/images/<cam_name> 成员（观测线程调用）。
        读取异常必须包装为 ``CameraReadError(name, cause)``，供兼容调度精确上报故障相机。
        """
        raise NotImplementedError

    def get_observation_frames(self) -> list[dict]:
        """读取全部相机同拍帧；旧机器人默认只提供彩色。"""
        return [{"color": image, "depth": None} for image in self.get_observation_images()]

    def get_action(self) -> np.ndarray | None:
        """当前实际执行动作（公开逐臂 ``[joint..., gripper]`` 布局）；尚未执行 → None。"""
        if self.action is None:
            return None
        return self.interleave_state(self.action[: self.JOINT], self.action[self.JOINT :])

    # ---- 生命周期（env / server 调用）----------------------------------------------------
    def connect(self):
        """连接硬件（子类实现；虚拟机器人直接 ready）。"""
        self.ready = True

    def disconnect(self):
        """断开硬件 / 释放资源（子类实现）。"""
        pass

    def _disconnect_components(self, *groups: tuple[str, dict]) -> None:
        """逐个断开硬件组件；单个失败不跳过其余清理，最后再报告首个错误。"""
        first_error: tuple[str, str, Exception] | None = None
        for kind, components in groups:
            for name, component in components.items():
                try:
                    component.disconnect()
                except Exception as exc:  # noqa: BLE001 硬件清理必须 best-effort 继续处理其余组件
                    if first_error is None:
                        first_error = (kind, name, exc)
                    debug_print(self.name, f"Disconnect {kind} {name} failed: {exc}", "ERROR")
                else:
                    debug_print(self.name, f"Disconnect {kind} {name} done", "INFO")
        if first_error is not None:
            kind, name, error = first_error
            raise RuntimeError(f"{self.name}: failed to disconnect {kind} {name}") from error
