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

"""Single RM mobile: direct RM arm, camera, and independently expiring base commands."""

import time
from dataclasses import dataclass

import cv2
import numpy as np
from utils.data_handler import debug_print

from motrix_edge.adapter.base_twist import normalize_base_twist
from robot.base_robot import BaseRobot, CameraReadError
from robot.controller.alicia_input import AliciaJointInput
from robot.controller.base_velocity import BaseVelocity
from robot.controller.rm_controller import RmController
from robot.sensor.realsense_sensor import RealsenseSensor
from robot.sensor.v4l2_sensor import V4l2Sensor


def _parse_endpoint(value: str, what: str) -> tuple[str, int]:
    """解析 ``host:port``（配置接线值；缺失 / 畸形在构造期响亮失败）。"""
    text = str(value).strip()
    host, sep, port = text.rpartition(":")
    if not sep or not host or not port.isdigit():
        raise ValueError(f"invalid {what} endpoint {value!r} (expect host:port)")
    return host, int(port)


@dataclass(frozen=True)
class BaseTwistPlan:
    executor: str
    values: tuple[float, float, float]


class SingleRmMobileRobot(BaseRobot):
    INDEPENDENT_CAMERA_READS = True
    NAME = "single_rm_mobile"
    ADAPTER_TYPE = "single_rm_mobile"
    ROBOT_MODEL_ID = "single-rm-mobile"
    ROBOT_MODEL_VERSION = "0.0.0"
    CAPABILITIES = {
        "capture": True,
        "execute": True,
        "streaming": True,
    }

    IMAGE_NAMES = ["cam_wrist"]  # 腕部 D435（eye-in-hand）
    IMAGES = {name: (640, 480) for name in IMAGE_NAMES}
    CAMERA_KINDS = {name: "realsense" for name in IMAGE_NAMES}
    DEPTH_CAMERAS: tuple[str, ...] = tuple(IMAGE_NAMES)  # D435 具备深度硬件能力（经 streams 相机 profile 启用）
    SHM_NAME = "single_rm_mobile_obs"
    # 硬件接线（值必填、只在配置里给：robot.ports / robot.cameras）
    PORT_ROLES = ("arm", "udp", "chassis", "master")
    PORT_KINDS = {"arm": "tcp-json", "udp": "udp-listen", "chassis": "tcp", "master": "serial"}

    ARM_NAMES = ("arm",)
    ARM_CONTROLLERS = {"arm": "arm"}  # 臂名 -> 执行控制器
    JOINTS_PER_ARM = 6
    JOINT = 6
    GRIPPER = 1
    POSE = 0  # 一期不提供末端位姿观测（位姿动作空间随之不可用）
    # 遥操作只支持关节跟随（本机型无 FK/IK 解算器，pose 跟随在 resolve 即拒）
    TELEOP_FOLLOW_SPACES = (BaseRobot.TELEOP_FOLLOW_JOINT,)

    ACTION_SPACES = (
        BaseRobot.ACTION_SPACE_JOINT,
        BaseRobot.ACTION_SPACE_GRIPPER,
    )

    # 标准装配固定包含 Alicia 主手；是否跟随由遥操作开关决定。
    HAS_TELEOP_MASTER = True

    # 关节软限位（弧度，逐关节 [min, max]）——RM65-BI 官方 URDF
    # （rm_Lifting_robot_65B_jaw_description/urdf/rm65.urdf.xacro）。execute 目标与每拍透传值
    # 都钳制在此范围内（透传无规划，控制器侧不拦越界）；adapter 侧镜像同值供 Console 渲染
    # 滑块量程。配置键 ``robot.joint_limits_rad`` 可按现场收窄（每行 [min, max]）。
    JOINT_LIMITS_RAD = (
        (-3.11, 3.11),
        (-2.27, 2.27),
        (-2.36, 2.36),
        (-3.11, 3.11),
        (-2.23, 2.23),
        (-6.28, 6.28),
    )

    # reset 的规划速度（movej 的 v 百分比 0~1）与收敛判定
    RESET_MOVEJ_SPEED = 0.2
    RESET_TIMEOUT_S = 15.0
    RESET_TOL_RAD = 0.03
    RESET_SETTLE_S = 0.15  # 停流后等在途最后一帧落地（30Hz 周期 ≈33ms，取若干拍余量）
    # 收敛→恢复透传之间的强制间隔：上报位置到位 ≠ 控制器 movej 已收尾（current_trajectory_state
    # 广播晚 ~0.5s），期间叠加透传帧 = 混用 → 运动状态被打断（抽动/冻结/set_gripper 被拒）。
    # 官方纪律"透传期间勿混其他运动接口"。
    RESET_RESUME_SETTLE_S = 2.0

    def __init__(self, robot_config: dict | None = None):
        config = dict(robot_config or {})
        config.setdefault(
            "init_joint",
            [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0],  # 竖直朝上（RM 常规 home）
        )
        config.setdefault("init_gripper", [1.0])  # 1 = 张开
        super().__init__(config)
        teleop = config.get("teleop", {})
        if not isinstance(teleop, dict):
            raise ValueError("robot.teleop must be a mapping")
        if "master" in teleop:
            raise ValueError("robot.teleop.master is removed; Alicia is required, configure robot.ports.master")
        allow_absolute = teleop.get("allow_absolute", False)
        if not isinstance(allow_absolute, bool):
            raise ValueError("robot.teleop.allow_absolute must be boolean")
        self._allow_absolute_teleop = allow_absolute
        self._master_input = AliciaJointInput()
        self._master_gripper = None
        # 关节软限位：配置覆盖（robot.joint_limits_rad，可按现场收窄）或类常量（厂商 URDF）
        raw_limits = config.get("joint_limits_rad")
        limits = np.asarray(raw_limits if raw_limits is not None else self.JOINT_LIMITS_RAD, dtype=np.float64).reshape(
            -1, 2
        )
        if (
            limits.shape != (self.JOINT, 2)
            or not np.all(np.isfinite(limits))
            or not bool(np.all(limits[:, 0] < limits[:, 1]))
        ):
            raise ValueError(
                f"{self.name}: invalid robot.joint_limits_rad {raw_limits!r} "
                f"(expect [min, max] × {self.JOINT}, min < max)"
            )
        self._joint_limits = limits
        # 生效限位打印到启动日志：限位收紧/覆盖是否真正生效一眼可查
        debug_print(
            self.name,
            "joint limits (rad): " + " ".join(f"[{lo:+.3f},{hi:+.3f}]" for lo, hi in self._joint_limits),
            "INFO",
        )
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.camera_devices = self._required_devices("cameras", self.IMAGE_NAMES)
        arm_host, arm_port = _parse_endpoint(self.ports["arm"], "robot.ports.arm")
        chassis_host, chassis_port = _parse_endpoint(self.ports["chassis"], "robot.ports.chassis")
        udp_raw = str(self.ports["udp"]).strip()
        if not udp_raw.isdigit():
            raise ValueError(f"invalid robot.ports.udp {self.ports['udp']!r} (expect local port digits)")
        self.controllers: dict = {
            self.ARM_CONTROLLERS["arm"]: RmController(
                name="rm",
                arm_host=arm_host,
                arm_port=arm_port,
                udp_port=int(udp_raw),
                chassis_host=chassis_host,
                chassis_port=chassis_port,
            )
        }
        self.sensors: dict = {name: RealsenseSensor(name) for name in self.IMAGE_NAMES}
        from robot.controller.alicia_teach_controller import AliciaTeachController

        self.controllers["master"] = AliciaTeachController("master")

        config = self.robot_config.get("base", {})
        if not isinstance(config, dict) or set(config) - {"max_linear_m_s", "max_angular_rad_s", "command_timeout_s"}:
            raise ValueError("invalid robot.base configuration")
        self._max_linear = config.get("max_linear_m_s", 0.1)
        self._max_angular = config.get("max_angular_rad_s", 0.2)
        for value, cap in ((self._max_linear, 0.5), (self._max_angular, 1.0)):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not np.isfinite(value)
                or not 0 < value <= cap
            ):
                raise ValueError("base velocity limits must be positive and within hardware limits")
        self._base = BaseVelocity(
            lambda angular, linear: self._controller.chassis.joy_once(angular, linear),
            timeout_s=config.get("command_timeout_s", 0.3),
        )

    @property
    def _controller(self) -> RmController:
        return self._controller_for_arm("arm")

    # ---- 取数 ------------------------------------------------------------------
    def get_observation_joint(self) -> np.ndarray:
        """当前帧关节角（rad 6）。UDP 断流 / ``err`` 非零 / 臂通道断 → 抛错（health 降级路径）。"""
        ok, reason = self._controller.healthy()
        if not ok:
            raise RuntimeError(f"{self.name}: rm arm unhealthy ({reason})")
        return self._controller.get_joint()

    def get_observation_gripper(self) -> np.ndarray:
        """夹爪观测 = **最近下发值**（0~1）。EG2 状态回读恒 0（固件损坏），不做回读。"""
        return np.asarray([self._controller.get_gripper()], dtype=np.float64)

    # ---- 每拍下发（基类限速后的候选值；真实下发值原地写回）------------------------
    def _apply_action(self, action: np.ndarray):
        """逐帧下发：关节透传（机型限位钳制）+ 夹爪量化直跟（内部变化才发）。

        契约：把规范化后的**真实下发值原地写回** ``action``（限位钳制后的关节段、量化行程
        换算回 0~1 的夹爪段）——基类仅在完整下发成功后把它提交为公开 ``self.action``，
        保证 SHM / 采集记录与硬件命令一致。通道断开抛错 → 停流记账。
        """
        joints = np.clip(
            np.asarray(action[: self.JOINT], dtype=np.float64),
            self._joint_limits[:, 0],
            self._joint_limits[:, 1],
        )
        gripper = float(action[self.JOINT])
        controller = self._controller
        controller.set_joint(joints)
        controller.set_gripper(gripper)
        action[: self.JOINT] = joints
        action[self.JOINT] = controller.get_gripper()

    def _connect_devices(self):
        """连接 RM 协议通道与腕部 D435；底盘看门狗由 connect 启动。"""
        self._master_input.reset()
        self.controllers["master"].connect(port=self.ports["master"], collect_frequency_hz=30.0)
        self._controller.connect()
        debug_print(self.name, "Setup rm controller done", "INFO")
        for name in self.IMAGE_NAMES:
            profile = self.camera_profiles.get(name, {})
            connect_kwargs = {
                "device": self.camera_devices[name],
                "pixel_format": "raw",  # RealSense 原生 RGB ndarray，省一次编解码
                "enable_depth": name in self.depth_stream_cameras,
            }
            if profile:
                connect_kwargs.update(
                    color_size=(profile["width"], profile["height"]),
                    color_fps=profile["stream_fps"],
                )
            self.sensors[name].connect(**connect_kwargs)
        debug_print(self.name, "Setup sensors done", "INFO")
        self.ready = True

    def _disconnect_devices(self):
        """断开控制器与相机（幂等）。"""
        self.ready = False
        self._disconnect_components(("controllers", self.controllers), ("sensors", self.sensors))

    # ---- Alicia 主手（只提供输入；映射仍归 BaseRobot）---------------------
    def enable_teleop(self, mode=None, follow_space=None, follow_axes=None):
        """默认选择 delta；absolute 需要显式配置放行。

        ``ValueError`` → env 命令环记 rejected、原因回传前端；**不能返回 False**——那会被
        记成 applied，UI 显示遥操作已开而从臂目标纹丝不动。
        """
        requested = self.TELEOP_MODE_DELTA if mode is None else mode
        if requested == self.TELEOP_MODE_ABSOLUTE and not self._allow_absolute_teleop:
            raise ValueError("absolute teleop requires calibrated mapping and robot.teleop.allow_absolute=true")
        self.resolve_teleop_follow(follow_space, follow_axes)
        if requested not in self.TELEOP_MODES:
            raise ValueError("invalid teleop mode")
        self.safe_stop()
        return super().enable_teleop(requested, follow_space=follow_space, follow_axes=follow_axes)

    def disable_teleop(self):
        super().disable_teleop()
        if hasattr(self, "_master_input"):
            self._master_input.reset()
            self._master_gripper = None

    def _get_teleop_target(self):
        # The controller reads joint + gripper under one lock and verifies producer freshness.
        sample = self.controllers["master"].read_sample(max_age_s=0.3)
        gripper = float(sample["gripper"])
        if not np.isfinite(gripper) or not 0 <= gripper <= 1:
            raise RuntimeError("invalid Alicia master gripper")
        joint = self._master_input.update(sample["joint"])
        self._master_gripper = None if joint is None else np.asarray([gripper])
        return joint

    def _get_teleop_gripper(self):
        return self._master_gripper

    def get_observation_frame(self, name: str) -> dict:
        """读取相机本拍帧——彩色恒有，深度仅在开启时有（同一次 ``get_information()`` 同拍同源）。"""
        sensor = self.sensors[name]
        info = sensor.get_information()
        color = info.get("color") if info else None
        if color is None:
            raise CameraReadError(name, RuntimeError("no camera frame"))
        if getattr(sensor, "pixel_format", V4l2Sensor.PIXEL_FORMAT_JPG) != V4l2Sensor.PIXEL_FORMAT_JPG:
            decoded = color  # raw：已是 RGB（HxWx3）
        else:
            decoded = cv2.imdecode(color, cv2.IMREAD_COLOR)
            if decoded is None:
                raise CameraReadError(name, RuntimeError("JPEG decode failed"))
            decoded = decoded[:, :, ::-1]  # BGR → RGB
        from utils.observation_time import (
            KEY_TIMESTAMP_METADATA,
            KEY_TIMESTAMP_NS,
            KEY_TIMESTAMPS_NS,
        )

        return {
            "color": decoded,
            "depth": info.get("depth"),
            KEY_TIMESTAMP_NS: info.get(KEY_TIMESTAMP_NS),
            KEY_TIMESTAMPS_NS: info.get(KEY_TIMESTAMPS_NS, {}),
            KEY_TIMESTAMP_METADATA: info.get(KEY_TIMESTAMP_METADATA, {}),
        }

    # ---- reset（特殊化：停流 → movej → 收敛 → 恢复流）--------------------------
    def _reset_arm(self):
        """复位到 ``init_joint``：停流 → ``movej`` 规划 → 轮询 UDP 收敛 → 恢复常规透传流。

        与基类的「非阻塞目标复位」不同：透传纪律要求先规划到位再开流（角度差过大臂不动），
        因此本实现**阻塞**（movej 旅行 + 收敛判定，超时 ``RESET_TIMEOUT_S`` 抛错）。
        """
        self.disable_teleop()
        self.target_action = None  # 停流：step() 不再下发（与 safe_stop 同一机制）
        time.sleep(self.RESET_SETTLE_S)  # 等在途最后一帧落地；不新增运动指令
        controller = self._controller
        result = controller.movej(np.asarray(self.init_joint, dtype=np.float64), speed=self.RESET_MOVEJ_SPEED)
        if result is None:
            raise RuntimeError(f"{self.name}: reset movej no reply (channel down?)")
        init = np.asarray(self.init_joint, dtype=np.float64).reshape(-1)
        deadline = time.time() + self.RESET_TIMEOUT_S
        while True:
            joints = controller.get_joint()  # UDP 缺流抛错
            if float(np.max(np.abs(joints - init))) <= self.RESET_TOL_RAD:
                break
            if time.time() >= deadline:
                raise RuntimeError(
                    f"{self.name}: reset not converged in {self.RESET_TIMEOUT_S:.0f}s "
                    f"(max err {float(np.max(np.abs(joints - init))):.4f} rad)"
                )
            time.sleep(0.1)
        time.sleep(self.RESET_RESUME_SETTLE_S)  # 等控制器 movej 真正收尾
        super().reset()  # 目标 = init（夹爪也复位）
        self.action = None  # 强制下一拍从硬件反馈重读实测（movej 旅行后缓存已过期）
        debug_print(self.name, "reset converged to init_joint", "INFO")

    def executor_layouts(self):
        layouts = {name: sum(dim for _, dim in segments) for name, segments in self.action_layouts().items()}
        return {"arm/arm": layouts, "base": {"twist": 3}}

    def joint_limits(self):
        """Publish configured arm limits, not the adapter's static mirror."""
        return {"arm": self._joint_limits.tolist()}

    def connect(self):
        try:
            self._connect_devices()
            self._base.start()
        except Exception:
            self.ready = False
            try:
                self._base.close()
            finally:
                self._disconnect_devices()
            raise

    def disconnect(self):
        self.ready = False
        BaseRobot.safe_stop(self)
        try:
            self._base.close()
        finally:
            self._disconnect_devices()

    def plan_executor_action(self, executor, layout, values):
        if executor == "base":
            vector = normalize_base_twist(layout, values, max_linear=self._max_linear, max_angular=self._max_angular)
            return BaseTwistPlan(executor, tuple(vector))
        return super().plan_executor_action(executor, layout, values)

    def apply_action_group(self, actions, *, commit_guard):
        plans = self.plan_action_group(actions)
        target = None
        gripper_updates = []
        twist = None
        for item in plans:
            if isinstance(item, BaseTwistPlan):
                twist = item.values
            else:
                target, update = self._prepare_layout_plan(item.plan, target)
                if update is not None:
                    gripper_updates.append(update)

        def commit():
            # No I/O here: an expired/cancelled receipt cannot move either device.
            self._base.check()
            if twist is not None:
                self._base.set_target(twist[0], twist[2])
            if target is not None:
                for scope, values in gripper_updates:
                    self._update_gripper_clip_state(scope, values)
                self.target_action = target

        commit_guard(commit)

    def step(self, *, refresh_teleop=True):
        try:
            self._base.check()
            ok, reason = self._controller.healthy()
            if not ok:
                raise RuntimeError(f"RM arm unhealthy: {reason}")
            super().step(refresh_teleop=refresh_teleop)
            self._base.tick()
        except Exception:
            self.safe_stop()
            raise

    def safe_stop(self):
        BaseRobot.safe_stop(self)
        self._base.stop()

    def reset(self):
        self.safe_stop()
        self._reset_arm()
