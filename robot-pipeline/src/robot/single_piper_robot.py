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

"""SinglePiperRobot —— 左 Piper 主臂 + 右 Piper 从臂 + 头部/右腕相机。

由**两个 Piper 机械臂**组成：一个为 Leader（主臂，只读取，经 ``set_leader_mode()`` 进入
主臂模式，用 ``get_leader_joint_angles()`` 读关节），一个为 Follower（从臂，执行动作）。
相机与 dev 已真机验证拓扑一致：头部与右腕两路 RealSense 独立采集。

- 动作维度：Follower 单臂 6 关节（``JOINT=6``，joint 空间）+ 1 夹爪（``GRIPPER=1``，gripper 空间）——
  夹爪不拼在关节向量里。
- 遥操作：``_get_teleop_target()`` / ``_get_teleop_gripper()`` 分别返回 Leader 主臂的关节与
  夹爪段；当前 Leader 夹爪输入固定为张开值 1。
- 硬件 SDK（pyAgxArm）**仅在机器人端安装**；obs/action 形态由类常量固定（无 profile）。
"""

import cv2
import numpy as np
from utils.data_handler import debug_print  # noqa: E402
from utils.observation_time import KEY_TIMESTAMP_METADATA, KEY_TIMESTAMP_NS, KEY_TIMESTAMPS_NS

from robot.base_robot import BaseRobot, CartesianActionError
from robot.controller.piper_controller import PiperController  # noqa: E402
from robot.controller.piper_mit_profiles import resolve_mit_profiles  # noqa: E402
from robot.dynamics.gravity import validate_gravity_config
from robot.kinematics import IK_CONFIG_KEYS
from robot.sensor.realsense_sensor import RealsenseSensor


class SinglePiperRobot(BaseRobot):
    NAME = "single_piper"
    ADAPTER_TYPE = "single_piper"
    ROBOT_MODEL_ID = "single-piper"
    ROBOT_MODEL_VERSION = "0.0.0"
    CAPABILITIES = {
        "capture": True,
        "execute": True,
        "streaming": True,
    }

    JOINT = 6  # Follower 单臂：6 关节角（joint 空间）
    GRIPPER = 1  # Follower 单臂：1 夹爪（gripper 空间）
    ARM_NAMES = ("right",)
    ARM_CONTROLLERS = {"right": "right_arm"}
    JOINTS_PER_ARM = 6
    POSE_DIM_PER_ARM = 6
    POSE = 6
    ACTION_SPACES = (
        BaseRobot.ACTION_SPACE_JOINT,
        BaseRobot.ACTION_SPACE_JOINT_DELTA,
        BaseRobot.ACTION_SPACE_POSE,
        BaseRobot.ACTION_SPACE_POSE_DELTA,
        BaseRobot.ACTION_SPACE_GRIPPER,
    )
    IMAGE_NAMES = ["cam_head", "cam_right_wrist"]
    INDEPENDENT_CAMERA_READS = True
    IMAGES = {name: (640, 480) for name in IMAGE_NAMES}
    DEPTH_CAMERAS: tuple[str, ...] = tuple(IMAGE_NAMES)
    WRIST_CAMERAS: dict[str, str] = {"cam_right_wrist": "right"}
    SHM_NAME = "single_piper_obs"
    CAMERA_KINDS = {name: "realsense" for name in IMAGE_NAMES}

    # 默认复位目标（config 未提供时使用）：6 关节 0 + 夹爪张开 1
    DEFAULT_INIT_JOINT = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    DEFAULT_INIT_GRIPPER = [1.0]
    # ---- 硬件接线键清单（**值必填、只在配置里给**：robot.ports）----
    PORT_ROLES = ("left_master", "right")
    PORT_KINDS = {role: "can" for role in PORT_ROLES}

    def __init__(self, robot_config: dict | None = None):
        robot_config = dict(robot_config or {})
        if "init_qpos" not in robot_config:
            robot_config.setdefault("init_joint", self.DEFAULT_INIT_JOINT)
            robot_config.setdefault("init_gripper", self.DEFAULT_INIT_GRIPPER)
        super().__init__(robot_config)
        self.ik_config = dict((self.robot_config.get("cartesian") or {}).get("ik") or {})
        unknown_ik_keys = sorted(set(self.ik_config) - IK_CONFIG_KEYS)
        if unknown_ik_keys:
            raise ValueError(
                f"{self.name}: robot.cartesian.ik has unknown keys {unknown_ik_keys}"
                f" (available: {sorted(IK_CONFIG_KEYS)})"
            )
        # 控制器：Leader 主臂（只读取，遥操作输入）+ Follower 从臂（执行）
        # 端口在 robot.ports 里**必填**；固件版本可经 robot_config 配置（*_firmware，缺省 v188）
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.camera_devices = self._required_devices("cameras", self.IMAGE_NAMES)
        self.leader_firmware = str(self.robot_config.get("leader_firmware", "v188"))
        self.follower_firmware = str(self.robot_config.get("follower_firmware", "v188"))
        # 在接触任一硬件前解析完整配置；错误 profile 不会留下半连接状态。
        self.mit_profiles_by_arm = resolve_mit_profiles(self.robot_config, self.ARM_NAMES)
        validate_gravity_config(self.robot_config.get("gravity"), self.ARM_NAMES)
        self.controllers: dict = {
            "left_master": PiperController("left_master"),
            "right_arm": PiperController("right"),
        }
        self.sensors: dict = {name: RealsenseSensor(name) for name in self.IMAGE_NAMES}
        self._pose_read_error: str | None = None

    def connect(self):
        """连接：Leader 主臂（role=leader）+ Follower 从臂（role=follower，执行）。

        重力前馈（``robot.gravity``）只装在**执行**臂上：主臂只读，不会被 ``set_joint`` 下发。
        """
        try:
            self.controllers["left_master"].connect(
                port=self.ports["left_master"], role="leader", firmware=self.leader_firmware
            )
            self.controllers["right_arm"].connect(
                port=self.ports["right"],
                role="follower",
                firmware=self.follower_firmware,
                gravity=self.robot_config.get("gravity"),
                mit_profile=self.mit_profiles_by_arm["right"],
            )
            debug_print(self.name, "Setup controllers done", "INFO")
            for name in self.IMAGE_NAMES:
                profile = self.camera_profiles.get(name, {})
                options = {
                    "device": self.camera_devices[name],
                    "pixel_format": RealsenseSensor.PIXEL_FORMAT_RAW if profile else RealsenseSensor.PIXEL_FORMAT_JPG,
                    "enable_depth": name in self.depth_stream_cameras,
                    "align_depth": name in self.depth_cameras,
                }
                if profile:
                    options.update(
                        color_size=(profile["width"], profile["height"]),
                        color_fps=profile["stream_fps"],
                    )
                self.sensors[name].connect(**options)
            debug_print(self.name, "Setup sensors done", "INFO")
            self.ready = True
        except BaseException:
            try:
                self.disconnect()
            except Exception as cleanup_error:  # noqa: BLE001 保留原始连接异常
                debug_print(self.name, f"Connect rollback failed: {cleanup_error}", "ERROR")
            raise

    def disconnect(self):
        """断开 Leader/Follower 控制器（幂等，重复调用安全）。"""

        self.ready = False
        self._disconnect_components(("controller", self.controllers), ("sensor", self.sensors))

    def get_observation_joint(self) -> np.ndarray:
        """从 Follower 读取精确 6 维关节反馈。"""
        return self._read_joints()

    def _pose_of_joints(self, joints: np.ndarray) -> np.ndarray:
        values = np.asarray(joints, dtype=np.float64).reshape(-1)
        if values.shape != (self.JOINT,) or not np.all(np.isfinite(values)):
            return np.full(self.POSE, np.nan)
        return self.pose_to_tcp(PiperController.joint_to_pose(values))

    def get_observation_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        try:
            values = self._read_joints() if joints is None else np.asarray(joints, dtype=np.float64).reshape(-1)
            pose = self._pose_of_joints(values)
            if not np.all(np.isfinite(pose)):
                raise ValueError("joint reading invalid")
        except Exception as exc:  # noqa: BLE001
            reason = str(exc) or exc.__class__.__name__
            if reason != self._pose_read_error:
                self._pose_read_error = reason
                debug_print(self.name, f"pose unavailable ({reason}); rejecting observation frame", "WARNING")
            return np.full(self.POSE, np.nan)
        self._pose_read_error = None
        return pose

    def get_target_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        target = self._target_joints() if joints is None else np.asarray(joints, dtype=np.float64)
        return self._pose_of_joints(target)

    def _prepare_target(
        self,
        values: np.ndarray,
        kind: str | None,
        *,
        scope: list[str] | None = None,
        seed: np.ndarray | None = None,
    ) -> np.ndarray:
        space = self.normalize_action_space(kind)
        values = np.asarray(values, dtype=np.float64).reshape(-1)
        if space == self.ACTION_SPACE_JOINT:
            if values.shape != (self.JOINT,):
                raise ValueError(f"{self.name}: joint action dim {values.shape[0]} != JOINT {self.JOINT}")
            return values
        start = self._target_joints() if seed is None else np.asarray(seed, dtype=np.float64).reshape(-1)
        target = self._absolute_pose_target(space, values, seed=start)
        flange = self.tcp_to_flange(target)
        result = PiperController.pose_to_joint(
            flange,
            start,
            fallback_seeds=(np.asarray(self.init_joint, dtype=np.float64),),
            **self.ik_config,
        )
        if not result.ok:
            raise CartesianActionError(f"{self.name}: right arm pose target rejected ({result.describe()})")
        return np.asarray(result.q, dtype=np.float64)

    def get_observation_images(self) -> list:
        """按头部、右腕顺序读取当前彩色帧。"""
        return [self.get_observation_frame(name)["color"] for name in self.IMAGE_NAMES]

    def get_observation_frames(self) -> list[dict]:
        """按头部、右腕顺序读取彩色/深度与源头时间。"""
        return [self.get_observation_frame(name) for name in self.IMAGE_NAMES]

    def get_observation_frame(self, name: str) -> dict:
        """读取一台 RealSense 的 raw RGB、可选对齐深度与源头时间。"""
        if name not in self.sensors:
            raise KeyError(f"unknown camera {name!r}")
        sensor = self.sensors[name]
        info = sensor.get_information()
        color = info.get("color") if info else None
        if color is None:
            raise RuntimeError(f"SinglePiperRobot.get_observation_frame: 相机 {name} 无帧")
        if getattr(sensor, "pixel_format", RealsenseSensor.PIXEL_FORMAT_JPG) != RealsenseSensor.PIXEL_FORMAT_JPG:
            decoded = color
        else:
            decoded = cv2.imdecode(color, cv2.IMREAD_COLOR)
            if decoded is None:
                raise RuntimeError(f"SinglePiperRobot.get_observation_frame: 相机 {name} JPEG 解码失败")
            decoded = decoded[:, :, ::-1]
        return {
            "color": decoded,
            "depth": info.get("depth") if name in getattr(self, "depth_cameras", ()) else None,
            KEY_TIMESTAMP_NS: info[KEY_TIMESTAMP_NS],
            KEY_TIMESTAMPS_NS: info.get(KEY_TIMESTAMPS_NS, {}),
            KEY_TIMESTAMP_METADATA: info.get(KEY_TIMESTAMP_METADATA, {}),
        }

    def _apply_action(self, action: np.ndarray):
        """把底层执行向量 ``[关节段(6) | 夹爪段(1)]`` 下发到 Follower 从臂（关节限速已在 step() 内完成）。

        传 copy，避免控制器实现持有或改写 self.action 的切片视图。
        """
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        expected = self.JOINT + self.GRIPPER
        if values.shape != (expected,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: hardware action must contain exactly {expected} finite values")
        follower = self.controllers["right_arm"]
        values[: self.JOINT] = follower.set_joint(values[: self.JOINT].copy())
        follower.set_gripper(float(values[self.JOINT]))
        action[:] = values

    def _get_teleop_target(self) -> np.ndarray | None:
        """读取 Leader 主臂关节；读取失败时返回 None。"""
        joint = self.controllers["left_master"].get_leader_joint_angles()
        if joint is None:
            return None
        return np.asarray(joint, dtype=np.float32)

    def _get_teleop_gripper(self) -> np.ndarray:
        """返回 SinglePiper 当前固定张开的 Leader 夹爪目标。"""
        return np.ones(self.GRIPPER, dtype=np.float32)
