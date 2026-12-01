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

"""DualAliciaPiperRobot —— Alicia 主手 + Piper 从手 + 3 相机的真实双臂机器人。

**机器人类只做两件事**：装配硬件（``connect`` / ``disconnect``）与**取数 / 转发关节和夹爪目标**。
当前发布同拍 FK 位姿观测，但不声明 ``pose`` / ``pose_delta`` 动作空间。Edge 侧由
``DualAliciaPiperAdapter`` 承接（仅 ``joint`` / ``gripper``），SHM 观测布局与 dual_piper 相同。

遥操作：``teleop_enabled`` 默认 False（adapter 通讯控制中暂时均处于 false）；
``_get_teleop_target()`` / ``_get_teleop_gripper()`` 分别返回 master 主手的关节与夹爪段。
硬件 SDK（alicia_d_sdk / pyAgxArm / pyrealsense2 / v4l2）**仅在机器人端安装**。
"""

import time

import cv2
import numpy as np
from utils.data_handler import debug_print  # noqa: E402
from utils.observation_time import KEY_TIMESTAMP_METADATA, KEY_TIMESTAMP_NS, KEY_TIMESTAMPS_NS

from robot.base_robot import BaseRobot, CameraReadError
from robot.controller.alicia_teach_controller import AliciaTeachController  # noqa: E402
from robot.controller.piper_controller import PiperController  # noqa: E402
from robot.controller.piper_mit_profiles import resolve_mit_profiles  # noqa: E402
from robot.dynamics.gravity import validate_gravity_config
from robot.sensor.cv2_sensor import Cv2Sensor  # noqa: E402
from robot.sensor.realsense_sensor import RealsenseSensor  # noqa: E402
from robot.sensor.v4l2_sensor import V4l2Sensor  # noqa: E402


class DualAliciaPiperRobot(BaseRobot):
    NAME = "dual_alicia_piper"
    # Alicia 主手 + Piper 从臂当前只实现关节 / 夹爪控制，不复用带笛卡尔能力的 dual_piper adapter。
    ADAPTER_TYPE = "dual_alicia_piper"
    ROBOT_MODEL_ID = "dual-piper"
    ROBOT_MODEL_VERSION = "0.0.0"
    CAPABILITIES = {
        "capture": True,
        "execute": True,
        "streaming": True,
    }

    JOINT = 12  # slave 从臂：每臂 6 关节（joint 空间）
    GRIPPER = 2  # slave 从臂：每臂 1 夹爪（gripper 空间）
    ARM_NAMES = ("left", "right")
    ARM_CONTROLLERS = {"left": "left_arm", "right": "right_arm"}
    JOINTS_PER_ARM = 6
    POSE_DIM_PER_ARM = 6
    POSE = 12  # 两个 slave 从臂的实测末端位姿（每臂 xyz + rpy）
    IMAGE_NAMES = ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    INDEPENDENT_CAMERA_READS = True
    IMAGES = {name: (640, 480) for name in IMAGE_NAMES}
    DEPTH_CAMERAS: tuple[str, ...] = ("cam_head",)
    SHM_NAME = "dual_piper_obs"
    # ---- 硬件接线键清单（**值必填、只在配置里给**：robot.ports / robot.cameras）----
    PORT_ROLES = ("left_master", "right_master", "left", "right")  # 控制器端口（主手 / 从臂）
    PORT_KINDS = {"left_master": "serial", "right_master": "serial", "left": "can", "right": "can"}
    CAMERA_KINDS = {"cam_head": "realsense", "cam_left_wrist": "v4l2", "cam_right_wrist": "v4l2"}

    def __init__(self, robot_config: dict | None = None):
        super().__init__(robot_config)
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.camera_devices = self._required_devices("cameras", self.IMAGE_NAMES)
        # 在 master/slave 建连前解析两臂档案，避免配置错误造成部分硬件已连接。
        self.mit_profiles_by_arm = resolve_mit_profiles(self.robot_config, self.ARM_NAMES)
        validate_gravity_config(self.robot_config.get("gravity"), self.ARM_NAMES)
        # ---- 控制器 / 传感器接入位（硬件 SDK 仅在机器人端；接入时实例化）----
        # 参照原 src/robot/alicia_piper_teleop_robot.py：
        #   left/right_master = AliciaTeachController（主手，遥操作输入）
        #   left/right_arm    = PiperController（从手，执行）
        #   cam_head = RealsenseSensor；cam_left/right_wrist = Cv2Sensor
        self.controllers: dict = {
            "left_arm": PiperController("left"),  # slave 从手
            "right_arm": PiperController("right"),  # slave 从手
            "left_master": AliciaTeachController("left_master"),  # master 主手
            "right_master": AliciaTeachController("right_master"),  # master 主手
        }
        self.sensors: dict = {
            "cam_head": RealsenseSensor("cam_head"),
            "cam_left_wrist": Cv2Sensor("cam_left_wrist"),
            "cam_right_wrist": Cv2Sensor("cam_right_wrist"),
        }
        self._pose_read_error: str | None = None  # 位姿不可用原因（同原因只告警一条，不刷屏）

    def connect(self):
        """连接真实双臂 SDK：master 主手（遥操作输入）+ slave 从手（执行） + 相机。

        主手只作输入、不下发指令；slave 从手执行。端口 / 相机设备取自配置
        （``robot.ports`` / ``robot.cameras``，**必填**，构造时已校验）。硬件 SDK 仅在机器人
        端安装。
        """
        try:
            self.controllers["left_master"].connect(port=self.ports["left_master"])
            self.controllers["right_master"].connect(port=self.ports["right_master"])
            # 重力前馈只装在**执行**臂（Piper 从手）：Alicia 主手只读，不会被 set_joint 下发
            gravity = self.robot_config.get("gravity")
            for arm in self.ARM_NAMES:
                self._controller_for_arm(arm).connect(
                    port=self.ports[arm],
                    gravity=gravity,
                    mit_profile=self.mit_profiles_by_arm[arm],
                )
            debug_print(self.name, "Setup controllers done", "INFO")
            for name in self.IMAGE_NAMES:
                profile = self.camera_profiles.get(name, {})
                if name == "cam_head":
                    options = {
                        "device": self.camera_devices[name],
                        "pixel_format": (
                            RealsenseSensor.PIXEL_FORMAT_RAW if profile else RealsenseSensor.PIXEL_FORMAT_JPG
                        ),
                        "enable_depth": name in self.depth_stream_cameras,
                        "align_depth": name in self.depth_cameras,
                    }
                    if profile:
                        options.update(
                            color_size=(profile["width"], profile["height"]),
                            color_fps=profile["stream_fps"],
                        )
                else:
                    options = {
                        "device": self.camera_devices[name],
                        "pixel_format": Cv2Sensor.PIXEL_FORMAT_RAW if profile else Cv2Sensor.PIXEL_FORMAT_JPG,
                    }
                    if profile:
                        options.update(
                            width=profile["width"],
                            height=profile["height"],
                            fps=profile["stream_fps"],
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
        """断开 master/slave 控制器与相机（幂等，重复调用安全）。"""

        self.ready = False
        self._disconnect_components(("controller", self.controllers), ("sensor", self.sensors))

    def get_observation_joint(self) -> np.ndarray:
        """当前帧**关节角**（扁平 ``JOINT`` 维 = 每臂 6）——从 slave 从臂控制器取。

        ``sample_state()`` 再把它与 ``get_observation_gripper()`` 交错成状态向量
        （``observations/qpos``：每臂「值 + 夹爪」）。
        """
        return self._read_joints()

    def get_observation_images(self) -> list:
        """读取当前帧原始观测的 images——从相机传感器直接取 color。

        顺序对齐 IMAGE_NAMES（cam_head / cam_left_wrist / cam_right_wrist）；任一无帧时报错。
        相机按 sensor.pixel_format 区分：jpg → color 为 JPEG bytes（此处 imdecode）；
        raw → color 已解码为 RGB ndarray（直接使用）。
        """
        return [frame["color"] for frame in self.get_observation_frames()]

    def get_observation_frames(self) -> list[dict]:
        """读取全部相机彩色帧，并在头部 RealSense 开启时携带同拍深度。"""
        frames = []
        for name in self.IMAGE_NAMES:
            try:
                frames.append(self.get_observation_frame(name))
            except CameraReadError:
                raise
            except Exception as exc:  # noqa: BLE001 compatibility diagnostics require camera identity
                raise CameraReadError(name, exc) from exc
        return frames

    def get_observation_frame(self, name: str) -> dict:
        """读取一台相机的 raw RGB、可选对齐深度与源头时间。"""
        if name not in self.sensors:
            raise KeyError(f"unknown camera {name!r}")
        capture_start_ns = time.time_ns()
        sensor = self.sensors[name]
        info = sensor.get_information()
        color = info.get("color") if info else None
        if color is None:
            raise RuntimeError(f"DualAliciaPiperRobot.get_observation_frame: 相机 {name} 无帧")
        if getattr(sensor, "pixel_format", V4l2Sensor.PIXEL_FORMAT_JPG) != V4l2Sensor.PIXEL_FORMAT_JPG:
            decoded = color
        else:
            decoded = cv2.imdecode(color, cv2.IMREAD_COLOR)
            if decoded is None:
                raise RuntimeError(f"DualAliciaPiperRobot.get_observation_frame: 相机 {name} JPEG 解码失败")
            decoded = decoded[:, :, ::-1]
        metadata = info.get(KEY_TIMESTAMP_METADATA) or {"color": {"source": "host_capture_start"}}
        return {
            "color": decoded,
            "depth": info.get("depth") if name in getattr(self, "depth_cameras", ()) else None,
            KEY_TIMESTAMP_NS: info.get(KEY_TIMESTAMP_NS, capture_start_ns),
            KEY_TIMESTAMPS_NS: info.get(KEY_TIMESTAMPS_NS, {}),
            KEY_TIMESTAMP_METADATA: metadata,
        }

    def _apply_action(self, action: np.ndarray):
        """把底层执行向量 ``[关节段 | 夹爪段]`` 拆分到 slave 从臂下发（关节限速已在 step() 内完成）。

        传 copy，避免控制器实现持有或改写 self.action 的切片视图。
        """
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        expected = self.JOINT + self.GRIPPER
        if values.shape != (expected,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: hardware action must contain exactly {expected} finite values")
        for index, arm in enumerate(self.ARM_NAMES):
            start = index * self.JOINTS_PER_ARM
            joint_slice = slice(start, start + self.JOINTS_PER_ARM)
            controller = self._controller_for_arm(arm)
            values[joint_slice] = controller.set_joint(values[joint_slice].copy())
            controller.set_gripper(float(values[self.JOINT + index]))
        action[:] = values

    def _get_teleop_target(self) -> np.ndarray | None:
        """读取左右 master 主手关节；任一读数缺失时返回 None。"""
        segments = self._read_teleop_joint_segments(("left_master", "right_master"), self.JOINTS_PER_ARM)
        if segments is None:
            return None
        left_joint, right_joint = segments
        return np.concatenate([left_joint, right_joint]).astype(np.float32)

    def get_observation_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        """两个 slave 从臂的末端位姿，由同拍关节角通过 Piper 静态 FK 得到。

        关节读数缺失 / 非法时返回 NaN 向量，由基类拒绝本帧；同一原因只告警一次。
        """
        try:
            joints = self._read_joints() if joints is None else np.asarray(joints, dtype=np.float64).reshape(-1)
            if joints.shape != (self.JOINT,) or not np.all(np.isfinite(joints)):
                raise ValueError(f"joint reading invalid (dim={joints.shape[0]})")
        except Exception as exc:  # noqa: BLE001 读数不可用：本拍不出位姿，下一拍重试
            reason = str(exc) or exc.__class__.__name__
            if reason != self._pose_read_error:
                self._pose_read_error = reason
                debug_print(self.name, f"pose unavailable ({reason}); rejecting observation frame", "WARNING")
            return np.full(self.POSE, np.nan)
        self._pose_read_error = None
        arms = joints.reshape(len(self.ARM_NAMES), self.JOINTS_PER_ARM)
        return self.pose_to_tcp(np.concatenate([PiperController.joint_to_pose(arm) for arm in arms]))

    def _get_teleop_gripper(self) -> np.ndarray | None:
        """读取左右 master 主手夹爪；任一读数缺失时返回 None。"""
        values = self._read_teleop_grippers(("left_master", "right_master"))
        return None if values is None else values.astype(np.float32)
