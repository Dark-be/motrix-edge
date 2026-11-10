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

"""DualPiperRobot —— 真实双臂 Piper 机器人（master 主手 + slave 从手 + 3 相机）。

**机器人类只做两件事**：装配硬件（``connect`` / ``disconnect``）与**取数 / 转发关节和夹爪目标**。
运动学动作由后续 Cartesian MR 接入。

- 布局（``JOINT`` / ``POSE`` / ``GRIPPER`` / 相机 / 共享内存名）由类常量固定，与
  ``DualPiperAdapter`` 协定一致；
- 遥操作：``teleop_enabled`` 默认 False（adapter 通讯控制中暂时均处于 false）；
  ``_get_teleop_target()`` 返回 master 主手的逐臂 ``[joint..., gripper]`` 交错向量；
硬件 SDK（pyAgxArm / pyrealsense2 / v4l2）**仅在机器人端安装**。
"""

import cv2
import numpy as np
from utils.data_handler import debug_print  # noqa: E402

from robot.base_robot import BaseRobot
from robot.controller.piper_controller import PiperController  # noqa: E402
from robot.sensor.realsense_sensor import RealsenseSensor  # noqa: E402
from robot.sensor.v4l2_sensor import V4l2Sensor  # noqa: E402


class DualPiperRobot(BaseRobot):
    NAME = "dual_piper"
    ADAPTER_TYPE = "dual_piper"
    ROBOT_MODEL_ID = "dual-piper"
    ROBOT_MODEL_VERSION = "0.0.0"
    CAPABILITIES = {
        "capture": True,
        "execute": True,
        "streaming": True,
    }

    JOINT = 12  # joint 空间：每臂 6 关节角 × 2 臂（夹爪已独立为 gripper 空间）
    GRIPPER = 2  # gripper 空间：每臂 1 夹爪 × 2 臂
    GRIPPER_DEADZONE = 0.2  # piper 抓取死区：小于 0.2 视为闭合（0）
    IMAGE_NAMES = ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    IMAGES = {name: (640, 480) for name in IMAGE_NAMES}
    SHM_NAME = "dual_piper_obs"
    # ---- 硬件接线键清单（**值必填、只在配置里给**：robot.ports / robot.cameras）----
    PORT_ROLES = ("left_master", "right_master", "left", "right")  # 控制器端口（主手 / 从臂）

    # ---- 臂接线：左/右臂各一个 PiperController（执行）----
    # 本类只负责关节 / 夹爪取数与下发；位姿动作由后续 Cartesian MR 接入。
    ARM_NAMES = ("left", "right")
    ARM_CONTROLLERS = {"left": "left_arm", "right": "right_arm"}
    JOINTS_PER_ARM = 6  # 每臂关节数（joint 空间每臂维度）

    def __init__(self, robot_config: dict | None = None):
        super().__init__(robot_config)
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.camera_devices = self._required_devices("cameras", self.IMAGE_NAMES)  # 三路均为 RealSense
        # ---- 控制器 / 传感器接入位（硬件 SDK 仅在机器人端；接入时实例化）----
        # 参照原 src/robot/alicia_piper_teleop_robot.py：
        #   left/right_master = PiperController（主手，遥操作输入）
        #   left/right_arm    = PiperController（从手，执行）
        #   三相机均为 RealsenseSensor（按序列号区分，序列号在配置 robot.cameras 里）
        self.controllers: dict = {
            "left_arm": PiperController("left"),
            "right_arm": PiperController("right"),
            "left_master": PiperController("left_master"),
            "right_master": PiperController("right_master"),
        }
        self.sensors: dict = {name: RealsenseSensor(name) for name in self.IMAGE_NAMES}

    # ---- 取数：关节反馈（末端位姿由后续 Cartesian MR 接入）-----------------------------
    def get_observation_joint(self) -> np.ndarray:
        """当前帧**关节角**（扁平 ``JOINT`` 维 = 每臂 6）——逐臂 ``get_joint``，顺序对齐 ``ARM_NAMES``。

        ``sample_state()`` 再把它与 ``get_observation_gripper()`` 交错成状态向量
        （``observations/qpos``：每臂「值 + 夹爪」）——数采 / VLA 拿到的就是它。任一臂读不到
        （``None``）→ ``RuntimeError``（本拍没有可信观测，不拿半个观测充数）。
        """
        return self._read_joints()

    # ---- 下发：关节段（限速跟踪）/ 夹爪段（直接跟随）----------------------------------
    def _apply_action(self, action: np.ndarray):
        """把底层执行向量 ``[关节段 | 夹爪段]`` 逐臂下发（控制线程每拍；关节段限速已在 ``step()`` 完成）。

        夹爪小于 ``GRIPPER_DEADZONE`` 时按 0 处理（piper 抓取死区）。
        """
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        expected = self.JOINT + self.GRIPPER
        if values.shape != (expected,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: hardware action must contain exactly {expected} finite values")
        for index, arm in enumerate(self.ARM_NAMES):
            start = index * self.JOINTS_PER_ARM
            joint_slice = slice(start, start + self.JOINTS_PER_ARM)
            grip = float(values[self.JOINT + index])
            if grip < self.GRIPPER_DEADZONE:
                grip = 0.0
            controller = self._controller_for_arm(arm)
            # 控制器返回软限位后的真实下发值；与夹爪死区结果一起写回本拍候选 action。
            values[joint_slice] = controller.set_joint(values[joint_slice].copy())
            values[self.JOINT + index] = grip
            controller.set_gripper(grip)
        action[:] = values

    def connect(self):
        """连接真实双臂 SDK：master 主手（遥操作输入）+ slave 从手（执行） + 3 路 RealSense。

        主手只作输入、不下发指令；slave 从手执行。端口 / 相机序列号取自配置
        （``robot.ports`` / ``robot.cameras``，**必填**，构造时已校验）——三路均为 RealSense，
        必须逐台按**序列号**指定。硬件 SDK 仅在机器人端安装。
        """
        self.controllers["left_master"].connect(port=self.ports["left_master"], role="leader")
        self.controllers["right_master"].connect(port=self.ports["right_master"], role="leader")
        self.controllers["left_arm"].connect(port=self.ports["left"])
        self.controllers["right_arm"].connect(port=self.ports["right"])
        debug_print(self.name, "Setup controllers done", "INFO")
        for name in self.IMAGE_NAMES:
            self.sensors[name].connect(device=self.camera_devices[name], pixel_format="jpg")
        debug_print(self.name, "Setup sensors done", "INFO")
        self.ready = True

    def disconnect(self):
        """断开 master/slave 控制器与相机（幂等，重复调用安全）。"""

        self.ready = False
        for name, ctrl in self.controllers.items():
            ctrl.disconnect()
            debug_print(self.name, f"Disconnect controller {name} done", "INFO")
        for name, sensor in self.sensors.items():
            sensor.disconnect()
            debug_print(self.name, f"Disconnect sensor {name} done", "INFO")

    def get_observation_images(self) -> list:
        """读取当前帧原始观测的 images——从相机传感器直接取 color。

        顺序对齐 IMAGE_NAMES（cam_head / cam_left_wrist / cam_right_wrist）；任一无帧时报错。
        相机按 sensor.pixel_format 区分：jpg → color 为 JPEG bytes（此处 imdecode）；
        raw → color 已解码为 RGB ndarray（直接使用）。
        """
        images = []
        for name in self.IMAGE_NAMES:
            sensor = self.sensors[name]
            info = sensor.get_information()
            color = info.get("color") if info else None
            if color is None:
                raise RuntimeError(f"DualPiperRobot.get_observation_images: 相机 {name} 无帧")
            if getattr(sensor, "pixel_format", V4l2Sensor.PIXEL_FORMAT_JPG) != V4l2Sensor.PIXEL_FORMAT_JPG:
                images.append(color)  # raw（V4l2/Realsense）：已解码为 RGB（HxWx3）
                continue
            decoded = cv2.imdecode(color, cv2.IMREAD_COLOR)
            if decoded is None:
                debug_print(self.name, f"相机 {name} JPEG 解码失败，返回空帧", "WARNING")
                decoded = np.zeros((self.IMAGES[name][1], self.IMAGES[name][0], 3), dtype=np.uint8)
            images.append(decoded[:, :, ::-1])  # BGR → RGB
        return images

    def _get_teleop_target(self) -> np.ndarray | None:
        """遥操作接入位：master 主手 → slave 从手（左→左、右→右）。

        从 master 主手读取并返回公开动作维度的逐臂交错 np.ndarray；主手读取失败/未连接时
        返回 None（step() 保持原 target_action 不刷新）。
        """
        left_joint = self.controllers["left_master"].get_joint()
        left_gripper = self.controllers["left_master"].get_gripper()
        right_joint = self.controllers["right_master"].get_joint()
        right_gripper = self.controllers["right_master"].get_gripper()
        if left_joint is None or left_gripper is None or right_joint is None or right_gripper is None:
            return None
        try:
            left_joint = np.asarray(left_joint, dtype=np.float64)
            right_joint = np.asarray(right_joint, dtype=np.float64)
            left_gripper = float(left_gripper)
            right_gripper = float(right_gripper)
        except (TypeError, ValueError, OverflowError):
            return None
        expected_shape = (self.JOINTS_PER_ARM,)
        if (
            left_joint.shape != expected_shape
            or right_joint.shape != expected_shape
            or not np.all(np.isfinite(left_joint))
            or not np.all(np.isfinite(right_joint))
            or not np.isfinite(left_gripper)
            or not np.isfinite(right_gripper)
        ):
            return None
        left_joint = left_joint.copy()
        right_joint = right_joint.copy()
        left_joint[1] += 0.1
        right_joint[1] += 0.1
        return np.concatenate(
            [
                left_joint,
                [left_gripper],
                right_joint,
                [right_gripper],
            ]
        ).astype(np.float32)
