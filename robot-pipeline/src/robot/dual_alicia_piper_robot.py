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
运动学动作由后续 Cartesian MR 接入。布局由类常量固定，当前复用 ``DualPiperAdapter`` 契约。

遥操作：``teleop_enabled`` 默认 False（adapter 通讯控制中暂时均处于 false）；
``_get_teleop_target()`` 返回 master 主手的逐臂 ``[joint..., gripper]`` 交错向量。
硬件 SDK（alicia_d_sdk / pyAgxArm / pyrealsense2 / v4l2）**仅在机器人端安装**。
"""

import cv2
import numpy as np
from utils.data_handler import debug_print  # noqa: E402

from robot.base_robot import BaseRobot
from robot.controller.alicia_teach_controller import AliciaTeachController  # noqa: E402
from robot.controller.piper_controller import PiperController  # noqa: E402
from robot.sensor.cv2_sensor import Cv2Sensor  # noqa: E402
from robot.sensor.realsense_sensor import RealsenseSensor  # noqa: E402
from robot.sensor.v4l2_sensor import V4l2Sensor  # noqa: E402


class DualAliciaPiperRobot(BaseRobot):
    NAME = "dual_alicia_piper"
    # 独立 Edge adapter 在下一层契约 MR 注册；本层暂沿用已存在的 dual_piper 类型，保证可独立部署。
    ADAPTER_TYPE = "dual_piper"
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
    IMAGE_NAMES = ["cam_head", "cam_left_wrist", "cam_right_wrist"]
    IMAGES = {name: (640, 480) for name in IMAGE_NAMES}
    SHM_NAME = "dual_piper_obs"
    # ---- 硬件接线键清单（**值必填、只在配置里给**：robot.ports / robot.cameras）----
    PORT_ROLES = ("left_master", "right_master", "left", "right")  # 控制器端口（主手 / 从臂）

    def __init__(self, robot_config: dict | None = None):
        super().__init__(robot_config)
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.camera_devices = self._required_devices("cameras", self.IMAGE_NAMES)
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

    def connect(self):
        """连接真实双臂 SDK：master 主手（遥操作输入）+ slave 从手（执行） + 相机。

        主手只作输入、不下发指令；slave 从手执行。端口 / 相机设备取自配置
        （``robot.ports`` / ``robot.cameras``，**必填**，构造时已校验）。硬件 SDK 仅在机器人
        端安装。
        """
        self.controllers["left_master"].connect(port=self.ports["left_master"])
        self.controllers["right_master"].connect(port=self.ports["right_master"])
        self.controllers["left_arm"].connect(port=self.ports["left"])
        self.controllers["right_arm"].connect(port=self.ports["right"])
        debug_print(self.name, "Setup controllers done", "INFO")
        self.sensors["cam_head"].connect(device=self.camera_devices["cam_head"], pixel_format="jpg")
        self.sensors["cam_left_wrist"].connect(device=self.camera_devices["cam_left_wrist"], pixel_format="jpg")
        self.sensors["cam_right_wrist"].connect(device=self.camera_devices["cam_right_wrist"], pixel_format="jpg")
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
        return np.concatenate(
            [
                left_joint,
                [left_gripper],
                right_joint,
                [right_gripper],
            ]
        ).astype(np.float32)
