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

"""SinglePiperRobot —— 单臂双 Piper 遥操作机器人（Leader 主臂 + Follower 从臂）。

由**两个 Piper 机械臂**组成：一个为 Leader（主臂，只读取，经 ``set_leader_mode()`` 进入
主臂模式，用 ``get_leader_joint_angles()`` 读关节），一个为 Follower（从臂，执行动作）。
**无相机**（obs 只有 qpos，无 images）。

- 动作维度：Follower 单臂 6 关节（``JOINT=6``，joint 空间）+ 1 夹爪（``GRIPPER=1``，gripper 空间）——
  夹爪不拼在关节向量里。
- 遥操作：``_get_teleop_target()`` / ``_get_teleop_gripper()`` 分别返回 Leader 主臂的关节与
  夹爪段；当前 Leader 夹爪输入固定为张开值 1。
- 硬件 SDK（pyAgxArm）**仅在机器人端安装**；obs/action 形态由类常量固定（无 profile）。
"""

import numpy as np
from utils.data_handler import debug_print  # noqa: E402

from robot.base_robot import BaseRobot
from robot.controller.piper_controller import PiperController  # noqa: E402
from robot.controller.piper_mit_profiles import resolve_mit_profiles  # noqa: E402
from robot.dynamics.gravity import validate_gravity_config


class SinglePiperRobot(BaseRobot):
    NAME = "single_piper"
    ADAPTER_TYPE = "single_piper"
    ROBOT_MODEL_ID = "single-piper"
    ROBOT_MODEL_VERSION = "0.0.0"
    CAPABILITIES = {
        "capture": True,
        "execute": True,
        "streaming": False,
    }

    JOINT = 6  # Follower 单臂：6 关节角（joint 空间）
    GRIPPER = 1  # Follower 单臂：1 夹爪（gripper 空间）
    ARM_NAMES = ("follower",)
    ARM_CONTROLLERS = {"follower": "follower"}
    JOINTS_PER_ARM = 6
    IMAGE_NAMES: list[str] = []  # 无相机
    IMAGES: dict[str, tuple[int, int]] = {}
    SHM_NAME = "single_piper_obs"

    # 默认复位目标（config 未提供时使用）：6 关节 0 + 夹爪张开 1
    DEFAULT_INIT_JOINT = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    DEFAULT_INIT_GRIPPER = [1.0]
    # ---- 硬件接线键清单（**值必填、只在配置里给**：robot.ports）----
    PORT_ROLES = ("leader", "follower")  # 主 / 从臂 CAN 接口名
    PORT_KINDS = {role: "can" for role in PORT_ROLES}

    def __init__(self, robot_config: dict | None = None):
        robot_config = dict(robot_config or {})
        if "init_qpos" not in robot_config:
            robot_config.setdefault("init_joint", self.DEFAULT_INIT_JOINT)
            robot_config.setdefault("init_gripper", self.DEFAULT_INIT_GRIPPER)
        super().__init__(robot_config)
        # 控制器：Leader 主臂（只读取，遥操作输入）+ Follower 从臂（执行）
        # 端口在 robot.ports 里**必填**；固件版本可经 robot_config 配置（*_firmware，缺省 v188）
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.leader_firmware = str(self.robot_config.get("leader_firmware", "v188"))
        self.follower_firmware = str(self.robot_config.get("follower_firmware", "v188"))
        # 在接触任一硬件前解析完整配置；错误 profile 不会留下半连接状态。
        self.mit_profiles_by_arm = resolve_mit_profiles(self.robot_config, ("follower",))
        validate_gravity_config(self.robot_config.get("gravity"), self.ARM_NAMES)
        self.controllers: dict = {
            "leader": PiperController("leader"),  # Leader 主臂，只读取
            "follower": PiperController("follower"),  # Follower 从臂，执行
        }

    def connect(self):
        """连接：Leader 主臂（role=leader）+ Follower 从臂（role=follower，执行）。

        重力前馈（``robot.gravity``）只装在**执行**臂上：主臂只读，不会被 ``set_joint`` 下发。
        """
        try:
            self.controllers["leader"].connect(port=self.ports["leader"], role="leader", firmware=self.leader_firmware)
            self.controllers["follower"].connect(
                port=self.ports["follower"],
                role="follower",
                firmware=self.follower_firmware,
                gravity=self.robot_config.get("gravity"),
                mit_profile=self.mit_profiles_by_arm["follower"],
            )
            debug_print(self.name, "Setup controllers done", "INFO")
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
        self._disconnect_components(("controller", self.controllers))

    def get_observation_joint(self) -> np.ndarray:
        """从 Follower 读取精确 6 维关节反馈。"""
        return self._read_joints()

    def get_observation_images(self) -> list:
        """无相机（IMAGE_NAMES 为空），返回空列表。"""
        return []

    def _apply_action(self, action: np.ndarray):
        """把底层执行向量 ``[关节段(6) | 夹爪段(1)]`` 下发到 Follower 从臂（关节限速已在 step() 内完成）。

        传 copy，避免控制器实现持有或改写 self.action 的切片视图。
        """
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        expected = self.JOINT + self.GRIPPER
        if values.shape != (expected,) or not np.all(np.isfinite(values)):
            raise ValueError(f"{self.name}: hardware action must contain exactly {expected} finite values")
        follower = self.controllers["follower"]
        values[: self.JOINT] = follower.set_joint(values[: self.JOINT].copy())
        follower.set_gripper(float(values[self.JOINT]))
        action[:] = values

    def _get_teleop_target(self) -> np.ndarray | None:
        """读取 Leader 主臂关节；读取失败时返回 None。"""
        joint = self.controllers["leader"].get_leader_joint_angles()
        if joint is None:
            return None
        return np.asarray(joint, dtype=np.float32)

    def _get_teleop_gripper(self) -> np.ndarray:
        """返回 SinglePiper 当前固定张开的 Leader 夹爪目标。"""
        return np.ones(self.GRIPPER, dtype=np.float32)
