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

**机器人类只做两件事**：装配硬件（``connect`` / ``disconnect``）与**取数 / 转发目标**——位姿目标或
关节角度目标都由本层逐臂交给 ``PiperController``；运动学（FK / 姿态求解 / 限位）全在控制器里，
机器人层不碰解算细节（见 ``wiki/design/robot_pipeline_action_spaces.md``）。

- 布局（``JOINT`` / ``POSE`` / ``GRIPPER`` / 相机 / 共享内存名）由类常量固定，与
  ``DualPiperAdapter`` 协定一致；
- 遥操作：``teleop_enabled`` 默认 False（adapter 通讯控制中暂时均处于 false）；接入位见
  ``_get_teleop_target()`` / ``_get_teleop_gripper()``（master 主手 → slave 从手）；
- 位姿动作：``layout="pose"``（每臂 ``xyz + rpy``，长度 12）由本层解算成关节目标
  （``PiperController.pose_to_joint``，静态纯函数），仍走 MIT 关节通路（**不经 ``move_p``**）；
  位姿观测由同一模型的静态正解给出（与解算同源）；
- 配置 ``robot.cartesian.ik``（求解参数）在这里解析后直接用于解算（限位无需配置：解算与下发
  共用 ``PIPER_JOINT_LIMITS``）。

硬件 SDK（pyAgxArm / pyrealsense2 / v4l2）**仅在机器人端安装**。
"""

import cv2
import numpy as np
from utils.data_handler import debug_print  # noqa: E402
from utils.observation_time import KEY_TIMESTAMP_METADATA, KEY_TIMESTAMP_NS, KEY_TIMESTAMPS_NS

from robot.base_robot import BaseRobot, CameraReadError, CartesianActionError
from robot.controller.piper_controller import PiperController  # noqa: E402
from robot.controller.piper_mit_profiles import resolve_mit_profiles  # noqa: E402
from robot.dynamics.gravity import validate_gravity_config
from robot.kinematics import IK_CONFIG_KEYS
from robot.kinematics.grasp_pose import select_grasp_pose
from robot.kinematics.piper import PIPER_JOINT_LIMITS
from robot.sensor.realsense_sensor import RealsenseSensor  # noqa: E402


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
    INDEPENDENT_CAMERA_READS = True
    IMAGES = {name: (640, 480) for name in IMAGE_NAMES}
    DEPTH_CAMERAS: tuple[str, ...] = tuple(IMAGE_NAMES)
    WRIST_CAMERAS: dict[str, str] = {"cam_left_wrist": "left", "cam_right_wrist": "right"}
    SHM_NAME = "dual_piper_obs"
    # ---- 硬件接线键清单（**值必填、只在配置里给**：robot.ports / robot.cameras）----
    PORT_ROLES = ("left_master", "right_master", "left", "right")  # 控制器端口（主手 / 从臂）
    PORT_KINDS = {role: "can" for role in PORT_ROLES}
    CAMERA_KINDS = {name: "realsense" for name in IMAGE_NAMES}

    # ---- 臂接线：左/右臂各一个 PiperController（执行）----
    # 本类只管两件事：**取数**（get_observation_joint / get_observation_gripper）与**下发**；位姿目标在这里
    # 解算成关节角（:meth:`PiperController.pose_to_joint`，静态）后与 ``joint`` 目标走同一条控制通路。
    ARM_NAMES = ("left", "right")
    ARM_CONTROLLERS = {"left": "left_arm", "right": "right_arm"}
    JOINTS_PER_ARM = 6  # 每臂关节数（joint 空间每臂维度）
    POSE_DIM_PER_ARM = 6  # 每臂位姿维数（xyz + rpy）
    # 每臂 6 维 ``xyz + rpy``（米 / 弧度，法兰坐标系），双臂共 12——由控制器的静态正解算出后写进
    # ``observations/pose``（与关节角同一拍，机器人始终提供位姿）。
    POSE = 12

    # 动作空间：关节（每臂 6 关节角）/ 位姿（每臂 xyz + rpy，绝对）/ 位姿增量 /
    # 夹爪（每臂 1）——位姿（增量）由控制器的静态求解器解算
    ACTION_SPACES = (
        BaseRobot.ACTION_SPACE_JOINT,
        BaseRobot.ACTION_SPACE_JOINT_DELTA,
        BaseRobot.ACTION_SPACE_POSE,
        BaseRobot.ACTION_SPACE_POSE_DELTA,
        BaseRobot.ACTION_SPACE_GRIPPER,
    )

    def __init__(self, robot_config: dict | None = None):
        super().__init__(robot_config)
        self.arm_control_mode = self.robot_config.get("arm_control_mode", "mit")
        if not isinstance(self.arm_control_mode, str) or self.arm_control_mode not in ("mit", "joint"):
            raise ValueError("robot.arm_control_mode must be mit or joint")
        # 位姿动作的求解参数（``robot.cartesian.ik``，可选）：解算在本层做，参数就放在本层
        self.ik_config = dict((self.robot_config.get("cartesian") or {}).get("ik") or {})
        unknown_ik_keys = sorted(set(self.ik_config) - IK_CONFIG_KEYS)
        if unknown_ik_keys:
            raise ValueError(
                f"{self.name}: robot.cartesian.ik has unknown keys {unknown_ik_keys}"
                f" (available: {sorted(IK_CONFIG_KEYS)})"
            )
        self.ports = self._required_devices("ports", self.PORT_ROLES)
        self.camera_devices = self._required_devices("cameras", self.IMAGE_NAMES)  # 三路均为 RealSense
        # 在 master/slave 建连前解析两臂档案，避免配置错误造成部分硬件已连接。
        self.mit_profiles_by_arm = resolve_mit_profiles(self.robot_config, self.ARM_NAMES)
        validate_gravity_config(self.robot_config.get("gravity"), self.ARM_NAMES)
        # ---- 控制器 / 传感器接入位（硬件 SDK 仅在机器人端；接入时实例化）----
        # 参照原 src/robot/alicia_piper_teleop_robot.py：
        #   left/right_master = PiperController（主手，遥操作输入）
        #   left/right_arm    = PiperController（从手，执行）
        #   三相机均为 RealsenseSensor（按序列号区分，序列号在配置 robot.cameras 里）
        self.controllers: dict = {
            "left_arm": PiperController("left"),
            "right_arm": PiperController("right"),
            **self._create_masters(),
        }
        self.sensors: dict = {name: RealsenseSensor(name) for name in self.IMAGE_NAMES}
        self._pose_read_error: str | None = None  # 位姿不可用原因（同原因只告警一条，不刷屏）

    # ---- 取数：关节 qpos / 末端位姿（同一拍关节角正解）----------------------------------
    def get_observation_joint(self) -> np.ndarray:
        """当前帧**关节角**（扁平 ``JOINT`` 维 = 每臂 6）——逐臂 ``get_joint``，顺序对齐 ``ARM_NAMES``。

        ``sample_state()`` 再把它与 ``get_observation_gripper()`` 交错成状态向量
        （``observations/qpos``：每臂「值 + 夹爪」）——数采 / VLA 拿到的就是它。任一臂读不到
        （``None``）→ ``RuntimeError``（本拍没有可信观测，不拿半个观测充数）。
        """
        return self._read_joints()

    def get_observation_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        """末端位姿（扁平 ``POSE`` 维：各臂 ``xyz + rpy``）——由**同一拍关节角**正解。

        与位姿目标的解算共用同一 MotrixSim 模型，所以「读到的」与「下发的」同系可直接比对。
        关节读数缺失 / 非法 → **NaN 向量**（而非 ``None``）：基类会拒绝该帧，避免发布坏位姿或
        留用上一帧旧值；同一原因只告警一条（30Hz 不刷屏）。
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
        self._pose_read_error = None  # 恢复正常：下次失败重新告警一条
        return self._pose_of_joints(joints)

    def _pose_of_joints(self, joints: np.ndarray) -> np.ndarray:
        """逐臂静态正解 → 扁平位姿（``POSE`` 维）；关节值非法 → NaN 向量（基类拒绝该帧）。

        实测位姿（``get_observation_pose(joints)``）与目标位姿（``get_target_pose()``）共用这一个
        换算层，保证「读到的」与「下发的目标」严格同系（同一 ``PiperKinematics`` 模型）。
        """
        values = np.asarray(joints, dtype=np.float64).reshape(-1)
        if values.shape != (self.JOINT,) or not np.all(np.isfinite(values)):
            return np.full(self.POSE, np.nan)
        arms = values.reshape(len(self.ARM_NAMES), self.JOINTS_PER_ARM)
        return self.pose_to_tcp(np.concatenate([PiperController.joint_to_pose(arm) for arm in arms]))

    def get_target_pose(self, joints: np.ndarray | None = None) -> np.ndarray | None:
        """**目标位姿** = ``FK(关节段目标)``（每臂 ``xyz + rpy``，当前位姿系，米 / 弧度）。

        与 ``get_observation_pose()`` 同一套静态正解；调用方可传入本条命令已经取得的关节目标
        快照，未传时才读取 ``_target_joints()``。因此与 ``observations/pose`` 同系可比。
        """
        target = self._target_joints() if joints is None else np.asarray(joints, dtype=np.float64)
        return self._pose_of_joints(target)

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
            values[joint_slice] = controller.set_joint(values[joint_slice].copy())
            values[self.JOINT + index] = grip
            controller.set_gripper(grip)
        action[:] = values

    def _prepare_target(
        self,
        values: np.ndarray,
        kind: str | None,
        *,
        scope: list[str] | None = None,
        seed: np.ndarray | None = None,
    ) -> np.ndarray:
        """准备**关节段目标**：``joint`` 直通；``pose`` / ``pose_delta`` 逐臂解算（本层编排）。

        ``pose_delta`` 先由基类 ``_absolute_pose_target()`` 叠成**绝对目标位姿**（基准 = 关节段
        目标的**正解**位姿，不是实测位姿），再与 ``pose`` 走同一条解算路径。解算起点：``pose``
        用当前指令位置（保持既有行为）、``pose_delta`` 用关节段目标（增量是相对目标的，起点也用
        目标才不甩关节）；兜底 ``init_joint`` 段。解算失败 → ``CartesianActionError``
        （robot server → 422）且**不改既有目标**。
        """
        space = self.normalize_action_space(kind)
        values = np.asarray(values, dtype=np.float64).reshape(-1)
        if space == self.ACTION_SPACE_JOINT:
            if values.shape != (self.JOINT,):
                raise ValueError(f"{self.name}: joint action dim {values.shape[0]} != JOINT {self.JOINT}")
            return values
        start_joints = self._target_joints() if seed is None else np.asarray(seed, dtype=np.float64).reshape(-1)
        target = self._absolute_pose_target(space, values, seed=start_joints)
        return self._solve_pose(target, start_joints, scope=scope)

    def _solve_pose(self, pose: np.ndarray, seed: np.ndarray, *, scope: list[str] | None = None) -> np.ndarray:
        """绝对目标位姿（每臂 ``xyz + rpy``）→ 关节段目标（逐臂静态逆解，起点 ``seed``）。

        逆解在**控制线程**里、每条命令只做一次（不进 30Hz 控制拍）；失败只影响该条命令。
        """
        pose = self.tcp_to_flange(pose)
        start_joints = np.asarray(seed, dtype=np.float64).reshape(-1)
        home = np.asarray(self.init_joint, dtype=np.float64).reshape(-1)
        solved = start_joints.copy()
        selected = set(self.ARM_NAMES if scope is None else scope)
        for index, arm in enumerate(self.ARM_NAMES):
            if arm not in selected:
                continue
            start = index * self.POSE_DIM_PER_ARM
            joint_start = index * self.JOINTS_PER_ARM
            span = slice(joint_start, joint_start + self.JOINTS_PER_ARM)
            block = pose[start : start + self.POSE_DIM_PER_ARM]
            result = PiperController.pose_to_joint(
                block, start_joints[span], fallback_seeds=(home[span],), **self.ik_config
            )
            if not result.ok:
                raise CartesianActionError(f"{self.name}: {arm} arm pose target rejected ({result.describe()})")
            solved[span] = np.asarray(result.q, dtype=np.float64)
        return solved

    def suggest_grasp_pose(self, arm: str, target: list[float]) -> dict:
        """Select an IK-feasible, downward radial TCP pose without moving the robot.

        The radial construction comes from the world-Z button press; its task-specific
        tilt ceiling is replaced by a bounded search scored by Piper joint headroom.
        The normal pose action solves IK again at submission time.
        """
        if arm not in self.ARM_NAMES:
            raise ValueError(f"unknown arm {arm!r}")
        point = np.asarray(target, dtype=np.float64).reshape(-1)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError("target must contain three finite base-frame coordinates")
        index = self.ARM_NAMES.index(arm)
        joint_span = slice(index * self.JOINTS_PER_ARM, (index + 1) * self.JOINTS_PER_ARM)
        joints = self._target_joints()
        home = np.asarray(self.init_joint, dtype=np.float64)[joint_span]

        def solve(flange, start, fallback):
            return PiperController.pose_to_joint(flange, start, fallback_seeds=(fallback,), **self.ik_config)

        selected = select_grasp_pose(
            point, joints[joint_span], home, self.tcp_offset_of(arm), PIPER_JOINT_LIMITS, solve
        )
        if selected is None:
            raise CartesianActionError(f"{self.name}: no IK-feasible radial grasp pose for {arm} at {point.tolist()}")
        return selected

    def _create_masters(self):
        return {name: PiperController(name) for name in ("left_master", "right_master")}

    def _connect_masters(self):
        for name in ("left_master", "right_master"):
            self.controllers[name].connect(port=self.ports[name], role="leader")

    def connect(self):
        """连接真实双臂 SDK：master 主手（遥操作输入）+ slave 从手（执行） + 3 路 RealSense。

        主手只作输入、不下发指令；slave 从手执行。端口 / 相机序列号取自配置
        （``robot.ports`` / ``robot.cameras``，**必填**，构造时已校验）——三路均为 RealSense，
        必须逐台按**序列号**指定。硬件 SDK 仅在机器人端安装。
        """
        try:
            self._connect_masters()
            # 重力前馈只装在**执行**臂（左/右）：主手只读，不会被 set_joint 下发
            gravity = self.robot_config.get("gravity") if self.arm_control_mode == "mit" else None
            for arm in self.ARM_NAMES:
                self._controller_for_arm(arm).connect(
                    port=self.ports[arm],
                    ctrl_mode=self.arm_control_mode,
                    gravity=gravity,
                    mit_profile=self.mit_profiles_by_arm[arm],
                )
            debug_print(self.name, "Setup controllers done", "INFO")
            for name in self.IMAGE_NAMES:
                profile = self.camera_profiles.get(name, {})
                connect_options = {
                    "device": self.camera_devices[name],
                    "pixel_format": (RealsenseSensor.PIXEL_FORMAT_RAW if profile else RealsenseSensor.PIXEL_FORMAT_JPG),
                    "enable_depth": name in self.depth_stream_cameras,
                    "align_depth": name in self.depth_cameras,
                }
                if profile:
                    connect_options.update(
                        color_size=(profile["width"], profile["height"]),
                        color_fps=profile["stream_fps"],
                    )
                self.sensors[name].connect(**connect_options)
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

    def get_observation_images(self) -> list:
        """读取当前帧原始观测的 images——从相机传感器直接取 color。

        顺序对齐 IMAGE_NAMES（cam_head / cam_left_wrist / cam_right_wrist）；任一无帧时报错。
        相机按 sensor.pixel_format 区分：jpg → color 为 JPEG bytes（此处 imdecode）；
        raw → color 已解码为 RGB ndarray（直接使用）。
        """
        return [frame["color"] for frame in self.get_observation_frames()]

    def get_observation_frames(self) -> list[dict]:
        """读取全部相机同拍彩色/深度帧。"""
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
        """单次读取 raw RGB、可选对齐深度与源头时间。"""
        if name not in self.sensors:
            raise KeyError(f"unknown camera {name!r}")
        sensor = self.sensors[name]
        info = sensor.get_information()
        color = info.get("color") if info else None
        if color is None:
            raise RuntimeError(f"DualPiperRobot.get_observation_frame: 相机 {name} 无帧")
        if getattr(sensor, "pixel_format", RealsenseSensor.PIXEL_FORMAT_JPG) != RealsenseSensor.PIXEL_FORMAT_JPG:
            decoded = color
        else:
            decoded = cv2.imdecode(color, cv2.IMREAD_COLOR)
            if decoded is None:
                raise RuntimeError(f"DualPiperRobot.get_observation_frame: 相机 {name} JPEG 解码失败")
            decoded = decoded[:, :, ::-1]
        return {
            "color": decoded,
            "depth": info.get("depth") if name in getattr(self, "depth_cameras", ()) else None,
            KEY_TIMESTAMP_NS: info[KEY_TIMESTAMP_NS],
            KEY_TIMESTAMPS_NS: info.get(KEY_TIMESTAMPS_NS, {}),
            KEY_TIMESTAMP_METADATA: info.get(KEY_TIMESTAMP_METADATA, {}),
        }

    # Piper 主手装配补偿；其他主手装配必须显式声明自身映射。
    MASTER_JOINT_OFFSET = (0.0, 0.1, 0.0, 0.0, 0.0, 0.0)

    def _get_teleop_target(self) -> np.ndarray | None:
        """遥操作**关节段**接入位：master 主手 → slave 从手（左→左、右→右）。

        返回扁平 ``JOINT`` 维主臂关节角；主手读取失败 / 未连接时返回 None
        （step() 保持原 target 不刷新）。
        """
        segments = self._read_teleop_joint_segments(("left_master", "right_master"), self.JOINTS_PER_ARM)
        if segments is None:
            return None
        left_joint, right_joint = segments
        left_joint += self.MASTER_JOINT_OFFSET
        right_joint += self.MASTER_JOINT_OFFSET
        return np.concatenate([left_joint, right_joint]).astype(np.float32)

    def _get_teleop_gripper(self) -> np.ndarray | None:
        """遥操作**夹爪段**接入位：master 主手夹爪读数（每臂 1 维）；读不到 → None。"""
        values = self._read_teleop_grippers(("left_master", "right_master"))
        return None if values is None else values.astype(np.float32)
