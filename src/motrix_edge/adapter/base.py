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

"""RobotAdapter —— 机器人硬件抽象层（HAL）契约。

核心（session / server / CLI）只依赖本接口与 entry point 发现，不引用具体机器人实现。
具体机器人（及 controller / sensor / profile）由外部 SDK / 包实现本接口并通过
``motrix_edge.adapters`` entry point 注册接入。

职责面（角色）：
  discover/health  发现并检查硬件（discover / health / ready / release）
  capabilities    声明能力（动作维度 / 观测布局 / 相机）
  observe         读取最新观测缓存（JPEG 图像 + qpos / action / 可选 pose；**不推进 / 不影响适配器运行**）
  execute         执行动作指令（直接下发）
  capture_status  采集状态（字段由 HTTP 契约定义；进程自维护）
  rollout         推理闭环（被推理任务消费）
  safe_stop       安全停止（幂等、失败安全）

设计取舍：
  - **适配器独立运行**：适配器自身持续运行（常驻运行线程 / 硬件控制循环）推进运动并更新
    最新观测缓存；``observe()`` **只读取缓存**（JPEG 图像 + qpos / action / 可选 pose / pose_target），
    不推进、不驱动适配器。
    ``rollout()`` 设置目标，由适配器运行循环限速靠近。
  - **观测图像为 JPEG**：观测缓存中的摄像头帧为 **JPEG 编码**（adapter 提供，如 640x480）；
    Edge 侧可解码 / 降采样后用于预览与 WebRTC 推流。
  - **采集下沉、无回合控制**：数据采集（录制写盘）由适配器 / 机器人进程自维护——Edge
    进入采集会话后只读共享内存观测并展示，**不驱动回合**。adapter 只预留一个**采集状态**
    接口（``capture_status()``），字段由 HTTP 契约定义，供 server 状态上报。观测键契约
    （KEY_QPOS / KEY_ACTION / KEY_POSE / KEY_POSE_TARGET /
    CAMERA_PREFIX）在此单点定义。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

# ---- 观测键契约（standard_obs 字典的键名，与 ACT 采集格式一致）----------------
# ``observations/qpos`` 是为数据集 / 模型兼容保留的**历史 wire key**，实际值是**状态向量**：
# 每臂「**值 + 夹爪**」交错（值段当前是关节角；机器人整体切位姿时
# 只改语义、维度不变——逐维含义见采集 JSON 的 ``state_layout`` / ``state_dims``）。
KEY_QPOS = "observations/qpos"
# 仿真诊断：目标与实测关节的逐维误差；不属于策略必需输入，真机可不发布。
KEY_QPOS_ERR = "observations/qpos_err"
# ``action`` = **本拍实际执行向量**：与状态**同维同布局**（每臂「实际下发关节 + 夹爪」；无可信
# 执行值时回退
# ``KEY_QPOS`` 对应的状态向量）。
KEY_ACTION = "action"
KEY_JOINT_TARGET = "observations/joint_target"
# 末端位姿（每臂 6 维：xyz + rpy，物理顺序同 ``ARM_NAMES``；单位米 / 弧度）——位姿原语的输入；
# 机器人不提供位姿时该键不出现（``POSE = 0``）。
KEY_POSE = "observations/pose"
# **目标位姿** = ``FK(关节段目标)``——底层位姿目标（与 ``KEY_POSE`` 同一套 FK、同一拍）。
# 用途：让上位直接观察位姿动作的目标与稳态误差；机器人不提供时该键不出现。
KEY_POSE_TARGET = "observations/pose_target"
CAMERA_PREFIX = "observations/images/"
DEPTH_PREFIX = "observations/depth/"

# execute / rollout 的一维动作输入：CLI/HTTP 常用 list，policy 常用 ndarray。
Action = Sequence[float] | np.ndarray


class ActionSpace(str, Enum):
    """动作空间（flat 动作向量的语义）——策略声明、adapter 校验、机器人进程最终解释。

    各空间**各自只表达一件事**，值都按 ``ARM_NAMES`` 逐臂展开（每臂等长）：

    - ``JOINT``（缺省）：每臂 6 关节角，**绝对目标**；
    - ``JOINT_DELTA``：每臂 6 关节角**增量**，叠加在机器人当前关节段目标上；
    - ``POSE``：每臂 ``xyz + rpy`` 末端位姿**绝对目标**；由机器人侧求解器转成关节目标后执行
      （运动学归机器人侧，edge 不解释机器人结构）；
    - ``POSE_DELTA``：每臂 ``xyz + rpy`` 位姿**增量**；机器人侧叠加在**当前关节段目标**的正解
      位姿上再解一次（基准取目标而非实测——底层 MIT 有稳态误差，以实测为基准会把误差写进
      新目标、逐步累积）；
    - ``GRIPPER``：每臂 1 夹爪开合（归一化 ``[0, 1]``）。
    """

    JOINT = "joint"
    JOINT_DELTA = "joint_delta"
    POSE = "pose"
    POSE_DELTA = "pose_delta"
    GRIPPER = "gripper"


# 与机器人侧（``BaseRobot.ACTION_SPACE_*``）同名同值的字符串别名：共享内存 / 机器进程
# 契约层（不依赖枚举实例的场合）直接用字符串常量。
ACTION_SPACE_JOINT = ActionSpace.JOINT.value
ACTION_SPACE_JOINT_DELTA = ActionSpace.JOINT_DELTA.value
ACTION_SPACE_POSE = ActionSpace.POSE.value
ACTION_SPACE_POSE_DELTA = ActionSpace.POSE_DELTA.value
ACTION_SPACE_GRIPPER = ActionSpace.GRIPPER.value


class AdapterCapability(str, Enum):
    """适配器能力标识（能力描述 dict 的键）。

    会话启动时校验节点已绑定 adapter 的能力：CaptureSession 要求 CAPTURE，InferSession 要求 EXECUTE。
    """

    CAPTURE = "capture"  # 支持数据采集（数据生产者，被采集控制）
    EXECUTE = "execute"  # 支持动作执行（推理闭环，被推理任务消费）
    STREAMING = "streaming"  # 支持视频流（遥操作预览 / 只读流，供后续 WebRTC 使用）


@dataclass
class HealthStatus:
    """健康检查结果：ok=False 时 detail 说明原因。

    ``control_hz`` = 机器人名义控制频率（env 控制线程 ``HZ``）；``measured_hz`` = 实测
    控制线程帧率（robot server 最近窗口统计）；未知时为 None。``streams`` 保留
    SDK 上报的机械臂状态、预览与逐相机目标/实测频率及错误诊断。
    """

    ok: bool
    detail: str = ""
    control_hz: float | None = None  # 名义控制频率（Hz）
    measured_hz: float | None = None  # 实测控制线程帧率（Hz）
    streams: dict = field(default_factory=dict)  # 多频状态与逐相机错误诊断；旧 SDK 缺失时为空


@dataclass
class CaptureStatus:
    """采集状态：运行位、元信息、数据目录与 recorder 诊断。

    数据采集（录制写盘）由适配器 / 机器人进程自维护（Edge **不承担保存职责**）；
    元信息由 ``capture sync --meta`` 从 console / web 同步到进程，进程保存一轮数据时
    附加——**只有 ``meta`` 一个载体**（采集员 / 任务名等是其中的键，分类可拓展），不另设
    同义顶层字段。Edge 周期查询（``capture_status()``）并缓存，供 server 状态上报与前端
    展示；**数据文件列表不在本状态里**——本地数据的扫描 / 选择 / 打包由
    [UploadSession](../session/upload_session.py) 直接读目录完成。

    ``head_skip`` 表示遥操作录制仍在等待主手有效移动；``recording`` 透传 robot writer 的阶段、
    逐流队列、accepted/dropped 与错误摘要，供 Edge 状态接口诊断采集完整性；它不是第二个运行位。
    """

    running: bool = False  # 进程当前是否正在采集（episode 开→关）
    meta: dict = field(default_factory=dict)  # 采集元信息全集（capture sync 同步；含 operator / task_name 等键）
    data_dir: str | None = None  # 数据目录（进程自维护；edge 只读）
    head_skip: dict | None = None  # {"skipped": 观测拍数}；None = 未等待主手移动
    recording: dict = field(default_factory=dict)  # writer phase / accepted / dropped / error / last summary


def image_names_of(keys) -> list[str]:
    """从观测键里挑出相机名（``observations/images/<name>`` → ``<name>``）。

    ``keys`` 可以是 adapter 声明的观测键清单，也可以是某一帧观测的键（同一口径）——
    ``RobotCapabilities.image_names`` 与 ``server/preview`` 共用本函数。
    """
    return [k[len(CAMERA_PREFIX) :] for k in keys if k.startswith(CAMERA_PREFIX)]


def depth_names_of(keys) -> list[str]:
    """从观测键里挑出深度相机名（``observations/depth/<name>`` → ``<name>``）。"""
    return [k[len(DEPTH_PREFIX) :] for k in keys if k.startswith(DEPTH_PREFIX)]


@dataclass
class RobotCapabilities:
    """适配器声明的能力（数据布局声明）。

    ``action_spaces`` = **支持的动作空间**列表（缺省仅关节空间）：各个空间的值都按臂展开、
    维度**各不相同**（joint / pose / pose_delta = 每臂 6，gripper = 每臂 1），故维度以
    ``action_dims`` 字典给出（``action_dim`` 保留为 adapter 缺省布局维度的兼容字段）。
    ``pose_frame`` 声明位姿动作与观测共用的坐标系；无位姿能力时为 ``unknown``。

    观测**常驻**（与动作空间无关）：``observations/qpos`` = **状态向量**（每臂「值 + 夹爪」交错）、
    ``action`` = **同维同布局**的本拍实际执行向量；机器人提供时另含 ``observations/pose`` 实测
    末端位姿与可选的 ``observations/pose_target`` 目标位姿。
    """

    robot_model_id: str = "unknown"
    robot_model_version: str = "0.0.0"
    action_dim: int = 0  # 缺省布局维度（兼容字段）
    action_spaces: list[str] = field(default_factory=lambda: [ActionSpace.JOINT.value])
    pose_dim: int = 0  # 位姿观测维度；0 = 不提供 observations/pose
    # 观测键（如 observations/qpos、observations/images/cam_head）
    observation_keys: list[str] = field(default_factory=list)
    # 能力描述 dict：capability -> 是否支持（子类必须显式声明；缺省不支持任何能力）
    capabilities: dict[AdapterCapability, bool] = field(default_factory=dict)
    # 新字段只追加在原有位置参数之后，避免旧调用方的位置参数静默错绑。
    action_dims: dict[str, int] = field(default_factory=dict)  # 各动作空间维度
    pose_frame: str = "unknown"  # 位姿动作与观测共用的坐标系；无位姿时为 unknown

    @property
    def image_names(self) -> list[str]:
        """从观测键推导相机名（observations/images/<name>）。"""
        return image_names_of(self.observation_keys)

    def supports(self, cap: AdapterCapability) -> bool:
        """该适配器是否支持给定能力。"""
        return self.capabilities.get(cap, False)


@dataclass
class DiscoveredRobot:
    """机器人进程 discover 结果 —— 身份 + 进程自报的连接参数。

    身份用于实例化 adapter：``type`` 为 adapter 类 entry point 名（加载并实例化），
    ``name`` 供展示；``endpoint`` / ``shm_name`` 是**进程自报**的连接参数（HTTP 指令
    地址 / 观测共享内存名），adapter 优先采用（None = 无 discover，回退类常量）——
    避免「改了服务端端口后 discover 成功、指令仍发往下写死的地址」。能力（动作维度 /
    相机 / capabilities）仍由 adapter 内部类常量定义。
    """

    name: str
    type: str  # adapter 类型（entry point 名，用于加载 adapter 类）
    endpoint: str | None = None  # 进程自报的 SDK HTTP 指令地址（None = 用 adapter 类常量）
    shm_name: str | None = None  # 进程自报的观测共享内存名（None = 用 adapter 类常量）
    observation_keys: list[str] | None = None  # 进程本次实际发布布局；None = 旧进程未声明
    pose_frame: str | None = None  # 进程上报的位姿系（flange / tcp）；None = 旧进程未声明
    tcp_offset: dict[str, list[float]] | None = None  # TCP 在法兰系下的平移（米，逐臂）；None = 非 TCP


class RobotAdapter(ABC):
    """机器人硬件抽象层接口。

    由 **discover 参数**（进程解析出的 ``name`` / ``endpoint`` / ``shm_name``；``type``
    由类常量确定）参数化；能力（动作维度 / 相机 / capabilities）由 adapter 内部类常量定义，
    连接参数缺省回退类常量（``SDK_URL`` / ``SHM_NAME``）。adapter 只负责
    **连接进程**并转发指令 / 读取观测——不自带 discover / probe（发现由 ``discover_adapter``
    完成）。运行时可经 ``configure()`` 应用 Edge 配置（``adapter`` 段）裁剪能力：启用臂 /
    相机、未启用臂用 home 填充——只影响维度 / 观测布局，不重启、不新建连接
    （``_select_arm_segments`` / ``_expand_layout`` 为通用臂映射助手）。
    """

    # 本 adapter 的 entry point 类型（类确定，用于匹配 discover 的 type 加载类）；子类覆盖。
    ADAPTER_TYPE: str = ""

    # 能力声明（类级 dict，供「不实例化」按能力列出 / 过滤 adapter；子类覆盖）。
    # 实例 ``capabilities`` 属性把本声明并入 RobotCapabilities.capabilities。
    CAPABILITIES: dict[AdapterCapability, bool] = {}

    # ---- 动作布局声明（子类覆盖；供 configure 的臂裁剪 / 动作展开）----
    # **按动作空间**声明每臂维度：``{"joint": 6, "pose": 6, "gripper": 1}``——三个空间
    # 各自只表达一件事，值都按 ``ARM_NAMES`` 逐臂展开（每臂等长），故臂段切片可由
    # 「每臂维度」直接算出（无需再单独维护切片表）。只有已声明的空间才可下发。
    ACTION_DIM_PER_ARM: dict[str, int] = {}
    # 各空间的**全臂 home**（长度 = 每臂维度 × 臂数）：未启用臂用**同空间**的 home 填充
    # （关节 home 填关节、夹爪 home 填夹爪；``pose`` 不给 home —— 未启用臂时直接拒绝，见
    # ``_expand_layout`` 对缺少同空间 HOME 的段执行全臂校验）。
    HOME: dict[str, list[float]] = {}
    # 本适配器接受的动作空间（缺省仅关节空间）；不支持的空间 → rollout / execute 报错
    ACTION_SPACES: tuple[ActionSpace, ...] = (ActionSpace.JOINT,)
    # 未显式传 layout 时的兼容布局；旧 adapter 若曾把 joint+gripper 合并为一个标量维度，迁移到
    # 按空间声明后必须显式覆盖为 joint+gripper，现有双臂 adapter 均已覆盖。
    DEFAULT_LAYOUT: str = ActionSpace.JOINT.value
    # 位姿观测维数与位姿动作能力相互独立：机器人可发布 FK 位姿，但不允许 pose 下发。
    POSE_DIM_PER_ARM: int = 0
    # 是否同时发布目标位姿（FK(关节段目标)）；只提供实测 FK 的机器人保持 False。
    HAS_POSE_TARGET: bool = False
    # ``pose`` 值所在的坐标系（如 "flange" / "tcp" / "fk"）：下发的位姿目标与读到的位姿
    # **必须同系**，否则 ``translate_tool`` 这类「当前位姿 + 增量」会偏一个常量。
    POSE_FRAME: str = "unknown"
    # 启用的臂（物理顺序，如 ("left", "right")；空 = 无臂概念，不做臂裁剪）
    ARM_NAMES: tuple[str, ...] = ()
    # 缺省启用臂（物理顺序；空 = 默认全部 ARM_NAMES）
    DEFAULT_ENABLED_ARMS: tuple[str, ...] = ()
    # 相机布局：{相机名: 分辨率 (width, height)}（configure 校验 / 挑选用）
    IMAGES: dict[str, tuple[int, int]] = {}
    DEPTH_CAMERAS: tuple[str, ...] = ()

    def __init__(self, name: str = "", *, endpoint: str | None = None, shm_name: str | None = None):
        """身份与连接参数由 discover 赋予（缺省为空 = 进程内测试，回退类常量）。

        ``type`` 由类常量 ``ADAPTER_TYPE`` 确定（不随 discover 传输）；能力由子类类常量
        定义；``endpoint`` / ``shm_name`` 为进程自报的连接参数（指令地址 / 共享内存名），
        子类缺省回退自己的类常量（``SDK_URL`` / ``SHM_NAME``）。此处初始化能力裁剪状态
        （启用臂 / home / 相机）。
        """
        self.name = name
        self.type = self.ADAPTER_TYPE
        self.endpoint = endpoint
        self.shm_name = shm_name
        if not isinstance(self.ACTION_DIM_PER_ARM, dict):
            raise TypeError(
                f"{type(self).__name__}: ACTION_DIM_PER_ARM must be a per-space dict; "
                "migrate legacy ACTION_DIM/ACTION_DIM_PER_ARM/HOME_QPOS/ARM_QPOS_SLICES declarations "
                "to ACTION_DIM_PER_ARM and HOME mappings; also override DEFAULT_LAYOUT to preserve any legacy "
                "combined default such as joint+gripper"
            )
        # 能力裁剪状态（configure 应用）：启用臂（物理顺序）/ 完整相机顺序
        self.enabled_arms = list(self.DEFAULT_ENABLED_ARMS or self.ARM_NAMES)
        self._home: dict[str, np.ndarray] = {
            (space.value if isinstance(space, ActionSpace) else str(space)): np.asarray(values, dtype=np.float64)
            for space, values in self.HOME.items()
        }
        for space, values in self._home.items():
            expected = self.ACTION_DIM_PER_ARM.get(space, 0) * max(len(self.ARM_NAMES), 1)
            if values.shape[0] != expected:
                raise ValueError(f"{self.type}: HOME[{space!r}] dim {values.shape[0]} != {expected}")
        self._full_image_names = list(self.IMAGES)
        self.images = list(self.IMAGES)
        # 各空间**启用臂**维度（serve / 配置 / 前端）＋兼容字段 ``action_dim`` = 缺省布局维度。
        self.action_dims = {space.value: self.action_dim_for(space) for space in self.ACTION_SPACES}
        self.action_dim = self.layout_dim_for(self.DEFAULT_LAYOUT)
        # 遥操作 / 人工接管状态：**由真正支持遥操作的子类**在 set_teleop 里记录（基类 no-op
        # 不写——否则「不支持遥操作的适配器」会被上报成遥操作中）；server 据此在状态里
        # 暴露 ``teleop`` / ``teleop_mode``（见 server/state.py）。
        self.teleop_enabled = False
        self.teleop_mode: str | None = None

    # ---- 能力裁剪（configure：启用臂 / 相机；各空间 home 固定由 HOME 定义）----------
    def configure(self, enabled_arms=None, enabled_cameras=None) -> None:
        """应用 Edge 配置（``adapter`` 段）裁剪能力：启用臂 / 相机。

        - ``enabled_arms``：启用的臂（``ARM_NAMES`` 子集，如 right / left）；缺省不改变当前设置
          （实例初始值取 ``DEFAULT_ENABLED_ARMS``，如双臂）。运行时各
          ``action_dims[space] = 启用臂数 × ACTION_DIM_PER_ARM[space]``，动作段按**物理顺序**
          （``ARM_NAMES``）映射，未启用臂用类常量 ``HOME[space]`` 填充（各空间 home**固定由
          adapter 定义**，不可运行时覆盖）；
        - ``enabled_cameras``：启用的相机（``IMAGES`` 子集）；缺省不改变当前设置
          （实例初始值 = 全部相机）。

        无臂概念（``ARM_NAMES`` 为空）时 ``enabled_arms`` 忽略。参数**原子校验**：任一非法
        （未知臂 / 未知相机）→ ``ValueError``，不改变当前能力。只影响本实例的维度 /
        观测布局，不重启 / 不新建连接。

        校验与归一化在 ``normalize_capability_config()``（类方法）——未绑定 adapter 时
        （只有类常量、无实例）也用它预先校验运行时配置。
        """
        arms, cameras = self.normalize_capability_config(enabled_arms, enabled_cameras)
        # 校验通过后应用（顺序已归一化到声明顺序）
        if arms is not None:
            self.enabled_arms = arms
        if cameras is not None:
            self.images = cameras
        self.action_dims = {space.value: self.action_dim_for(space) for space in self.ACTION_SPACES}
        self.action_dim = self.layout_dim_for(self.DEFAULT_LAYOUT)

    @classmethod
    def normalize_capability_config(
        cls, enabled_arms=None, enabled_cameras=None
    ) -> tuple[list[str] | None, list[str] | None]:
        """静态校验并归一化能力配置（**不依赖实例**）→ ``(arms, cameras)``。

        ``None`` = 该键缺省（调用方保持当前设置）；否则是按类常量声明顺序
        （``ARM_NAMES`` / ``IMAGES``）归一化的列表。**原子校验**：未知臂 / 未知相机 /
        空 ``enabled_arms`` → ``ValueError``。无臂概念（``ARM_NAMES`` 为空）时
        ``enabled_arms`` 忽略 → ``(None, cameras)``。

        仅供能力裁剪与**未绑定时的预校验**调用（类常量足以判未知臂 / 相机，无需实例化）。
        """
        arms = None
        if enabled_arms is not None and cls.ARM_NAMES:
            # 臂名以 adapter 广播的 ARM_NAMES 为权威；只去首尾空白，不擅自改大小写。
            requested = [str(a).strip() for a in enabled_arms]
            for a in requested:
                if a not in cls.ARM_NAMES:
                    raise ValueError(f"unknown arm: {a!r} (available: {list(cls.ARM_NAMES)})")
            if not requested:
                raise ValueError("enabled_arms must not be empty")
            arms = [a for a in cls.ARM_NAMES if a in requested]  # 物理顺序
        cameras = None
        if enabled_cameras is not None:
            requested_cameras = [str(c).strip() for c in enabled_cameras]
            unknown = [c for c in requested_cameras if c not in cls.IMAGES]
            if unknown:
                raise ValueError(f"unknown camera(s): {unknown} (available: {list(cls.IMAGES)})")
            cameras = [c for c in cls.IMAGES if c in requested_cameras]  # 声明顺序
        return arms, cameras

    def enabled_map(self) -> dict[str, dict[str, bool]]:
        """能力启用状态（分组字典，前端勾选展示 / 同步用）。

        返回 ``{"arms": {臂名: 是否启用}, "cameras": {相机名: 是否启用}}``，由当前
        ``enabled_arms`` / ``images``（``configure()`` 应用后）推导。
        """
        return {
            "arms": {arm: arm in self.enabled_arms for arm in self.ARM_NAMES},
            "cameras": {cam: cam in self.images for cam in self.IMAGES},
        }

    def action_dim_for(self, space: ActionSpace | str | None = None) -> int:
        """**启用臂**下该动作空间的值维度（= 每臂维度 × 启用臂数）；无臂概念 → 每臂维度。"""
        space = self.normalize_action_space(space)
        per_arm = self.ACTION_DIM_PER_ARM.get(space.value, 0)
        if not per_arm:
            raise ValueError(f"{self.type}: action space {space.value!r} has no dimension declared")
        if self.ARM_NAMES:
            return per_arm * len(self.enabled_arms)
        return per_arm

    def layout_dim_for(self, layout: ActionSpace | str | None = None) -> int:
        """启用臂下 layout 的扁平维度；``None`` 使用 ``DEFAULT_LAYOUT``。"""
        segments = self.parse_layout(self.DEFAULT_LAYOUT if layout is None else layout)
        per_arm = sum(dim for _, dim in segments)
        return per_arm * (len(self.enabled_arms) if self.ARM_NAMES else 1)

    def _select_arm_segments(self, values, per_arm_dim: int) -> np.ndarray:
        """按启用臂挑选**等长分段**状态（每臂 ``per_arm_dim`` 维，物理顺序 = ``ARM_NAMES``）。

        各动作空间的值都按臂等长展开，故一份助手同时服务关节角 / 夹爪 / 位姿；
        无臂概念 → 原样返回；有臂概念时维数必须与完整物理臂布局精确相等，不猜布局。
        """
        values = np.asarray(values, dtype=np.float32)
        per_arm_dim = int(per_arm_dim)
        if not self.ARM_NAMES or per_arm_dim <= 0:
            return values
        expected_shape = (len(self.ARM_NAMES) * per_arm_dim,)
        if values.shape != expected_shape:
            raise ValueError(f"{self.type}: arm-segment vector shape {values.shape} != {expected_shape}")
        parts = []
        for arm in self.enabled_arms:
            start = self.ARM_NAMES.index(arm) * per_arm_dim
            parts.append(values[start : start + per_arm_dim])
        return np.concatenate(parts) if parts else np.asarray([], dtype=np.float32)

    # ---- 下发布局（layout）：每臂块内的**段序列**（与 robot 侧同一套词表，见
    # wiki/design/robot_pipeline_action_layouts.md）---------------------------------------------
    LAYOUT_SEPARATOR = "+"

    def segment_dims(self) -> dict[str, int]:
        """每个**段类型**的每臂维数（只含本适配器已声明且维数 > 0 的空间）。"""
        return {
            space.value: int(self.ACTION_DIM_PER_ARM[space.value])
            for space in self.ACTION_SPACES
            if int(self.ACTION_DIM_PER_ARM.get(space.value, 0)) > 0
        }

    def action_layouts(self) -> dict[str, tuple[tuple[str, int], ...]]:
        """本适配器支持的 layout → 段序列（单段 + 「值段 + gripper」组合；供能力上报 / 前端）。"""
        dims = self.segment_dims()
        layouts: dict[str, tuple[tuple[str, int], ...]] = {kind: ((kind, dim),) for kind, dim in dims.items()}
        gripper = ActionSpace.GRIPPER.value
        if gripper in dims:
            for kind, dim in dims.items():
                if kind != gripper:
                    layouts[f"{kind}{self.LAYOUT_SEPARATOR}{gripper}"] = ((kind, dim), (gripper, dims[gripper]))
                    layouts[f"{gripper}{self.LAYOUT_SEPARATOR}{kind}"] = ((gripper, dims[gripper]), (kind, dim))
        return layouts

    @classmethod
    def layout_name(cls, segments) -> str:
        """段序列 → layout 名（保持请求里写的段序）。"""
        return cls.LAYOUT_SEPARATOR.join(str(kind) for kind, _ in segments)

    def parse_layout(self, layout: ActionSpace | str | None) -> tuple[tuple[str, int], ...]:
        """layout 名 → 段序列；仅缺省值 ``None`` 使用 ``DEFAULT_LAYOUT``；非法布局 → ``ValueError``。"""
        if layout is None:
            name = self.DEFAULT_LAYOUT
        elif isinstance(layout, ActionSpace):
            name = layout.value
        else:
            name = str(layout).strip()
        parts = [part.strip() for part in name.split(self.LAYOUT_SEPARATOR)]
        dims = self.segment_dims()
        value_kinds = {kind for kind in dims if kind != ActionSpace.GRIPPER.value}
        invalid: str | None = None
        if not parts or any(not part for part in parts):
            invalid = "empty segment"
        elif len(set(parts)) != len(parts):
            invalid = "duplicate segment"
        elif any(part not in dims for part in parts):
            invalid = f"unknown segment (available: {sorted(dims)})"
        elif len([part for part in parts if part in value_kinds]) > 1:
            invalid = "at most one value segment (joint / pose / pose_delta)"
        if invalid is not None:
            raise ValueError(
                f"{self.type}: invalid layout {name!r} ({invalid}; available: {sorted(self.action_layouts())})"
            )
        return tuple((part, dims[part]) for part in parts)

    def _expand_layout(self, action, operation: str, layout=None, arms=None) -> tuple[np.ndarray, list[str] | None]:
        """校验一次下发，返回 ``(values, arms_out)``。

        - ``arms`` 给出：**不展开**（原样下发 + body 带 ``arms``）——未选臂由机器人保持；
        - ``arms`` 缺省：按**运行时启用的臂**校验，再展开为全部臂（未启用臂用**同段 HOME**
          填充，保持旧行为），并返回 ``ARM_NAMES`` 固定动作块的物理臂顺序；``pose`` /
          ``pose_delta`` 段没有 home → 部分启用臂时直接拒绝（不替调用方编一个位姿）。
        """
        segments = self.parse_layout(layout)
        width = sum(dim for _, dim in segments)
        values = np.asarray(action, dtype=np.float64)
        if values.ndim != 1:
            raise ValueError(f"{operation} action must be a flat 1-D vector (got shape {values.shape})")
        name = self.layout_name(segments)
        count = max(len(self.ARM_NAMES), 1)
        if arms is not None:
            scope = [str(arm).strip() for arm in arms]
            if not scope or len(set(scope)) != len(scope) or any(arm not in self.ARM_NAMES for arm in scope):
                raise ValueError(f"{operation}: arms must be a nonempty unique subset of {list(self.ARM_NAMES)}")
            disabled = [arm for arm in scope if arm not in self.enabled_arms]
            if disabled:
                raise ValueError(f"{operation}: arms {disabled} are disabled (enabled: {self.enabled_arms})")
            if values.shape[0] != width * len(scope):
                raise ValueError(f"{operation} {name} action dim {values.shape[0]} != {width} × arms {len(scope)}")
            if not np.all(np.isfinite(values)):
                raise ValueError(f"{operation} {name} action contains non-finite values")
            return values, scope
        if not self.ARM_NAMES:  # 无臂概念：整机维度（不拆臂）
            if values.shape[0] != width * count:
                raise ValueError(f"{operation} {name} action dim {values.shape[0]} != {width}")
            if not np.all(np.isfinite(values)):
                raise ValueError(f"{operation} {name} action contains non-finite values")
            return values, None
        # 缺省作用域 = **运行时启用的臂**（旧行为）：期望维度按启用臂算，再展开回全臂（未启用臂用
        # **同段 HOME** 填充）；位姿段没有 home → 部分启用臂时直接拒绝（不替调用方编一个位姿）。
        enabled = list(self.enabled_arms)
        if values.shape[0] != width * len(enabled):
            raise ValueError(
                f"{operation} {name} action dim {values.shape[0]} != {width} × enabled arms {len(enabled)}"
            )
        if not np.all(np.isfinite(values)):
            raise ValueError(f"{operation} {name} action contains non-finite values")
        if len(enabled) == len(self.ARM_NAMES):
            return values, list(self.ARM_NAMES)
        for kind, _ in segments:
            if self._home.get(kind) is None:
                raise ValueError(f"{operation} {kind} requires all arms enabled (enabled: {enabled})")
        blocks = np.zeros((count, width), dtype=np.float64)
        for row, arm in enumerate(enabled):
            index = self.ARM_NAMES.index(arm)
            blocks[index] = values[row * width : (row + 1) * width]
        offset = 0
        for kind, dim in segments:
            home = self._home[kind]
            for index, arm in enumerate(self.ARM_NAMES):
                if arm not in self.enabled_arms:
                    blocks[index, offset : offset + dim] = home[index * dim : (index + 1) * dim]
            offset += dim
        return blocks.reshape(-1), list(self.ARM_NAMES)

    def _normalize_action_group(self, actions, operation: str) -> list[dict]:
        """校验 executor 动作组；当前 adapter 只实现 ``arm/<name>``。

        与 legacy ``arms`` 路径刻意不同：executor 必须属于 ``enabled_arms``，不能绕过部署门禁。
        """
        if not isinstance(actions, (list, tuple)) or not actions:
            raise ValueError(f"{operation}: actions must be a nonempty list")
        normalized: list[dict] = []
        seen: set[str] = set()
        for item in actions:
            if not isinstance(item, dict):
                raise ValueError(f"{operation}: each action must be an object")
            executor = str(item.get("executor", "")).strip()
            if not executor or executor in seen:
                raise ValueError(f"{operation}: executors must be nonempty and unique (got {executor!r})")
            seen.add(executor)
            normalized.append(
                self._normalize_executor_action(executor, item.get("layout"), item.get("values"), operation)
            )
        return normalized

    def _normalize_executor_action(self, executor: str, layout, values, operation: str) -> dict:
        """解析一个 executor；底盘 adapter 可覆盖此扩展点实现 ``base`` / ``twist``。"""
        if not executor.startswith("arm/"):
            hint = " (base + twist is reserved; wheeled base driver is not implemented)" if executor == "base" else ""
            raise ValueError(f"{operation}: unsupported executor {executor!r}{hint}")
        arm = executor.removeprefix("arm/")
        if arm not in self.ARM_NAMES:
            raise ValueError(f"{operation}: unknown arm executor {executor!r}")
        if arm not in self.enabled_arms:
            raise ValueError(f"{operation}: executor {executor!r} is disabled by enabled_arms")
        segments = self.parse_layout(layout)
        name = self.layout_name(segments)
        vector = np.asarray(values, dtype=np.float64).reshape(-1)
        width = sum(dim for _, dim in segments)
        if vector.shape != (width,) or not np.all(np.isfinite(vector)):
            raise ValueError(f"{operation}: {executor} {name} values dim {vector.shape[0]} != {width}")
        return {"executor": executor, "layout": name, "values": vector.tolist()}

    # ---- health / release（硬件由 SDK 进程自维护，Edge 只查询 / 释放本地资源）-----
    def release(self) -> None:
        """释放资源（原 disconnect）。默认 no-op，子类按需实现。"""
        pass

    @abstractmethod
    def health(self) -> HealthStatus:
        """健康检查：就绪 / 状态 / 错误详情。"""
        raise NotImplementedError

    @property
    def ready(self) -> bool:
        """是否就绪（可开始任务）。默认取 health().ok。"""
        return self.health().ok

    # ---- capabilities（声明能力）--------------------------------------------
    @property
    @abstractmethod
    def capabilities(self) -> RobotCapabilities:
        """声明能力：动作维度 / 观测布局 / 相机。"""
        raise NotImplementedError

    # ---- 状态向量（observations/qpos / action）的布局 ------------------------------
    def state_dim_per_arm(self) -> int:
        """状态向量的**每臂宽度** = 值维数 + 夹爪维数（joint / pose 每臂 6 + 夹爪 1 = 7）。

        值段与夹爪**同属一条状态向量**（``observations/qpos``；``action`` 同维同布局）、按臂交错
        展开（双臂 7 + 7 = 14、单臂 7）。逐维含义由机器人侧自描述（采集 JSON 的 ``state_layout``
        / ``state_dims``）；edge 只按臂宽裁剪 / 拆分，不解释每位是什么。
        """
        return int(self.ACTION_DIM_PER_ARM.get(ActionSpace.JOINT.value, 0)) + int(
            self.ACTION_DIM_PER_ARM.get(ActionSpace.GRIPPER.value, 0)
        )

    def split_state(self, vector) -> tuple[np.ndarray, np.ndarray]:
        """公开状态向量 → ``(值段, 夹爪段)``，供预览等展示层使用。

        有命名臂的 adapter 按每臂 ``[值..., gripper...]`` 交错布局拆分，且输入已经由
        ``observe()`` 裁剪为启用臂；无臂概念的 adapter 按 ``[全部值 | 全部夹爪]`` 拆分。
        非法维度直接报错，禁止展示层猜测布局。
        """
        values = np.asarray(vector, dtype=np.float64)
        if values.ndim != 1:
            raise ValueError(f"{self.type}: state vector must be flat 1-D (got shape {values.shape})")
        value_dim = int(self.ACTION_DIM_PER_ARM.get(ActionSpace.JOINT.value, 0))
        gripper_dim = int(self.ACTION_DIM_PER_ARM.get(ActionSpace.GRIPPER.value, 0))
        if self.ARM_NAMES:
            arm_count = len(self.enabled_arms)
            block_dim = value_dim + gripper_dim
            expected = arm_count * block_dim
            if values.shape != (expected,):
                raise ValueError(f"{self.type}: state vector dim {values.size} != {expected}")
            blocks = values.reshape(arm_count, block_dim)
            return blocks[:, :value_dim].reshape(-1), blocks[:, value_dim:].reshape(-1)
        expected = value_dim + gripper_dim
        if values.shape != (expected,):
            raise ValueError(f"{self.type}: state vector dim {values.size} != {expected}")
        return values[:value_dim].copy(), values[value_dim:].copy()

    def effective_pose_dim_per_arm(self) -> int:
        """**生效**的每臂位姿维数（0 = 本机/本适配器不提供位姿）。

        位姿是 ``observations/pose``（每臂 ``xyz + rpy``），与动作空间无关、随时可读；
        故这里 = 适配器声明的 ``pose`` 每臂维数；未声明 ``pose`` → 0。
        """
        return int(self.POSE_DIM_PER_ARM or 0)

    @property
    def pose_dim(self) -> int:
        """位姿值维度（启用臂 × 每臂位姿维数；不提供位姿的适配器为 0）。

        位姿通过独立的 ``observations/pose`` 观测键发布；本值用于声明该观测键的有效维度。
        """
        per_arm = self.effective_pose_dim_per_arm()
        if per_arm <= 0:
            return 0
        if not self.ARM_NAMES:
            return per_arm
        return per_arm * len(self.enabled_arms)

    # ---- 相机静态元数据 / 标定外参（深度与世界坐标查询用；可关）----------------
    def camera_infos(self) -> dict[str, dict]:
        """相机静态元数据（尺寸 / **彩色内参** / 深度比例 / 安装方式）；不可用 → ``{}``。

        静态数据（不随帧变），真实适配器惰性查询并缓存；缺省实现表示进程未上报。深度查询在
        缺失时只丢米制 / 坐标字段，图像观测照常。
        """
        return {}

    def frame_set(self):
        """统一坐标系外参产物（:class:`motrix_edge.geometry.FrameSet`）；未标定 → ``None``。"""
        return None

    def pose_by_arm(self, vector) -> dict[str, np.ndarray]:
        """位姿向量（``observations/pose``，启用臂 × 每臂 ``xyz + rpy``）→ **按臂名**的 6 维块。

        形状对不上（无臂概念 / 维数不符 / 空）→ 空 dict，**不猜布局**——调用方（腕相机外参合成）
        据此跳过坐标换算。顺序与 ``enabled_arms`` 对齐（布局的单一事实来源在适配器）。
        """
        per_arm = self.effective_pose_dim_per_arm()
        arms = [str(arm) for arm in (self.enabled_arms or [])]
        if per_arm < 6 or not arms or vector is None:
            return {}
        values = np.asarray(vector, dtype=np.float64).reshape(-1)
        if values.size != per_arm * len(arms):
            return {}
        blocks = values.reshape(len(arms), per_arm)
        return {arm: blocks[index, :6].copy() for index, arm in enumerate(arms)}

    # ---- observe（读取最新观测缓存，被预览 / policy 推理消费）------------------
    @abstractmethod
    def observe(self) -> dict | None:
        """返回适配器维护的最新观测缓存；尚无首帧时返回 ``None``。

        - 图像为 **JPEG 编码**（adapter 提供，如 640x480）；qpos / action / 可选 pose 为状态缓存。
        - **observe 不推进 / 不影响适配器运行**——适配器自身持续运行（控制循环 /
          采集程序）更新缓存，observe 只是取出缓存。
        - ``None`` 表示瞬态无帧，session 应跳过本轮，不得升级为任务错误。
        - 被「预览（摄像头 + 状态）」与「policy 推理」消费；不采集。
        键见模块级契约（KEY_QPOS / CAMERA_PREFIX / KEY_ACTION）。
        """
        raise NotImplementedError

    # ---- execute（执行动作指令）-----------------------------------------------
    @abstractmethod
    def execute(
        self,
        action: Action,
        *,
        layout: str | None = None,
        arms: list[str] | None = None,
    ) -> None:
        """直接下发一维 array-like 动作指令（raw 指令，立即执行）。

        ``layout``（缺省由 ``DEFAULT_LAYOUT`` 声明）定义每臂块内的段序列；``arms`` 给定时只写
        这些臂（未选臂由机器人保持），缺省时以运行时启用臂为输入作用域，再展开到全部物理臂，
        未启用臂用 ``HOME`` 填充。笛卡尔段的 IK 归机器人进程（失败则拒绝该条指令）。调用等待
        机器人进程发布最终同步回执。
        """
        raise NotImplementedError

    def execute_actions(self, actions) -> None:
        """原子下发 executor 动作组；支持该契约的 adapter 覆盖。"""
        raise NotImplementedError(f"{self.type}: executor action groups are not supported")

    # ---- teleop（遥操作 / 人工接管）-------------------------------------------
    def set_teleop(
        self,
        enabled: bool,
        mode: str | None = None,
        *,
        follow_space: str | None = None,
        follow_axes: list[str] | None = None,
    ) -> None:
        """设置遥操作（``True``=遥操作 / ``False``=程控 / 推理控制）。

        ``mode`` 为遥操作映射模式（``absolute`` 缺省 / ``delta`` = **人工接管**：以接管瞬间
        的主 / 从位姿为锚点、只叠加主臂增量），**仅在 ``enabled=True`` 时有意义**；``None``
        表示沿用进程侧缺省（等价 ``absolute``）。遥操作开启即视为人工接管，进程侧会拒绝
        ``rollout``（见 `wiki/design/robot_pipeline_teleop.md`）。

        默认 no-op（**不支持遥操作的适配器不记录状态**，保持 ``teleop_enabled=False``）；
        支持遥操作的子类按需覆盖（如经 HTTP 转发机器人进程 /v1/teleop），并在生效后同步
        ``teleop_enabled`` / ``teleop_mode`` 供 server 状态上报。
        """
        pass

    # ---- 采集状态（进程自维护：运行位 + 元信息 + 数据落盘）-----------------------
    # Edge 进入采集会话后只读共享内存观测并展示，不驱动回合；adapter 只预留一个
    # capture_status() 接口（供 server 周期轮询上报）。
    def capture_status(self) -> CaptureStatus | None:
        """查询由机器人进程维护的采集状态。

        数据采集与元信息均由适配器 / 机器人进程自维护，本方法只查询 / 上报结果。
        未启用采集 / 未知 → 返回 ``None``。子类按需覆盖。
        """
        return None

    def sync_capture_meta(self, meta: dict) -> None:
        """把采集元信息（采集员 / 任务名等）同步到机器人进程；进程保存数据时附加。

        默认 no-op；采集由机器人进程自维护的适配器按需覆盖（如经 HTTP 转发
        机器人进程 /v1/capture/sync）。
        """
        pass

    # ---- 采集回合控制（capture episode start / end / cancel）------------------
    def start_capture(self) -> None:
        """开始一轮采集（episode 开始）：通知适配器 / 机器人进程开启录制。

        默认 no-op；采集由适配器 / 机器人进程自维护的适配器按需覆盖（如经 HTTP 转发
        机器人进程 /v1/capture/start）。
        """
        pass

    def end_capture(self) -> None:
        """结束一轮采集（episode 结束）：通知适配器 / 机器人进程停止录制。

        默认 no-op；采集由适配器 / 机器人进程自维护的适配器按需覆盖（如经 HTTP 转发
        机器人进程 /v1/capture/end）。
        """
        pass

    def cancel_capture(self) -> None:
        """取消当前采集：停止录制并通知机器人进程丢弃尚未封闭的本轮文件。

        CAPTURE 适配器必须显式实现；默认失败，避免命令层把未执行的取消伪报为成功。
        """
        raise NotImplementedError("capture cancel is not implemented by this adapter")

    # ---- rollout（推理闭环，被推理任务消费）-----------------------------------
    @abstractmethod
    def rollout(
        self,
        action: Action,
        *,
        layout: str | None = None,
        arms: list[str] | None = None,
    ) -> bool:
        """接收一维 array-like 模型动作并等待机器人进程发布最终同步回执。

        ``layout``（缺省由 ``DEFAULT_LAYOUT`` 声明）= 动作语义：每臂块内的段序列（如 ``joint`` / ``joint+gripper`` /
        ``pose``），不在本适配器 ``ACTION_SPACES`` 内的段 → ``ValueError``（调用方应回执拒绝，
        不要猜语义下发）。``arms`` 给定时只写所选臂；缺省时以运行时启用臂为输入作用域，再展开
        到全部物理臂，未启用臂用 ``HOME`` 填充。笛卡尔动作的 IK 由机器人进程负责。

        返回是否**已下发**：``False`` = 进程侧拒绝本拍（遥操作 / 人工接管中，见
        `wiki/design/robot_pipeline_teleop.md`），调用方应跳过本拍、下拍重试（遥操作关闭后
        自动恢复）；``True`` 表示目标已提交，``True`` / 无返回（旧实现）均视为已下发。
        """
        raise NotImplementedError

    def rollout_actions(self, actions) -> bool:
        """推理下发 executor 动作组；支持该契约的 adapter 覆盖。"""
        raise NotImplementedError(f"{self.type}: executor action groups are not supported")

    # ---- 单段动作空间校验（能力维度 / layout 解析共用）---------------------------
    @classmethod
    def normalize_action_space(cls, action_space: ActionSpace | str | None) -> ActionSpace:
        """规范化并校验动作空间：``None`` → ``JOINT``；不支持 → ``ValueError``。"""
        space = ActionSpace.JOINT if action_space is None else ActionSpace(action_space)
        if space not in cls.ACTION_SPACES:
            raise ValueError(
                f"action space {space.value!r} not supported (available: {[s.value for s in cls.ACTION_SPACES]})"
            )
        return space

    # ---- safe_stop（安全停止）-------------------------------------------------
    @abstractmethod
    def safe_stop(self) -> None:
        """安全停止（幂等、失败安全）：停发指令并保持位姿——**软停，不断电**。

        「断电急停」（硬件 e-stop）不属本契约：由现场急停按钮 / 作业流程负责，详见
        wiki/design/motrix_edge_adapter.md。
        """
        raise NotImplementedError

    # ---- 生命周期辅助 ----------------------------------------------------------
    def reset(self) -> None:
        """程序复位到 home：设置 home 目标；HTTP 路径在控制线程应用目标后返回。"""
        pass
