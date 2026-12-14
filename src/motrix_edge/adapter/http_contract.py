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

"""http_contract —— adapter ↔ 机器人 SDK 进程的 HTTP 指令契约。

与共享内存观测契约（``shm_contract.py``）对称，本模块是「指令下行」通道（adapter → SDK）的
**HTTP API 约定**：端点路径 + 请求 / 响应 body 字段，两端**单点定义**，避免硬编码漂移。

- **客户端**：Edge adapter 中间件（``test_adapter.py``）——发起调用。
- **服务器**：SDK 进程（``robot-pipeline/src/server/contract_server.py``）——接收调用。

端点一览（前缀 ``/v1``）：

| 方法 | 路径                     | 请求 body              | 响应 body                                      |
| ---- | ------------------------ | ---------------------- | ---------------------------------------------- |
| POST | ``/v1/discover``         | —                      | ``{status, robot}``（robot 自描述见下）    |
| GET  | ``/v1/health``           | —                      | 健康状态（含 ``streams`` 诊断）                 |
| POST | ``/v1/reset``            | —                      | ``{status}``                                   |
| POST | ``/v1/execute``          | legacy ``{action, layout?, arms?}`` 或 ``{actions}`` | ``{status}`` |
| POST | ``/v1/rollout``          | legacy ``{action, layout?, arms?}`` 或 ``{actions}`` | ``{status}`` |
| POST | ``/v1/teleop``           | ``{enabled, mode?}``   | ``{status}``                                   |
| POST | ``/v1/safe_stop``        | —                      | ``{status}``                                   |
| GET  | ``/v1/capture/status``   | —                      | 采集状态（运行位 / 元信息 / 数据目录 / recorder 诊断） |
| POST | ``/v1/capture/sync``     | ``{meta}``             | ``{status}``                                   |
| POST | ``/v1/capture/start``    | —                      | ``{status}``                                   |
| POST | ``/v1/capture/end``      | —                      | ``{status}``                                   |
| POST | ``/v1/capture/cancel``   | —                      | ``{status}``                                   |

- ``/v1/discover``：机器人进程**自描述探活**（不初始化）——声明身份、它支持被哪些
  adapter 类型操作（``supported_adapters``）及连接参数；edge 据此把 adapter 标记为可用。
- ``/v1/health`` 的 ``streams`` 字段实时上报录制源调度：``enabled``（是否启用多频运行时）、``state_hz`` /
  ``measured_state_hz`` / ``state_last_sample_age_s``（机械臂状态目标/实测/样本年龄）、
  ``leader_read_hz``、``observation_hz`` / ``measured_observation_hz`` /
  ``observation_last_sample_age_s``，以及逐相机 ``cameras.<name>`` 的 ``stream_hz``（硬件流配置）、
  ``read_hz``（应用读取目标）、``measured_hz``（成功读取实测）、``last_sample_age_s`` 与
  ``error``。未产生完整样本间隔时实测值为 ``null``；``camera_errors`` 保留错误索引视图。
- ``/v1/capture/status`` 响应字段：``running``（进程是否正在采集）/ ``meta``（``capture sync``
  同步的元信息全集）/ ``data_dir`` / ``head_skip``（遥操作录制等待主手移动的进度）/
  ``recording``（逐流队列、accepted/dropped、错误与上轮摘要）
  ——**合并**了原 ``/v1/data_status``（已删除，避免两处状态不一致）；数据文件列表不在本端点：数据的扫描 / 选择 / 打包见
  [上传会话（UploadSession）](../../../wiki/design/motrix_edge_upload_session.md)。
- capture status 的 ``recording`` 是 recorder **诊断对象**；它不同于 ``/v1/infers`` 顶层及命令
  回执 ``data.recording`` 中表示推理录制开关的布尔值。消费方必须按所属端点 / 层级解释该字段。
- **元信息只有 ``meta`` 一个载体**：采集员 / 任务名等是 ``meta`` 里的键（分类可拓展），
  不再另设同义顶层字段——消费方按需取 ``meta["operator"]`` / ``meta["task_name"]``。
- ``status`` 取值 ``accepted`` 表示指令已被 SDK 接受。
- capture start/end/cancel 是异步命令；``accepted`` 只表示进入机器人进程执行队列。
- ``/v1/teleop`` 的 ``mode``（取值 ``absolute`` / ``delta``，缺省 ``absolute``）：``absolute``
  把主臂绝对位姿直连从臂 target（示教采集）；``delta`` 为**人工接管**——以接管瞬间的主 / 从
  位姿为锚点，只把主臂**增量**叠加到从臂 target（从臂不突变）。只发 ``{enabled}`` 的调用方
  行为不变；robot-pipeline 侧语义见
  [robot-pipeline 遥操作](../../../wiki/design/robot_pipeline_teleop.md)。
- ``/v1/execute`` / ``/v1/rollout`` 的 ``layout``（缺省 ``joint+gripper``，兼容既有公开交错
  动作向量）：每臂块内的**段序列**，段名用 ``+`` 连接、**书写顺序即块内顺序**
  （``joint`` / ``pose`` / ``pose_delta`` / ``gripper`` / ``joint+gripper`` / ``pose+gripper`` …）；
  约束是「**至多一个值段** + 可选 ``gripper``」；未知 / 未声明的 layout → 422（附可用清单）。
  纯关节下发须显式使用 ``layout="joint"``；位姿布局由机器人侧解算，失败 → 422 且不改既有目标。
- ``arms``（缺省 = 机器人**全部臂**）：**作用域**——给定时只写这些臂，其余臂目标**原样保留**；
  缺省时 ``action`` 的维度按全部臂算（edge adapter 会先把未启用臂用 ``HOME`` 填成全部臂）。
- **位姿增量叠在目标上**：``pose_delta`` 的基准是机器人自己的**关节段目标**（不是实测位姿），
  避免把跟踪误差累积进后续目标。
"""

from __future__ import annotations

# ---- 端点路径 ----
PATH_DISCOVER = "/v1/discover"  # 机器人进程自描述探活（不初始化；声明支持的 adapter 类型）
PATH_HEALTH = "/v1/health"  # 健康检查
PATH_CAMERAS = "/v1/cameras"  # 相机静态元数据
PATH_RESET = "/v1/reset"  # 程序复位到 home
PATH_EXECUTE = "/v1/execute"  # 直接下发 raw 动作
PATH_ROLLOUT = "/v1/rollout"  # 推理闭环：模型 action（按 layout / arms 下发）
PATH_SUGGEST_GRASP_POSE = "/v1/poses/grasp"  # 只读：给 xyz 选 IK 可达且关节裕量高的位姿
PATH_TELEOP = "/v1/teleop"  # 设置遥操作（enabled=true 遥操作 / false 程控；mode 可选）
PATH_SAFE_STOP = "/v1/safe_stop"  # 安全停止（软停：停发指令并保持位姿，不断电）
PATH_TASK_STATUS = "/v1/task/status"  # 可选任务状态（成功判据 / 通用进度 + 任务详情）
PATH_CAPTURE_STATUS = "/v1/capture/status"  # 采集状态（运行位 / 元信息 / 数据目录 / recorder 诊断）
PATH_CAPTURE_SYNC = "/v1/capture/sync"  # 同步采集元信息到进程（保存数据时附加）
PATH_CAPTURE_START = "/v1/capture/start"  # 开始一轮采集（episode 开始）
PATH_CAPTURE_END = "/v1/capture/end"  # 结束一轮采集（episode 结束）
PATH_CAPTURE_CANCEL = "/v1/capture/cancel"  # 取消尚未封闭的当前采集（停止并丢弃本轮文件）

# ---- 请求 body 字段 ----
FIELD_ACTION = "action"  # execute / rollout：动作数据（按 layout 的段序逐臂块拼接）
FIELD_ACTIONS = "actions"  # execute / rollout：executor 异构动作组（与 legacy action 互斥）
FIELD_EXECUTOR = "executor"  # actions[]：执行器名（当前 arm/<name>；base 预留）
FIELD_VALUES = "values"  # actions[]：按该 executor/layout 解释的动作值
FIELD_ARMS = "arms"  # 作用域：本次控制的臂名列表（其余臂保持原目标）
FIELD_LAYOUT = "layout"  # rollout / execute：下发布局（每臂块内的段序列，如 joint+gripper）
FIELD_ACTION_LAYOUTS = "action_layouts"  # robot：本机器人支持的 layout（name / per_arm / segments）
FIELD_STATE_ARMS = "state_arms"  # robot：物理臂序（arms 缺省时的块序）
FIELD_TELEOP_ENABLED = "enabled"  # teleop：是否启用遥操作（bool）
FIELD_TELEOP_MODE = "mode"  # teleop：遥操作映射模式（absolute | delta；缺省 absolute）
FIELD_TELEOP_FOLLOW_SPACE = "follow_space"  # teleop：joint | pose（缺省 joint）
FIELD_TELEOP_FOLLOW_AXES = "follow_axes"  # teleop pose：跟随轴子集（未列轴锁定）
FIELD_DATA_DIR = "data_dir"  # capture status：数据目录（SDK 进程自维护；edge 只收集 / 上传）
FIELD_HEAD_SKIP = "head_skip"  # capture status：首段静止帧等待进度（{"skipped": n}；null = 未等待）
FIELD_META = "meta"  # capture sync：采集元信息（dict，保存数据时附加）
FIELD_RECORDING = "recording"  # capture status：writer 阶段、逐流队列、丢帧与错误诊断

# ---- 响应 body 字段 ----
# ---- 相机静态元数据（``GET /v1/cameras``：深度 / 坐标查询用）-----------------
FIELD_CAMERAS = "cameras"  # cameras：相机元数据列表
FIELD_FRAMES = "frames"  # cameras：标定外参产物原样（单点形状见 motrix_edge.geometry.FrameSet）
FIELD_WIDTH = "width"  # cameras：彩色图宽（像素）
FIELD_HEIGHT = "height"  # cameras：彩色图高（像素）
FIELD_INTRINSICS = "intrinsics"  # cameras：**彩色内参**（对齐后深度与彩图共用像素网格）
FIELD_FX = "fx"  # intrinsics：x 方向焦距（像素）
FIELD_FY = "fy"  # intrinsics：y 方向焦距（像素）
FIELD_CX = "cx"  # intrinsics：主点 x（像素）
FIELD_CY = "cy"  # intrinsics：主点 y（像素）
FIELD_DEPTH = "depth"  # cameras：深度能力段（null = 无深度）
FIELD_DEPTH_SCALE = "scale"  # cameras.depth：深度原始值 → 米的比例
FIELD_ALIGNED_TO_COLOR = "aligned_to_color"  # cameras.depth：深度是否已对齐彩图
FIELD_MOUNT = "mount"  # cameras：安装方式（fixed = 外参常数 / wrist = 随臂动）
FIELD_ARM = "arm"  # cameras：腕相机所属臂（fixed → null）
INTRINSICS_KEYS = (FIELD_FX, FIELD_FY, FIELD_CX, FIELD_CY)  # 内参字段顺序（单点）
VALUE_MOUNT_FIXED = "fixed"
VALUE_MOUNT_WRIST = "wrist"

# ---- 深度查询回执（``GET /v1/depth``）----------------------------------------
FIELD_FRAME = "frame"  # 坐标所在帧名（world）
FIELD_WORLD = "world"  # 统一 world 帧的物理别名（= 左臂基座）
FIELD_XYZ_CAMERA = "xyz_camera"  # 相机光学系坐标（米）
FIELD_XYZ_WORLD = "xyz_world"  # 统一 world 帧坐标（米）

FIELD_STATUS = "status"  # 指令是否被接受（accepted）
FIELD_OK = "ok"  # health：是否健康
FIELD_DETAIL = "detail"  # health：详情
FIELD_CONTROL_HZ = "control_hz"  # health：名义控制频率（robot env 控制线程 HZ，Hz）
FIELD_MEASURED_HZ = "measured_hz"  # health：实测控制线程帧率（最近窗口，Hz）
FIELD_STREAMS = "streams"  # health：机械臂/预览/逐相机的目标与实测频率、错误诊断
FIELD_ROBOT = "robot"  # discover：机器人自描述块
FIELD_NAME = "name"  # robot：名称（展示）
FIELD_TYPE = "type"  # robot：adapter 类型（entry point 名，用于实例化）
FIELD_SUPPORTED_ADAPTERS = "supported_adapters"  # robot：声明支持的 adapter 类型
FIELD_ROBOT_MODEL_ID = "robot_model_id"  # connect / robot：机器人型号
FIELD_ROBOT_MODEL_VERSION = "robot_model_version"  # robot：机器人型号版本
FIELD_POSE_FRAME = "pose_frame"  # robot：位姿动作 / 观测的原点坐标系（flange / tcp）
FIELD_TCP_OFFSET = "tcp_offset"  # robot：TCP 在法兰系下的平移（米，逐臂）；非 TCP → null
FIELD_ACTION_DIM = "action_dim"  # robot：公开组合动作向量维度（兼容字段，如双臂 14）
FIELD_ACTION_DIMS = "action_dims"  # robot：各动作段维度（如 joint/joint_delta/pose/pose_delta=12, gripper=2）
FIELD_OBSERVATION_KEYS = "observation_keys"  # robot：观测键布局（含 observations/images/<cam>）
FIELD_CONTROLLERS = "controllers"  # robot：控制器列表
FIELD_SENSORS = "sensors"  # robot：传感器列表
FIELD_CAPABILITIES = "capabilities"  # robot：能力 dict（capture / execute / streaming）
FIELD_ENDPOINT = "endpoint"  # robot：SDK HTTP 指令地址
FIELD_SHM_NAME = "shm_name"  # robot：观测共享内存通道名
FIELD_RUNNING = "running"  # discover / capture status / robot：是否运行（语义随端点：进程运行 / 采集进行中）

# ---- 状态值 ----
VALUE_STATUS_ACCEPTED = "accepted"

# robot 同步运动命令的回执等待上限；须短于 adapter HTTP timeout，给 504 响应留传输余量。
MOTION_REPLY_TIMEOUT = 2.0

# ---- teleop 模式取值（robot 层同名常量在 robot-pipeline 的 BaseRobot.TELEOP_MODES）----
VALUE_TELEOP_MODE_ABSOLUTE = "absolute"  # 主臂绝对位姿直连从臂 target（示教采集）
VALUE_TELEOP_MODE_DELTA = "delta"  # 人工接管：锚点增量（target = slave_ref + 主臂增量）
TELEOP_MODES = (VALUE_TELEOP_MODE_ABSOLUTE, VALUE_TELEOP_MODE_DELTA)
DEFAULT_TELEOP_MODE = VALUE_TELEOP_MODE_ABSOLUTE  # 不传 mode 时保持旧行为
VALUE_TELEOP_FOLLOW_JOINT = "joint"
VALUE_TELEOP_FOLLOW_POSE = "pose"
TELEOP_FOLLOW_SPACES = (VALUE_TELEOP_FOLLOW_JOINT, VALUE_TELEOP_FOLLOW_POSE)
TELEOP_POSE_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
DEFAULT_TELEOP_FOLLOW_SPACE = VALUE_TELEOP_FOLLOW_JOINT

# ---- 公共布局 wire 词表（Edge adapter 与外部 SDK 共用）-----------------------
VALUE_LAYOUT_SEPARATOR = "+"
VALUE_LAYOUT_JOINT_GRIPPER = "joint+gripper"  # 关节 + 夹爪（与 observations/qpos 的每臂块同构）

__all__ = [
    "DEFAULT_TELEOP_MODE",
    "FIELD_ACTION",
    "FIELD_ACTIONS",
    "FIELD_ACTION_DIM",
    "FIELD_ACTION_DIMS",
    "FIELD_ACTION_LAYOUTS",
    "FIELD_ALIGNED_TO_COLOR",
    "FIELD_ARM",
    "FIELD_ARMS",
    "FIELD_CAMERAS",
    "FIELD_CAPABILITIES",
    "FIELD_CONTROL_HZ",
    "FIELD_CONTROLLERS",
    "FIELD_CX",
    "FIELD_CY",
    "FIELD_DATA_DIR",
    "FIELD_DEPTH",
    "FIELD_DEPTH_SCALE",
    "FIELD_DETAIL",
    "FIELD_ENDPOINT",
    "FIELD_EXECUTOR",
    "FIELD_FRAME",
    "FIELD_FRAMES",
    "FIELD_FX",
    "FIELD_FY",
    "FIELD_HEAD_SKIP",
    "FIELD_HEIGHT",
    "FIELD_INTRINSICS",
    "FIELD_LAYOUT",
    "FIELD_MEASURED_HZ",
    "FIELD_MOUNT",
    "FIELD_META",
    "FIELD_NAME",
    "FIELD_OBSERVATION_KEYS",
    "FIELD_OK",
    "FIELD_POSE_FRAME",
    "FIELD_RECORDING",
    "FIELD_ROBOT",
    "FIELD_ROBOT_MODEL_ID",
    "FIELD_ROBOT_MODEL_VERSION",
    "FIELD_RUNNING",
    "FIELD_SENSORS",
    "FIELD_SHM_NAME",
    "FIELD_STATE_ARMS",
    "FIELD_STATUS",
    "FIELD_STREAMS",
    "FIELD_SUPPORTED_ADAPTERS",
    "FIELD_TELEOP_ENABLED",
    "FIELD_TELEOP_MODE",
    "FIELD_TCP_OFFSET",
    "FIELD_TYPE",
    "FIELD_VALUES",
    "FIELD_WIDTH",
    "FIELD_WORLD",
    "FIELD_XYZ_CAMERA",
    "FIELD_XYZ_WORLD",
    "INTRINSICS_KEYS",
    "MOTION_REPLY_TIMEOUT",
    "PATH_CAPTURE_CANCEL",
    "PATH_CAPTURE_END",
    "PATH_CAPTURE_START",
    "PATH_CAPTURE_STATUS",
    "PATH_CAPTURE_SYNC",
    "PATH_CAMERAS",
    "PATH_DISCOVER",
    "PATH_EXECUTE",
    "PATH_HEALTH",
    "PATH_RESET",
    "PATH_ROLLOUT",
    "PATH_SAFE_STOP",
    "PATH_TASK_STATUS",
    "PATH_TELEOP",
    "TELEOP_MODES",
    "VALUE_LAYOUT_JOINT_GRIPPER",
    "VALUE_LAYOUT_SEPARATOR",
    "VALUE_MOUNT_FIXED",
    "VALUE_MOUNT_WRIST",
    "VALUE_STATUS_ACCEPTED",
    "VALUE_TELEOP_MODE_ABSOLUTE",
    "VALUE_TELEOP_MODE_DELTA",
]
