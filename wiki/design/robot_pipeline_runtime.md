# robot-pipeline 运行时（控制 / 观测双线程）

## 摘要

robot-pipeline（仓库根 `robot-pipeline/`，独立 uv 子项目）在 robot server 进程内由 `BaseEnv`
驱动机器人：**机械臂控制与相机观测跑在两条独立线程**，相机或磁盘卡顿只让观测丢帧，不会拖慢
机械臂的限速步进。本文只描述 env / robot 这一层运行时；项目结构、硬件接入与 /v1 契约见
[robot-pipeline README](../../robot-pipeline/README.md) 与 [机器人适配器（adapter）](./motrix_edge_adapter.md)。

## 目标与约束

-   **控制节拍必须稳定**：机型只配置 `robot.max_joint_speed_rad_s`；运行时按实际 `control_hz`
    换算内部每拍最大增量。掉拍会让机械臂运动不连续。
    相机取帧（RealSense `wait_for_frames` 最长 5s、V4L2 `select` 0.2s）与 MCAP 落盘都可能阻塞。
-   **观测 = 最近一拍机械臂状态 + 本拍相机帧**：采集 / 推理需要「下发命令时的 qpos + action +
    画面」，而两部分分处两线程（见「观测组装」），时刻最多差一个控制周期（`1/HZ` ≈ 33ms）。
-   **每个硬件组件单写者**：控制器 SDK、collector 都不是线程安全的，写者必须唯一。
-   **不新增 edge 侧契约**：观测键、health 字段继续复用 `motrix_edge.adapter` 的单点定义。

## 默认多流录制

episode 录制与观测发布解耦。控制线程产生状态事件，观测线程产生图像事件；两者只做非阻塞入队，
专用 writer 线程是 MCAP 后端的唯一调用者。state 与 image 使用独立有界队列，队列满时丢弃本流的
新事件并分类计数，不用阻塞机器人控制或相机预览。

`observations/qpos` 与 `action` 是两条流但**同频成对**：状态线程每拍采样反馈（qpos / 力矩 / 位姿）时，
同时记录**当前生效命令**（最近一次成功下发的限速 command；控制拍之间零阶保持，尚未下发过命令时
回退初始位姿，保证每个状态拍都恰好一条 action），两条流同为 `STATE_HZ`（`streams.follower_state_hz`，
默认 100Hz）、共用同一拍时间戳，可直接配对。
目标值继续存在于共享内存实时观测，但不再冒充采集 action。逐相机 worker
各自独占一个 sensor，按 `streams.cameras.profiles.<name>.read_hz` 取帧并写入对应 image 队列；观测线程
只组合最新缓存，不再次访问相机。

录制会话边界固定为：打开 writer → 开放事件准入 → capture end 关闭准入 → 排空已接收事件 → 写
footer 与 JSON。capture cancel 关闭准入、丢弃排队事件并删除本轮文件。JSON 只记录 MCAP 无法
反推的逐流 `dropped`；各 topic accepted 数由 MCAP summary 统计，writer phase / 错误仍由 HTTP
capture 运行契约提供。

运行时只有 `BaseEnv` 一套实现。未配置 `streams.enabled` 时仍使用同一 recorder 和 action 语义，只是
沿用控制线程内状态采样与观测线程统一取相机；启用后控制、状态、逐相机和观测各自按配置调度。双臂
Piper 的唯一机型配置 `dual_piper.yml` 与 `dual_alicia_piper.yml` 默认启用多频调度；三路彩色硬件
流与应用读取 / 落盘均为 30Hz。深度能力保留但默认关闭，需要时由现场显式开启；深度只进入
实时观测，不写入 MCAP。其它机型仍按各自配置决定是否启用。

## 拓扑

```mermaid
flowchart LR
    H["HTTP 线程（server handler）<br/>只入队 / 只读缓存"] -->|运动指令| Q1["commands 队列"]
    H -->|采集指令| Q2["capture_commands 队列"]
    H -->|只读| OBS[("env.observation")]
    subgraph ENV["BaseEnv 双线程"]
        Q1 --> C["控制线程 HZ（默认 30Hz）"]
        Q2 --> OB["观测线程 OBS_HZ（默认 10Hz）"]
    end
    C -->|"step() / sample_state()"| R["BaseRobot（控制器 + 传感器）"]
    OB -->|"build_observation()"| R
    OB -->|"on_frame(observation)"| PUB["server：写观测共享内存"]
    OB -->|"collect()"| COL["collector：MCAP 流式落盘"]
```

-   **HTTP 线程**（server handler）只做两件事：把指令入队、读 env 缓存（`observe()` / `health()` /
    `capture_status()`），不直接碰 robot 与 collector。
-   **控制线程**：消费运动指令 → `robot.step()` 限速接近 target → `robot.sample_state()` 采样机械臂状态。
-   **观测线程**：消费采集指令 → `robot.build_observation()`（缓存状态 + 本拍相机帧）→ 帧钩子
    `on_frame`（server 据此发布共享内存）→ 采集落盘。

## 双臂 Piper 机型的一致性

`dual_piper` 与 `dual_alicia_piper` 使用同一套 Piper 执行臂行为：关节 / 夹爪下发（含夹爪死区）、
FK / IK、TCP 位姿、遥操作目标和标准观测均以 `DualPiperRobot` 为单点；Alicia 机型继承该实现，
只定制主手装配与连接。两者通过相同 env / collector 产出同布局的 MCAP 与 JSON 元信息。

硬件差异仅限主手：Alicia 主手走串口及其 SDK 关节映射，Piper 主手走 CAN leader；
两种机型均使用三路 RealSense，相机与深度能力完全一致。Alicia 的主手读数已映射到 Piper 关节空间，
共用的位姿跟随表示映射后的 Piper FK，不表示 Alicia 主手的物理末端位姿。

两份机型配置的执行、TCP、遥操作与采集参数保持一致，身份、保存目录、主手端口按
机型保留。现场主从零位、TCP 长度及逐臂重力标定通过机器档案覆盖；已存在的运行目录整份配置
优先于包内示例，部署时需同步这些参数。

## 线程职责

| 线程     | 频率                | 唯一写者                                          | 消费队列           | 每拍动作                                                        |
| -------- | ------------------- | ------------------------------------------------- | ------------------ | --------------------------------------------------------------- |
| 控制线程 | `HZ`（30Hz）        | 机器人控制器 / `*_command` / `*_target`           | `commands`         | 运动指令 → `step()`（限速插值 + 下发）                          |
| 状态线程 | `STATE_HZ`（100Hz） | `motion_state` / `seq` / 采集 state + action 事件 | —                  | `sample_state()` → 发布 qpos（+ 位姿 / 力矩）与**同拍生效命令** |
| 观测线程 | `OBS_HZ`（10Hz）    | collector / `observation`                         | `capture_commands` | 采集指令 → `build_observation()` → 发布 → 落盘                  |

`streams.enabled=false`（单循环）时没有独立状态线程：控制线程每轮先 `sample_state()` 再 `step()`，
状态采样频率等于 `HZ`；`multirate`（两台双臂机型默认）才有 100Hz 状态线程与 30Hz 控制拍的分工。

指令分类固定：`robot_reset` / `robot_execute` / `robot_rollout` / `robot_safe_stop` /
`robot_set_teleop` 入 `commands`；`robot_capture_start` / `robot_capture_end` / `robot_capture_cancel` /
`robot_capture_sync` 入 `capture_commands`。两条队列各自只有一个消费者线程，FIFO 只保证
**队列内**顺序（`capture sync` 先于 `capture end` 生效）；**跨队列顺序不保证**，见下。

控制线程每拍**取空** `commands`：同一拍内多条运动指令按序应用后只 `step()` 一次，表现为
「最新目标优先」——中间目标不各占一拍（限速仍由 `step()` 统一约束）。观测线程同理取空
`capture_commands`，而 `capturing` 在该拍**开头**统一应用，故采集起止的**落点**决定产出：

-   **同一拍**内 drain 到 `capture start` + `capture end`（`capturing` 先真后假、`_episode_open`
    从未置位）→ **不产出任何文件**（静默丢弃，连空 episode 都没有）；
-   **相邻两拍**各自生效 → **只含 1 帧**的 episode（start 那拍记 1 帧，end 在下一拍开头生效并在该拍末尾收尾）。
-   `capture cancel` 与 `capture end` 一样在观测线程生效；若本轮已经打开 MCAP，则关闭 writer 后
    删除该 MCAP 且不生成同名 JSON，尚未开文件时只复位本轮状态。重复取消幂等。

### 跨队列顺序（有意弱化）

采集指令在**观测拍**生效（≤ 1/`OBS_HZ`，默认 ≈ 100ms），运动指令在**控制拍**生效（≤ 1/`HZ`，
默认 ≈ 33ms）——两类指令的相对顺序**没有保证**：同一批下发的 `capture start` 可能**晚于**
`execute` 生效，于是 episode 首尾最多 ~0.1s 的运动不落盘（单队列旧实现下窗口 ~33ms 且严格
有序）。

这是**有意**的取舍：采集落盘必须跟着观测拍走（`collector` 的单写者 = 观测线程），才能让相机 /
磁盘卡顿不拖慢机械臂节拍（见「目标与约束」）。

**当前范围只支持外部驱动采集**：调用方是人在 console / HTTP 上点击 `capture start` / `capture end`，
与后续动作的间隔远大于 100ms，实际影响可忽略；env **不在控制流程内自行启动采集**，故 `capture start`
与动作的相对顺序不需要强保证。后续若要支持「**在控制流程中启动采集**」（程序化：`capture start`
后立即下发动作），**必须先解决这个同步点**——可选方向：把采集开关归拢到控制线程消费，或由调用方
等待开关生效（如 `/v1/capture/start` 同步等生效后再回执）之后才下发动作。

## 观测组装（单点定义在 BaseRobot）

`BaseRobot` 持有原始观测键常量（`KEY_JOINT` / `KEY_GRIPPER` / `KEY_POSE` / 对应 `*_ACTION`）与两个**取数
钩子**（子类实现，返回原始数据；相机帧附带采样时间戳）：

| 钩子                       | 实现方       | 取数内容                                                     | 所属线程 |
| -------------------------- | ------------ | ------------------------------------------------------------ | -------- |
| `get_observation_joint()`  | 各机器人子类 | 控制器读出的扁平绝对关节角                                   | 控制线程 |
| `get_observation_frames()` | 各机器人子类 | 各相机**本拍**帧（顺序 = `IMAGE_NAMES`；彩色恒有，深度可选） | 观测线程 |

在钩子之上，`BaseRobot` 提供按线程划分的入口：

-   `sample_state()`（控制线程）：分别读取 joint / gripper，并附上各自 target（原始键为
    `joint_action` / `gripper_action`）及同拍 `joint_error` / `gripper_error`（目标减实测），
    `seq` 自增，结果**缓存**进 `motion_state`；机器人提供位姿时
    同拍计算 `pose` / `pose_action`。此处不组装 qpos / action。
-   `capture_frames()`（观测线程）：调 `get_observation_frames()`，组装为
    `observations/images/<cam_name>`（恒有）与 `observations/depth/<cam_name>`（仅**生效的
    深度相机**且本拍确实拿到深度时）——深度与彩色**同拍同源**（同一次取帧，见
    [深度观测](./robot_pipeline_depth.md)）。彩色帧在内存中统一为 **RGB uint8 原始数组**
    （RealSense 原生 bgr8 直出，不在 sensor / robot 层预编码）；JPEG 只在 MCAP 落盘时由
    collector 编码一次——预编码会让观测线程每拍白跑一遍编码 + 解码，且多一代画质损失。
-   `build_observation()`（观测线程）：`motion_state` + 本拍相机帧，并写入帧时刻 `timestamp`
    （**本线程打点**，观测拍取帧之前）；`motion_state` 为空（控制线程尚未采到第一拍）时返回
    `None`，该拍不出观测，下一拍重试。
-   `get_observation()`（单线程脚本 / 调试）：`sample_state()` + `capture_frames()` 现场取整帧
    （同样在取帧前打点 `timestamp`）。

⚠️ 相机取帧会阻塞，**控制线程不得调用取相机的方法**（`capture_frames` / `get_observation` /
`build_observation`）；机械臂读取只在控制线程，观测线程只读 `motion_state` 快照。

### 逐话题采样时间

RealSense 启动时对支持的 sensor 开启 SDK `global_time_enabled`，彩色 / 深度分别读取原始帧的
`get_timestamp()`，在空间对齐、编解码之前保留时间。`global_time` 是映射到 Unix 主机时钟的
硬件帧时间（读出 / 传输起点，并非曝光中点），`system_time` 是 SDK 主机到达时间，两者均可用于
MCAP。仍为 `hardware_clock` 或时间不可用时回退取帧前的 `time.time_ns()`，禁止将设备启动以来的
相对时间直接写为 Unix 时间。SDK 毫秒浮点值转换为整数纳秒并不提高硬件的实际精度。
[SDK 时间定义](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/hpp/rs_frame.hpp)
区分硬件帧时间、曝光中点 `sensor_timestamp` 和曝光时长 `actual_exposure`；
原始帧时间、时钟域及可用曝光元数据随 `timestamp_metadata` 保留在观测中（不新增 MCAP 话题）。

其他 sensor 在取帧前记录 Unix 纳秒 `timestamp_ns`；RealSense 的逐流时间额外通过
`timestamps_ns`（color / depth）传递。关节状态在控制线程读取 joint / gripper 之前打点，
目标向量在读取 target 前另行打点；FK 派生位姿沿用对应状态 / 目标的时间。
关节时间表示主机采样调用起点，不是编码器硬件时间。

标准观测额外携带 `timestamps_ns`，键为完整观测 / 话题名（如 `observations/qpos`、`action`、
`observations/images/cam_head`），值为整数纳秒。组装与图像编解码保持这些时间不变；运动状态与相机
时间映射合并到同一份观测，不改原有数值 / 图像布局。旧的帧级 `timestamp` 仅保留兼容用途。

MCAP 每条消息的 `log_time` 和 `publish_time` 使用本话题的采样时间，图片 `header.stamp` 与之
完全一致；不重新打点、不把不同话题强制对齐。旧调用方缺少某话题时间时才回退帧级 `timestamp`，
再缺则回退写入时墙钟。显式提供的非法纳秒时间直接拒绝。episode 时长取已写话题时间的最大值减最小值。
共享内存布局与深度不落 MCAP 的约定不变；本次逐话题时间用于机器人侧采集链路。

## 采集观测（`observations/qpos` / `pose` / `pose_action`）+ 目标向量 `action`

观测**常驻、与动作空间无关**（下发绝对或 `*_delta` 动作都不会改变观测的
键与语义）：

-   `observations/qpos`：**状态向量**（每臂「值 + 夹爪」交错；值当前是关节角）——数采 / VLA 要的
    就是它；**夹爪是每臂块末位，不再单独成键**（逐维含义见采集 JSON 的 `state_space` / `state_dims`）；
-   `observations/qpos_err`：机器人按同拍 `action - qpos` 生成的目标跟踪误差，与 qpos 同维同布局；
    经共享内存提供给 Edge 推理，但不改变现有 MCAP 落盘 schema；
-   `action`：**目标向量**（同维同布局：每臂「关节目标 + 夹爪目标」；无指令时回退状态）；
-   `observations/pose`：**实测末端位姿**（每臂 6 维 `xyz + rpy`，米 / 弧度，**不交错**）——由**同一帧关节角**
    正解；
-   `observations/pose_action`：**目标位姿** = `FK(关节段目标)`（同一套正解、同一拍）——增量动作
    （`pose_delta`）的解算结果靠它对上位可见（`settle` 判到位拿它当参考），「目标 − 实测」即当前
    稳态误差。
    机器人用 **`POSE_DIM_PER_ARM`** 声明：0 = 不提供（这两个键都不出现、共享内存不占对应区），> 0 = 提供
    （`_ShmPublisher` 创建写者时传 `pose_dim` / `pose_target_dim`，区域顺序
    `qpos | qpos_err | action | pose | pose_target | images | depths`；共享内存内部沿用 `pose_target` 字段名）。

-   **每臂 6 维** `xyz + rpy`，扁平顺序与 qpos 的臂布局一致（对齐 Edge 侧适配器的
    `ACTION_DIM_PER_ARM = {"joint": 6, "pose": 6, "gripper": 1}` 与 `_select_arm_segments`）；
-   **test_robot**（虚拟）无真实运动学：用固定可逆映射 `POSE_MAP`（对角：`x←j1 y←j2 z←j3
rx←j4 ry←j5 rz←j6`，平移 0.2 m/rad）从**同一拍 qpos** 派生——「关节动 → EEF 跟着动」，
    预览与笛卡尔闭环都可解释；- **dual_piper（真机，已实现）**：`POSE_DIM_PER_ARM = 6`，`pose_dim()` 根据双臂推导为 12；
    `get_observation_pose(joint=None)` 用**同一拍关节角**经
    `robot/kinematics` 的正解解算（米 / 弧度，与 edge 契约同量纲同约定）——**与位姿目标的解算共用
    同一个运动学模型**，所以「读到的位姿」与「下发的位姿目标」同系可直接比对；底层硬件依赖
    只剩关节读写与 MIT 关节控制。SDK 法兰位姿（`get_flange_pose()`）**不在运行时链路**，只在现场
    标定时读取对照（见 [位姿动作](./robot_pipeline_cartesian.md)）；
-   **读取失败 → 写 NaN**（而不是 `None`）：写者的 `pose=None` 语义是「本帧保持旧值」，那会让
    下游把陈旧位姿当真值；NaN 写进位姿区后 edge 侧的量纲/有限性防护会**丢弃该帧位姿**，
    下游看到的是「声明了但本拍不可用」而不是「一个错的真值」（同原因只告警一条）；
-   **组装单点** `BaseRobot.standard_observation()`：共享内存发布（`_ShmPublisher.publish`）与采集落盘
    （`ActMcapCollector.collect`）消费的是**同一份**契约观测——融合向量 + 位姿 + 本拍图像 +
    `timestamp` + `seq`，由 robot 层一次组装，env 观测线程一拍算好同时喂给两方（server 只发布、
    collector 只落盘）。⚠️ 谁都不要再自己拼一份：曾经融合只在 server 层做过、且不回写观测，
    采集器就拿到原始 `joint` / `gripper` → 每拍 `KeyError: 'observations/qpos'`、episode 0 帧。
-   采集（`ActMcapCollector`）落 `observations/qpos`（**状态向量** = 每臂「值 + 夹爪」）+ `action`
    （**目标向量**，同维同布局）+ 相机 topic，**位姿不入 mcap**（数据集格式未定，暂不扩 schema）；
    每轮 mcap 的同名 JSON 里只写一份 `vector_layout`（`space` + 逐维
    `{index, arm, kind, name}`）——状态与动作固定同维同布局，下游按 `kind` 解释每个下标。

## 位姿动作下发：不经 `move_p`

`pose` 是**动作语义**而非控制模式：机器人收到每臂 `xyz + rpy`（夹爪是另一个独立空间，另发一条）后，
先由 `robot/kinematics` 的求解器解算成关节目标，之后与关节动作**走同一条通路**（`joint_target`
限速插值 → MIT 位置环）。求解器、坐标系约定、失败语义见
[robot-pipeline 位姿动作](./robot_pipeline_cartesian.md)。

**为什么不用 `move_p`**（SDK 约束，与实现选择无关）：

-   piper SDK 的 `move_mit` / `move_j` / `move_p` 是**互斥的运动模式**，且默认“自动切模式”
    （`_maybe_set_motion_mode`）——两套指令交替下发会**每帧互切运动模式**，30Hz 的力矩环会把
    位姿目标冲掉；
-   引入「单一控制模式」等于给机械臂加第二套控制通路（模式切换 + 切换时锚定状态），复杂度与
    现场风险都高于「一次 IK + 单一路径」；
-   故笛卡尔目标**一帧都不进 `move_p`**：解算完成后，控制层看到的始终只有关节目标。

## 采集：帧头跳过（只对遥操作录制）

`POST /v1/capture/start` 之后，若此刻**遥操作开着**（示教 `robot teach` 或接管 `robot takeover`，
不分模式），env 会先武装一道闸门：主臂读数相对 **capture 开始那一拍**未超过阈值
（`collector.skip_until_motion.joint_eps` / `gripper_eps`）→ **本拍不记录、也不开 episode**
（文件在首帧真正要记录时才创建）；出现一次有效移动后开始记录，此后微小位移照常记录。

-   基准 = `BaseRobot.teleop_master_sample()`（控制线程每拍刷新的「最近一次成功主臂读数」，与
    下发 target 同源），判定 = `max|Δ关节|` 与 `max|Δ夹爪|` 任一超阈值；
-   主臂此刻读不到（未开启遥操作 / 主臂还没读到）→ **不武装**：宁可按原行为记录，也不静默丢帧；
-   等主臂期间遥操作被关掉（人员交回模型）→ 闸门立即解锁并开始记录，避免整轮空等；
-   整轮都没出现有效移动 → **不产出文件**（与「同一拍 drain 到 start + end」一致），并记 WARNING；
-   跳过只作用于**本轮帧头**：下一轮 `capture start` 重新武装（各自跳过自己的静止开头）；
-   可观测：日志 + `GET /v1/capture/status` 的 `head_skip`（`{"skipped": n}`；`null` = 未在跳过）。

## 频率与诊断

### 从臂电机状态流

Piper 执行臂以 SDK 高速 motor state 作为关节反馈的单一来源：按臂一次聚合六个关节的
`position / velocity / torque`，其中 position 进入 `observations/qpos`；其余两项分别写入
`observations/joint_velocity`（rad/s）和 `observations/torque`
（N·m）。这些逐关节 topic 的臂顺序与 qpos 一致但**不含夹爪**，不能混入 qpos，否则会破坏
qpos/action 同维契约。

`streams.torque.enabled` 缺省为 `true`，控制两个附加 motor-state topic 是否发布；无论开关状态，
qpos 都取 motor state 的 position，不再读取或回退到 SDK 聚合 joint feedback。任一执行臂 motor state
缺失或字段非法时整条状态拍失败，留给状态线程的既有错误处理重试。三个信号来自同一份缓存快照，
均跟随 `follower_state_hz`，并与 qpos 共用源时间戳和 `sample_seq`。

-   **频率**：`HZ`（控制线程，默认 30Hz）、`STATE_HZ`（状态线程 / 采集 state+action，`streams.follower_state_hz`，默认 100Hz）
    与 `OBS_HZ`（观测线程，默认 10Hz）相互独立；
    `OBS_HZ` 是**真实取观测的频率**（取帧 + 发布 + 落盘），低一档是**有意**的——相机取帧 +
    MCAP 落盘成本远高于机械臂步进，观测 10Hz 足够，机械臂仍按 30Hz 稳定步进。`OBS_SLOW_FRAME_S`（0.5s）为观测慢帧告警阈值。
-   **实测频率**：`measured_hz` = 控制线程最近 30 拍平均周期倒推；相机 / 落盘卡顿不影响它。
    `measured_observe_hz` = 观测线程实测频率，仅用于慢帧告警文案。
    窗口由各自线程追加、由 HTTP 线程（`/v1/health`）读取，**不额外加锁**：纯统计量，最坏读到
    相邻两拍混算的平均值（差 < 1 拍）。
-   **慢帧告警**：观测拍耗时超过 `OBS_SLOW_FRAME_S` 时 `WARNING` 一条（最多每秒一条），带上耗时与
    当时观测实测频率，用于区分"相机卡顿"与"控制出问题"。
-   **ready 语义**：`health.ready` 要求机器人就绪、两线程存活、无指令执行错误；相机单帧异常只记日志，
    不置 `ready=False`（避免相机抖动把 Edge 打成 ERROR）。

## 停机与安全停止

-   `stop()`：置运行位为假 → join 控制线程（2s）→ join 观测线程（6s，可能正阻塞在相机取帧，
    最长 5s）→ `robot.disconnect()`。超时未退出的线程是 daemon，随进程退出。
-   `safe_stop` 语义不变：清空 `joint_target` / `gripper_target`，`step()` 不再下发；线程与观测继续运行。
-   **采集落盘边界**：`capture start/end/cancel` 都在观测拍**开头**（`_drain_capture_commands()`）生效，
    `capture end` 使**本拍** `capturing=False` → **本拍帧不写入**，末尾 `_update_capture()` 才
    调用 `finish()`（写 footer + 元信息 JSON）；相机卡顿时 episode 落盘相应延后。与运动指令的
    相对顺序不保证，见「跨队列顺序（有意弱化）」；`capture cancel` 则关闭并删除已打开的本轮文件，
    不写元信息 JSON。

## 与 Edge 的交互

-   控制面：Edge adapter 经 `/v1/*` 调用 env 的 `robot_*` / `capture_*` 方法。运动指令先入控制队列，
    HTTP handler 等控制线程完成目标规划后回执（IK / 接管拒绝可准确映射为 422 / 409，超时为 504）；
    采集指令仍只入观测队列并立即返回。
-   观测面：共享内存由 server 在 `on_frame` 回调中发布，发布频率等于观测线程频率；env 不碰共享内存。
-   健康面：`/v1/health` 的 `control_hz` / `measured_hz` 由 env 提供，字段契约单点定义在
    `motrix_edge.adapter.http_contract`。
