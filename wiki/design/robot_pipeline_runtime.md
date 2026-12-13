# robot-pipeline 运行时（多频采集与异步录制）

## 摘要

robot-pipeline（仓库根 `robot-pipeline/`，独立 uv 子项目）在 robot server 进程内由 `BaseEnv`
驱动机器人。运行时把主臂目标读取、控制状态拍、每路相机读取、预览组装与磁盘写入分层调度；相机
或磁盘抖动不会占住机械臂控制循环。本文只描述 env / robot 这一层运行时；项目结构、硬件接入与 /v1 契约见
[robot-pipeline README](../../robot-pipeline/README.md) 与 [机器人适配器（adapter）](./motrix_edge_adapter.md)。

## 目标与约束

-   **控制节拍必须稳定**：`step_rad` 限速步进按固定频率下发，掉拍会让机械臂运动不连续。
    相机取帧（RealSense `wait_for_frames` 最长 5s、V4L2 `select` 0.2s）与 MCAP 落盘都可能阻塞。
-   **控制与状态同拍**：主臂只按 `leader_read_hz` 更新目标；控制 worker 以
    `control_hz` 对缓存目标限速推进，并在同一 worker 的状态拍紧接着读取从臂 qpos。刚成功下发的
    action 与 qpos 组成一个原子 state 事件；`follower_state_hz` 不得高于 `control_hz`。
-   **相机频率独立**：每路相机按自己的 `read_hz` 读取 raw RGB，并进入各自独立队列。预览观测只是
    最新缓存的组合，不决定录制频率。
-   **硬件访问边界明确**：控制器 SDK 只由控制 worker 访问；每路相机由自己的 worker 读取；collector
    的 episode 数据只由 recorder writer 写入；writer 不存活时的 metadata / cleanup 也必须经 recorder
    后端锁串行化。
-   **磁盘抖动有明确预算**：队列容量为 `ceil(频率 × buffer_seconds)`；队列满时只丢该流新到事件，
    不阻塞生产者，也不挤占其它相机容量。
-   **Edge 契约范围**：观测键、health 字段不变；采集状态新增 `head_skip` 诊断字段，
    见[遥操作录制的首段静止帧跳过](#遥操作录制的首段静止帧跳过)。

## 拓扑

```mermaid
flowchart LR
    H["HTTP 线程（server handler）<br/>运动指令入队并等待回执 / 只读缓存"] -->|运动指令| Q1["commands 队列"]
    H -->|采集指令| Q2["capture_commands 队列"]
    H -->|只读| OBS[("env.observation")]
    subgraph ENV["BaseEnv 多频运行时"]
        Q1 --> C["控制 worker control_hz<br/>低频主臂目标 → action/qpos"]
        Q2 --> OB["观测线程 OBS_HZ"]
        CAM["逐相机线程 read_hz"]
    end
    C -->|"step()"| R["BaseRobot（控制器 + 传感器）"]
    C -->|"状态采样"| R
    CAM -->|"相机取帧"| R
    C -->|"原子 state 事件"| SQ["state 有界队列"]
    CAM -->|"raw RGB"| IQ["逐相机有界队列"]
    SQ --> W["recorder writer"]
    IQ --> W
    W -->|"JPEG 编码 + 单线程写"| COL["collector：MCAP + JSON"]
    C --> CACHE["最新状态/图像缓存"]
    CAM --> CACHE
    CACHE --> OB
    OB -->|"on_frame(observation)"| PUB["server：写观测共享内存"]
```

-   **HTTP 线程**（server handler）把 `execute` / `rollout` 入队并等待控制线程同步回执（不直接碰
    robot），读取 env 缓存（`observe()` / `health()` / `capture_status()`）；其它控制指令仍只入队。
-   **多频控制 worker**：按 `leader_read_hz` 刷新遥操作目标，每个控制拍执行 `robot.step()`；到状态拍时
    把 qpos 与该拍实际 action 作为一个不可拆分事件更新
    缓存并送入 state 队列。
-   **逐相机线程**：每路 worker 独占一台相机，更新最新 raw RGB；录制开启时送入该相机队列。
-   **观测线程**：消费采集指令、管理 episode 生命周期，把最新状态与相机缓存组合成共享内存预览。
-   **writer 线程**：排空所有录制队列，按 `jpeg_quality` 编码图像并串行调用 collector。

## 线程职责

| 线程        | 频率                               | 独占资源 / 输出                                | 消费队列           | 每拍动作                                                           |
| ----------- | ---------------------------------- | ---------------------------------------------- | ------------------ | ------------------------------------------------------------------ |
| 控制 worker | `control_hz` / `follower_state_hz` | 控制器、实际 action、最新完整状态与 state 事件 | `commands`         | 低频刷新主臂目标 → `step()` → 到期则 `sample_state_event()` / 入队 |
| 每路相机    | 相机自己的 `read_hz`               | 对应相机读取与最新帧、该相机录制事件           | —                  | 取 raw RGB → 缓存 / 入队                                           |
| 观测线程    | `OBS_HZ`                           | 预览 `observation`、episode 生命周期           | `capture_commands` | 组合缓存 → `on_frame`                                              |
| writer 线程 | 尽快排空                           | collector、JPEG 编码、MCAP/JSON 文件           | 所有录制队列       | 公平轮询 → 编码/写入 → finish 或 cancel                            |

`streams` 在包内机型配置中显式声明；显式 `streams: null` 无效，只接受省略 `enabled` 或 `enabled: true`。调用方未提供 `cameras` 或写为 `cameras: {}` 时，
env 会按机器人声明生成 30 Hz 相机 profile，并进入同一运行时；不存在兼容回退。未配置 `observation_hz` 时，
有相机则预览频率取各路 `read_hz` 的最大值，无相机则取 `OBS_HZ`（10 Hz）；自动 profile 对应 30 Hz 预览。包内置的 dual Piper、
dual Alicia + Piper、single Piper（无相机）和 test robot 都走同一条多流路径。
无相机的自定义机型仍使用同一调度，但相机 profile 为空。
`streams`、`recording`、`motor`、`cameras` 和逐相机 profile 拒绝未知键及非映射值；`motor.enabled` 必须为布尔值，
相机尺寸与 `stream_fps` 必须为正整数，其余频率及 `recording.buffer_seconds` 必须为正数。
recorder 后端必须提供独立的 `collect_state()` / `collect_images()`；观测线程不直接写传感器事件。
无存活 writer 时的 `capture_sync` 仍由 recorder 在后端锁内串行更新 collector。

`step()` 先构造候选执行值，只有所有硬件下发调用成功后才提交公开 `action`；下发异常会清空
不可信执行缓存并使本拍观测失效。下一拍在刷新遥操作 target **之前**把硬件反馈读入局部控制
快照（不提前提交 `action`）；delta 接管用该快照建立锚点，保证不会回退到陈旧 target 或 home。

指令分类固定：`robot_reset` / `robot_execute` / `robot_rollout` / `robot_safe_stop` /
`robot_set_teleop` 入 `commands`；`robot_capture_start` / `robot_capture_end` /
`robot_capture_cancel` / `robot_capture_sync` 入 `capture_commands`。两条队列各自只有一个消费者线程，FIFO 只保证
**队列内**顺序（`capture sync` 先于 `capture end` 生效）；**跨队列顺序不保证**，见下。
正常停机时，观测线程退出后由 `stop()` 顺序接管并排空尚未生效的采集命令，确保已接受的 cancel / sync
不会被改写成默认 finish 或静默丢失；不会与观测线程并发消费。

控制线程每拍**取空** `commands`：同一拍内多条运动指令按序应用后只 `step()` 一次，表现为
「最新目标优先」——中间目标不各占一拍（限速仍由 `step()` 统一约束）。观测线程同理取空
`capture_commands`，而 `capturing` 在该拍**开头**统一应用：

-   **同一拍**内 drain 到 `capture start` + `capture end`（`capturing` 先真后假、`_episode_open`
    从未置位）→ **不产出任何文件**（连空 episode 都没有）；
-   相邻两拍分别生效的 start/end 之间，admission 分别接收状态与各相机 producer 的独立事件，
    数量由各流频率和实际调度决定，不等同于预览拍数；遥操作闸门等待期间 admission 保持关闭。

### 跨队列顺序（有意弱化）

采集指令在**观测拍**生效（≤ 1/`OBS_HZ`），运动指令在**控制拍**生效（≤ 1/`HZ`）——两类
指令的相对顺序**没有保证**：同一批下发的 `capture start` 可能晚于 `execute` 生效。

这是采集控制面的调度边界；数据面的状态、相机与 writer 都独立运行。`capture start/end/cancel`
由观测线程改变 recorder 生命周期；episode 数据只由 writer 写 collector，writer 不存活时的 metadata /
cleanup 则由 recorder 的后端锁串行化。传感器生产者不等待这些后端操作，磁盘卡顿不会拖慢机械臂控制
节拍。

**当前范围只支持外部驱动采集**：调用方是人在 console / HTTP 上点击 `capture start` / `capture end`；
env **不在控制流程内自行启动采集**，故 `capture start`
与动作的相对顺序不需要强保证。后续若要支持「**在控制流程中启动采集**」（程序化：`capture start`
后立即下发动作），**必须先解决这个同步点**——可选方向：把采集开关归拢到控制线程消费，或由调用方
等待开关生效（如 `/v1/capture/start` 同步等生效后再回执）之后才下发动作。

### 遥操作录制的首段静止帧跳过

`capture start` 生效时若遥操作已开启且已有成功主手读数，env 以该拍主手关节与夹爪为基准武装
运动闸门。在 `max|Δ关节|` 与 `max|Δ夹爪|` 均未超过
`collector.skip_until_motion.joint_eps` / `gripper_eps` 之前，recorder admission 保持关闭，
因此 state 与所有相机流都不入队、collector 也不创建 episode。主手有效读数越过阈值时锁存触发，
暂存随后到来的状态与相机帧；观测线程打开 recorder 后先送入暂存事件，避免两线程拍频差丢失动作起点。
暂存量按各流录制队列容量封顶；超出时保留首个移动事件与最近事件，并计入该流的
`*_buffer_overflow` 丢帧；采样失败另计入 `*_source_error`。
首次运动后、admission 打开前的采样失败也随暂存事件计入该轮丢帧。
本轮后续数据不再做静止过滤。
在途采样的 admission 交接遵循 [Episode 归属](#episode-归属)。

-   运动依据复用控制线程最近一次通过校验的主手读数；观测线程不额外访问硬件；
-   非遥操作录制、功能显式关闭或采集开始时尚无有效主手读数时，首拍立即打开 recorder；
-   等待期间遥操作关闭时立即解锁，避免 rollout 录制永久空等；
-   等待期间收到 end / cancel 或进程停机时不打开 collector，因此不产生空 MCAP / JSON；
-   每轮 start 重新取基准；`GET /v1/capture/status.head_skip` 在等待时返回
    `{"skipped": n}`（统计等待过的观测拍），
    否则为 `null`。上一轮 writer 收尾期间不计数。

## 观测组装（单点定义在 BaseRobot）

`BaseRobot` 持有观测键常量（`KEY_QPOS` / `CAMERA_PREFIX` / `KEY_TIMESTAMP`）与三个**取数
钩子**，具体契约如下：

| 钩子                          | 实现方                       | 取数内容                    | 所属线程             |
| ----------------------------- | ---------------------------- | --------------------------- | -------------------- |
| `get_observation_joint()`     | 各机器人子类                 | 控制器读出的扁平关节段      | 控制 worker 的状态拍 |
| `get_observation_gripper()`   | 基类通用实现或机器人子类     | 控制器读出的扁平夹爪段      | 控制 worker 的状态拍 |
| `get_observation_frame(name)` | 基类主机时间包装或机器人子类 | 指定相机 raw RGB 与源头时间 | 对应相机线程         |

带相机的机型必须声明 `INDEPENDENT_CAMERA_READS = True`，并实现 `get_observation_frame(name)`，
或由基类将 `get_observation_image(name)` 包装为带主机时间的逐相机帧。

在钩子之上，`BaseRobot` 提供按线程划分的入口：

-   正常控制 / 采样更新期间保留上一份完整 `motion_state`，观测线程仍可发布它；新快照完整构造后
    再一次性替换引用，避免控制与观测的固定相位反复撞上更新空窗。`sample_state()` /
    `sample_state_event()` 都调用 `get_observation_joint()` 与 `get_observation_gripper()`，把两段按每臂
    「关节 + 夹爪」交错组装并附上同布局的实际执行 `action`。
    `seq` 自增，成功结果**缓存**进 `motion_state`。本拍控制、公开状态取数或校验任一失败时清空共享缓存；观测
    线程组合缓存帧时在锁内选择状态，届时缓存若仍处于失效状态便丢弃本拍观测。当前不检测无异常的控制停滞。
    每次启动连接前清空 env 已组装的状态与预览缓存；
    这不清空独立的 `robot.action` 控制缓存，也不覆盖 server 发布器自身保留的在线观测副本。
    机器人提供位姿时（`get_observation_pose()` 非 None）同拍把 `observations/pose` 一并放进快照——位姿与 qpos
    **同拍**，下游不会读到错拍的组合。
-   `frames_observation()`：把逐相机线程提供的 `{name: {color, timestamp...}}` 组装为
    `observations/images/<cam_name>`，同时把 `timestamps_ns` 与采样参考时间的索引从 sensor 流名
    `color` 转换为对应的契约话题名。
-   `build_observation(frames)`（观测线程）：从最新完整 `motion_state` 与相机缓存组成公开预览，
    剔除仅录制键及逐流时间字段。`motion_state` 为空时不发布预览；
    状态生产者独立运行，不受预览拒帧影响。
-   `get_observation()`（单线程脚本 / 调试）：`sample_state()` + `capture_images()` 现场取整帧
    （同样在取帧完成后打点 `timestamp`）。

⚠️ 相机取帧会阻塞，**控制 worker 不得调用取相机的方法**。每路相机线程独立读硬件，
观测线程只组合缓存。

⚠️ 不能从预览组合节奏推导状态与相机的固定相位差。

## 观测（`observations/qpos` / `pose`）+ 实际执行向量 `action`

观测键、形状、布局、夹爪归属与同拍语义由
[动作空间与观测契约](./robot_pipeline_action_spaces.md#观测契约)单点定义。本节只说明各机型如何生成位姿、
失败时如何拒帧，以及采集边界：

-   **test_robot**（虚拟）无真实运动学：用固定可逆映射 `POSE_MAP`（对角：`x←j1 y←j2 z←j3
rx←j4 ry←j5 rz←j6`，平移 0.2 m/rad）从**同一拍 qpos** 派生——「关节动 → EEF 跟着动」，
    用于位姿预览；生产能力只声明 `joint` / `gripper`，虚拟 IK 仅供测试子类验证通用 Cartesian 契约；
-   **dual_piper（真机，已实现）**：`POSE = 12` + `get_observation_pose(joints=None)` 用**同一拍关节角**经
    MotrixSim 正解解算（米 / 弧度，与 edge 契约同量纲同约定）——**与位姿目标的解算共用
    同一个运动学模型**，所以「读到的位姿」与「下发的位姿目标」同系可直接比对；底层硬件依赖
    只剩关节读写与 MIT 关节控制。SDK 法兰位姿（`get_flange_pose()`）**不在运行时链路**，只在现场
    标定时读取对照（见 [位姿动作](./robot_pipeline_cartesian.md)）；
-   **dual_alicia_piper（真机，已实现）**：同样发布两个 Piper slave 从臂的同拍 MotrixSim FK 位姿，
    但不声明 `pose` / `pose_delta` 动作空间，因此只提供位姿观测、不广告 Cartesian 下发；
-   **读取失败 → 拒绝本帧**：真机 FK 读取失败时返回 NaN 向量，`BaseRobot.sample_state()` 在组装
    快照前执行维度与有限性校验并拒绝整帧，因此坏位姿不会进入共享内存，也不会复用上一帧位姿
    冒充新观测（同原因只告警一条）；
-   采集（`ActMcapCollector`）落 `observations/qpos`（**状态向量** = 每臂「值 + 夹爪」）+ `action`
    （**实际执行向量**，同维同布局）+ 相机 topic，**位姿不入 mcap**（数据集格式未定，暂不扩 schema）。

## 电机遥测（仅录制）

Piper 电机遥测通过
`streams.motor.enabled` 显式启用；缺省关闭，Piper 示例配置显式开启。启用后，在控制 worker 的状态采样拍读取每个执行臂的关节速度、
实测力矩和当前生效 MIT 前馈，分别写入 `observations/joint_velocity`、`observations/torque` 与
`observations/tau_ff`。三路信号均按执行臂顺序拼接、不含夹爪。

三路遥测作为一个整体采样：任一执行臂快照或有效 MIT 前馈不可用时，本拍三路均不写入；应用层不自行回填上一拍的遥测快照。录制端未校验反馈帧新鲜度；缓存若停更，仍可能把旧反馈记录为新状态。
遥测不可用时首次告警；机器人聚合层与每个 Piper 控制器的快照读取日志分别限流，各出口的所有原因共用至少五秒间隔。短暂恢复不会重置限流，避免间歇故障拖慢控制线程。
`tau_ff` 表示最近一次**完整成功下发**且仍有效的 MIT 命令实际提交值；部分下发失败、joint/旧位姿命令校验通过后尝试下发、切换主从角色或主臂运动模式、调用本控制器急停接口及断开连接时失效，直至下一次完整 MIT 下发成功。该标志不检测现场物理急停，也不是电机实际施加力矩的确认。

JSON 元数据中的 `signal_layouts` 描述配置声明的信号单位、空间和逐维臂/关节映射，不代表 episode 实际包含这些 topic；整轮无有效遥测时仍保留声明，实际消息应读取 MCAP 判断。禁用时不为录制遥测额外读取电机快照（重力补偿仍可读取），
也不创建相应 MCAP topic。电机遥测不改变 qpos/action 向量布局，不进入 HTTP health/discover/capture status、Edge 观测
publisher、共享内存、策略输入或 `/observe` 在线状态响应。

## 位姿动作下发：不经 `move_p`

`pose` 是**动作语义**而非控制模式：机器人收到每臂 `xyz + rpy` 后，先由 `robot/kinematics` 的
求解器解算成关节目标，之后与关节动作**走同一条通路**（`target_action` 限速插值 → MIT 位置环）。
夹爪是独立段；需要与位姿原子提交时，在同一请求使用 `layout="pose+gripper"` + `arms`，不要拆成
两条命令（见[下发契约](./robot_pipeline_action_layouts.md)）。求解器、坐标系约定、失败语义见
[robot-pipeline 位姿动作](./robot_pipeline_cartesian.md)。

**为什么不用 `move_p`**（SDK 约束，与实现选择无关）：

-   piper SDK 的 `move_mit` / `move_j` / `move_p` 是**互斥的运动模式**，且默认“自动切模式”
    （`_maybe_set_motion_mode`）——两套指令交替下发会**每帧互切运动模式**，高频力矩环会把
    位姿目标冲掉；
-   引入「单一控制模式」等于给机械臂加第二套控制通路（模式切换 + 切换时锚定状态），复杂度与
    现场风险都高于「一次 IK + 单一路径」；
-   故笛卡尔目标**一帧都不进 `move_p`**：解算完成后，控制层看到的始终只有关节目标。

## 频率与诊断

-   **频率**：分别配置 `control_hz`、`follower_state_hz`、`leader_read_hz`、逐相机
    `read_hz` 和 `observation_hz`。当前 dual Piper 为主臂读取 30Hz、控制与从臂 qpos/action 状态拍
    100Hz、三路相机硬件流和读取均 640×480@30Hz。关节 action 在两次主臂读数间按限速逐控制拍推进；
    夹爪目标零阶保持。writer 不设人为频率，按可用磁盘吞吐排空。
-   **硬件前提**：100Hz 是 dual Piper 默认部署目标，不是软件对 CAN/SDK 吞吐的保证。上线前必须在
    目标机器上核对 `measured_hz` 持续接近名义控制频率，并在完成一次 episode 后检查同名 JSON 的
    `dropped` 计数（字段见 [采集元信息](../../robot-pipeline/README.md#采集元信息meta)）；达不到时应先降低机器档案中的频率，而不是把模拟时序
    测试当作实测。
-   **实测频率**：`measured_hz` = 控制线程最近 30 拍平均周期倒推；相机 / 落盘卡顿不影响它。
    顶层 `control_hz` / `measured_hz` 暴露控制目标 / 实测频率；`/v1/health.streams` 的
    `leader_read_hz` 只暴露主臂读取目标频率，状态、预览和逐相机则暴露目标 / 实测频率及样本年龄，
    其中实测频率不足两个成功样本时为 null。状态 /
    预览统计由 `_metrics_lock` 保护，相机帧、错误与统计由 `_camera_lock` 保护，HTTP 线程在各自锁内
    取得一致快照。
-   **慢帧告警**：观测拍耗时超过 `OBS_SLOW_FRAME_S` 时限流告警；各相机错误另存于运行时状态，
    告警中的频率明确标为最近成功样本 cadence，并同时给出最后成功样本年龄；单路失败不阻断其它相机
    或控制循环。
-   **ready 语义**：`health.ready` 要求机器人就绪、控制状态采样路径与观测线程存活、全部
    相机至少已产出首帧、状态路径已产出首个有效状态事件，且 `last_error`、`loop_error`、`state_error`、`_camera_errors` 及
    `robot.last_error` 均为空。每次读帧后都会先组装并校验时间契约；单路读取失败或相机事件
    组装失败都会记录到 `_camera_errors` 并把 ready 降为 false，避免上层把缺相机的数据当成可采集状态；它不
    停止 robot-pipeline 控制循环，也不做额外防抖。单路相机成功读取后还须成功组装事件，
    才会更新预览缓存并清除该路错误；只有正在录制时才将事件入队和累计源头丢帧。Edge 在 READY /
    ACTIVE 轮询到该非就绪状态时会执行软停、终止当前会话并进入 ERROR。这里选择立即降 ready，
    以数据完整性优先于瞬时可用性，不在诊断层用连续失败阈值掩盖已知坏帧。
    若未来需要容忍瞬时故障，应作为独立的采集策略定义阈值、窗口与恢复语义。进入 ERROR 后 Edge
    会话命令通路已终止，`capture episode cancel` 不再可达
    （节点级命令分发见 [Edge 节点](./motrix_edge_node.md#命令分发)）；若仍需丢弃机器人进程中尚未封闭的
    episode，运维方可直接调用该进程的 `POST /v1/capture/cancel`，该端点不受 `health.ready` 限制。

## 录制队列与落盘边界

-   队列固定为一个 `state` 队列加每路相机一个 `image:<name>` 队列，容量分别是
    `ceil(follower_state_hz × buffer_seconds)` 与 `ceil(read_hz × buffer_seconds)`。dual Piper 的
    `buffer_seconds: 1.0` 对应 state 100 个事件、每路相机各 30 帧；相机之间不共享容量。
-   生产者用非阻塞入队。某个队列满时拒绝该流新事件并累计 `dropped`；已接收事件不会被覆盖，
    其它流也不受影响。recorder 状态暴露各流容量、深度、accepted、dropped、错误和上轮摘要。
-   `dropped` 的裸流名（`state` / `image:<name>`）表示 recorder 队列满时拒收；
    首段暂存与采样失败的计数键见[遥操作录制的首段静止帧跳过](#遥操作录制的首段静止帧跳过)。
    `data_loss` 在 `dropped` 或 `errors` 非空时为真。
-   相机队列保存 raw RGB；writer 才按 collector 的 `jpeg_quality` 编码一次并写入 MCAP，避免相机
    worker 承担 CPU/磁盘抖动。qpos 与 action 是一个 state 事件，只能一起接收或一起丢弃。
-   每个 state / image 事件都必须携带自己的 `timestamps_ns`：qpos/action 在状态读取开始前
    同拍打点且必须成对出现；每路 RealSense 启动时尝试启用 global time，逐帧接受 SDK 报告的
    `global_time` 或 `system_time` 域时间；SDK 报告其它域、时间非法或与取帧起点相差超过一天时，
    回退到开始等待该帧前的主机时间。所有内建 sensor 都在阻塞取帧前建立相同的时间字段；没有设备时间
    能力的 Cv2 / V4L2 / 测试相机直接使用这个主机时间。因此消费接口一致，
    但二者不只是数值精度不同：主机回退时间表达“开始等待该帧”，还可能包含驱动排队、曝光和传输延迟，
    不能视为硬件同步时刻。产物只保存最终话题时间值；不保存
    硬件/主机时间来源标签，下面的 `capture_start_ns` 校验参考也不会进入 MCAP、同名 JSON 或状态接口。
    内建多流生产者在 `timestamp_metadata[topic]["capture_start_ns"]` 中携带固定的
    主机采样起点，collector 以此检查显式时间，不以排队后的 writer 墙钟重判；外部输入未携带参考时间时，
    使用该次 collector 调用开始的墙钟。自定义生产者须自行满足上述必填字段契约；运行时不为其补源时间或
    独立参考，collector 的回退也不提供缺失源时间或缺失参考时的抗排队、抗墙钟跳变保证。
    整批时间在写入前解析一次，非法类型、范围或时间偏差拒写，
    recorder 将写入异常按失败收尾语义取消整轮，而不是再次回退。有效时间写入 MCAP `log_time` /
    `publish_time`（图片同时写入 `header.stamp`）。writer 的排空顺序不保证 MCAP 物理消息顺序按
    `log_time` 单调；需要时间序列的消费方必须按 `log_time` 排序。episode JSON 的 `duration_s` 按所有已写事件的
    最小/最大源头时间计算，因此不受 writer 排空顺序与积压影响；没有成功写入任何消息的空产物固定为
    `0.0`。
-   三路电机遥测可随 qpos/action 同组入队并共用状态话题时间；部分缺失或布局不符时，在写入任何
    state topic 前拒绝该事件。结构校验或写入失败由 recorder 终止并取消整轮 episode；collector
    的部分写入失败也会标记该轮不可提交。
-   正常 `capture/end` 先封闭入队，由 writer 在后台排空所有已接收事件，最后写 footer 与同名 JSON；
    观测线程不等待收尾，预览继续发布。收尾期间的新 start 等 writer 完成后再开下一轮，capture-sync
    暂存为下一轮元信息。`capture/cancel` 封闭入队、丢弃尚未写出的传感器事件并删除本轮 MCAP/JSON。
-   MCAP 与同名 JSON 是一对 episode 产物；JSON 自身先写同目录临时文件再原子替换。进程可捕获的
    writer 启动、MCAP 收尾、哈希或 JSON 写入失败会尝试回滚本轮文件，关闭 `running` 并把原始/
    清理错误提升到 health/recorder 诊断。清理失败时保留残留路径与 sticky 错误，不在观测线程同步
    重试删除（失效文件系统可能无界阻塞预览）；下一次 writer 启动会防御性清理，仍失败则交运维处理。

## 录制归属与元信息隔离

### Episode 归属

多频 state 与逐相机 producer 在开始一次采样尝试、访问硬件之前，从 recorder 取得当前 episode 的
admission 身份；空闲时取得空身份。成功事件、读取失败和组装失败都带该身份提交。recorder 在锁内为
每轮生成独立身份，并在事件深拷贝前后及源头错误入账时校验；硬件读取、组装和深拷贝不持 recorder 锁。
首段静止帧跳过时，闸门武装期间开始的在途采样若先前取得空身份，可在闸门释放后改用该轮的 `released_admission`
提交；旧 episode 身份仍不可跨轮使用。
旧轮封闭后才返回的结果直接拒收，不进入新轮，也不回写已完成产物。封闭时仍在途、尚未提交的尝试
不计入旧轮 `dropped` / `data_loss`；这些字段只描述封闭前提交给 recorder 的事件（包括拒收和
拷贝失败）及已上报的源头错误，不能据此推断所有采样尝试均已统计。

### 元信息所有权

collector 的 [`ActMcapCollector.SYSTEM_META_KEYS`](../../robot-pipeline/src/collector/mcap_collector.py)
定义禁止同步的键，包括运行时状态的路径、计数与 `recording` 摘要，以及
[episode JSON v1](../../robot-pipeline/README.md#采集元信息meta) 的系统字段。旧上下文键
`runtime_context`、`operator_identity`、`capture_context`、`meta_schema_version` 同样保留，
同步时也会被拒绝。同步请求含任一保留键时，机器人进程在入队
前整体拒绝并返回 HTTP 422，不部分应用；非有限数值也在入队前拒绝。recorder 和 collector 入口同样校验。`operator`、
`task_name`、`description` 和其它自定义字段继续异步更新，并跨 episode 保留。

## 停机与安全停止

-   `stop()`：置运行位为假 → join 控制、逐相机、观测线程 → 若 episode 已打开或正在收尾则让 recorder
    在有界等待内排空并结束 → `robot.disconnect()`。相机/观测线程给更长 join 预算以覆盖阻塞取帧；
    任一 worker 超时都会拒绝断开硬件并要求先重试 `stop()`，避免残留线程访问已释放的 SDK 或被
    后续 `start()` 复活成重复读者。
-   `safe_stop` 语义不变：清空 `target_action`，`step()` 不再下发；线程与观测继续运行，可直接恢复。
-   **采集控制边界**：`capture start/end/cancel` 都在观测拍开头生效；end/cancel 的收尾不依赖
    本拍状态或相机成功。已进入 recorder 的事件按[录制队列与落盘边界](#录制队列与落盘边界)的 drain/discard 语义处理。

## 与 Edge 的交互

-   控制面：Edge adapter 经 `/v1/*` 调用 env 的 `robot_*` / `capture_*` 方法。`execute` / `rollout`
    等待 `MOTION_REPLY_TIMEOUT` 常量定义的同步回执，因此 IK / 接管拒绝可准确映射为 422 / 409，
    超时映射为 504；采集回合控制、reset、teleop、safe_stop 仍只入队并立即返回；`capture/sync`
    在入队前校验系统字段冲突并返回 422。该常量约束从命令入队到
    目标提交开始的总预算（包括排队和提交前的动作准备）；目标提交开始后，为保证动作方法的最终
    错误仍能回传，调用方会继续等待同步动作方法返回，极慢或卡死的自定义动作可能使请求超过该
    常量。异步提交、取消和回收语义见后续 issue #75。
-   观测面：共享内存由 server 在 `on_frame` 回调中发布，发布频率等于观测线程频率；env 不碰共享内存。
-   健康面：`/v1/health` 的 `control_hz` / `measured_hz` 由 env 提供，字段契约单点定义在
    `motrix_edge.adapter.http_contract`。
