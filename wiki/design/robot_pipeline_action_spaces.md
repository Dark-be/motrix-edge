# robot-pipeline 动作空间与观测契约（joint / joint_delta / pose / pose_delta / gripper）

## 摘要

动作空间是**各自只表达一件事**的空间：`joint`（每臂 6 关节角，**绝对目标**）/ `joint_delta`
（每臂 6 关节角，**增量**）/ `pose`（每臂 `xyz + rpy`，**绝对目标**）/ `pose_delta`（每臂
`xyz + rpy`，**增量**）/ `gripper`（每臂 1 夹爪）。
夹爪不混在 `joint` / `pose` 的值里——**每个空间的值都是「每臂等长」的向量**，第 7 维
（夹爪）的隐式约定消失。

观测则是**常驻**、与动作空间无关的两条向量 + 实测位姿键：`observations/qpos` = **状态向量**、
`action` = **实际执行向量**——两者**同维同布局**（每臂「**值 + 夹爪**」交错，双臂 7 + 7 = 14）；
`observations/pose` = 实测末端位姿（每臂 `xyz + rpy`，**不交错**）。数采 / VLA 拿到的就是
「值 + 夹爪」向量；机器人侧用 `state_layout()` 描述逐维含义。当前 qpos / action 的值段是关节，
位姿始终通过独立的 `observations/pose` 发布。

`joint_delta` 与 `pose_delta` 的增量都**叠加在机器人自己的目标上**：前者直接叠加关节段目标，
后者叠加当前关节段目标的正解位姿；都不是实测值。位姿增量的基准选择与单快照提交语义见
[robot-pipeline 位姿动作（求解器）](./robot_pipeline_cartesian.md#位姿增量pose_delta)。

底层控制通路（关节目标 + MIT）与逆解时机（收到位姿目标时解一次）**不变**。

## 目标与约束

-   **一个空间一件事**：`joint` 只给关节角、`joint_delta` 只给关节**增量**、`pose` 只给**绝对**
    位姿、`pose_delta` 只给位姿**增量**、`gripper` 只给夹爪。没有「第 7 维默认是夹爪」这类隐含约定，调用方不必记布局。
-   **每臂等长**：各空间的值都按 `ARM_NAMES` **逐臂展开**，故维度 = 每臂维数 × 臂数
    （单臂机器人因此与双臂同构，无需特例）。
-   **值同形、语义靠布局标记**：`joint` / `joint_delta` / `pose` / `pose_delta` 的扁平维度**相同**
    （双臂都是 12），只能靠 `layout` 区分（**下发方向**）；观测侧的**状态 / 实际执行向量**则固定为
    「每臂 值 + 夹爪」（夹爪是每臂块末位），值段语义由 `STATE_SPACE` 声明。
-   **公开向量自描述**：`state_layout()` 给出 `state_layout` / `action_layout` 和两组逐维条目
    `state_dims` / `action_dims`；调用方按每项的 `{index, arm, kind, name}` 解释下标。
-   **增量只叠在目标上**：`joint_delta` 直接叠加关节段目标；`pose_delta` 以**当前关节段目标**的
    正解位姿为基准；理由与原子提交规则见
    [位姿增量](./robot_pipeline_cartesian.md#位姿增量pose_delta)。
-   **下发只写自己那一段**：各空间只改目标的一部分，互不覆盖（只给夹爪时不会顺带
    把关节目标重置）。
-   **观测与动作同源**：`observations/pose` 与下发 `pose` 目标共用同一 MotrixSim 模型 / 同一坐标系，
    「读到的」与「下发的」可直接比较。

## 动作空间契约

> **现行契约 = `layout` + `arms`**（见 [下发契约收敛](./robot_pipeline_action_layouts.md)）：单空间字面量
> （`joint` / `joint_delta` / `pose` / `pose_delta` / `gripper`）就是**单段 layout**，不是另一套入口；组合与作用域
> 分别用 `+` 段序与 `arms` 表达。下表是各空间（= 段）的**语义与维度**，下发契约以收敛文档为准。

| 空间          | 每臂维度 | 双臂维度 | 语义                                                     | 单位            |
| ------------- | -------- | -------- | -------------------------------------------------------- | --------------- |
| `joint`       | 6        | 12       | 关节角**绝对目标**                                       | 弧度            |
| `joint_delta` | 6        | 12       | 关节角**增量**（叠加在**当前关节段目标**上）             | 弧度            |
| `pose`        | 6        | 12       | 末端位姿**绝对目标**（`xyz + rpy`，法兰坐标系）          | 米 / 弧度       |
| `pose_delta`  | 6        | 12       | 末端位姿**增量**（叠加在**当前关节段目标**的正解位姿上） | 米 / 弧度       |
| `gripper`     | 1        | 2        | 夹爪开合**绝对目标**                                     | 归一化 `[0, 1]` |

-   **缺省 `joint+gripper`**：不带 `layout`（HTTP 字段 / CLI 参数）时保持既有公开交错动作向量；
    纯关节动作须显式传 `layout="joint"`。
-   **声明式支持**：机器人用类常量 `ACTION_SPACES` 声明；`single_piper` 与 `dual_piper` 均为
    `("joint", "joint_delta", "pose", "pose_delta", "gripper")`，未接入位姿的机型只声明关节（绝对 /
    增量）与夹爪；
    robot server 据此校验 `layout`。Edge adapter 的能力广播、下发与兼容入口见
    [Motrix Edge Adapter](./motrix_edge_adapter.md#robotadapter-契约)。
-   **`pose` / `pose_delta` 的解算仍归机器人**：收到位姿（增量）目标时调控制器的**静态**转换
    函数（`PiperController.pose_to_joint`）解一次 → 写关节目标；解算失败回 422 且**不改既有目标**。
-   **增量的基准是机器人自己的目标**：`joint_delta` 直接叠加关节段目标；`pose_delta` 的
    `base_pose = FK(关节段目标)`，同一关节段目标也作为 IK seed；
    具体叠加与提交语义由[位姿增量](./robot_pipeline_cartesian.md#位姿增量pose_delta)单点定义。
-   **未声明即不支持**：`pose_delta` 与 `pose` 一样是声明式能力；旧机器人不声明时下发 →
    拒绝（**不会**被静默按实测位姿当基准处理）。

### 按臂子集的组合下发（`layout` + `arms`）

组合、作用域、校验与 HTTP 错误语义均由
[下发契约收敛](./robot_pipeline_action_layouts.md)单点定义。本文件只保留动作空间语义：例如单臂 VLA
输出右臂「6 关节 + 1 夹爪」时，使用 `layout="joint+gripper"`、`arms=["right"]`；块的拼接与未选臂
行为按该下发契约解释。

## 观测契约

| 键                          | 内容                                                                                | 维度   |
| --------------------------- | ----------------------------------------------------------------------------------- | ------ |
| `observations/qpos`         | **状态向量**：每臂「值 + 夹爪」交错（值当前 = 关节角，与动作空间无关）              | 7 / 臂 |
| `action`                    | **实际执行向量**（同维同布局）：每臂「实际下发关节 + 夹爪」，无可信执行值时回退状态 | 7 / 臂 |
| `observations/pose`         | 实测末端位姿（`xyz + rpy`，米 / 弧度，法兰系；**不交错**）——不提供位姿时无该键      | 6 / 臂 |
| `observations/pose_target`  | 目标关节段的 FK（与实测 pose 同系、同拍）；未实现位姿动作的机器人无该键             | 6 / 臂 |
| `observations/images/<cam>` | 相机帧（JPEG / raw，见运行时文档）                                                  | —      |
| `timestamp`                 | 观测线程打点（见 [运行时](./robot_pipeline_runtime.md)）                            | 1      |

-   **观测与动作空间无关**：发什么动作都不会改观测的键与语义——`joint` / `pose` / `pose_delta`
    / `gripper` 只是**下发方向**的区分。数采（`.mcap` 的 `observations/qpos`）拿到的永远是
    「值（当前是关节角、未来可为位姿）+ 夹爪」，不会因为“上一次发的是位姿”而变成位姿。
-   **夹爪不是独立键**：夹爪是状态 / 实际执行向量每臂块的最后一位（`observations/qpos[i*7+6]`），
    不再另发 `observations/gripper`；读法只有一条（`BaseRobot.split_state()` 可拆出值段 / 夹爪段）。
-   **逐维含义可查询**：`state_layout()` 返回 `state_layout="joint+gripper"`、同布局的
    `action_layout`，以及 `state_dims` / `action_dims`（每项 = `{index, arm, kind, name}`）。
-   **声明位姿的机器人始终按同拍读取**：由**同一帧关节角**正解（机器人侧运动学，edge 不做 FK），
    所以读到的位姿与下发的 `pose` 目标同系可直接比对。
-   **取数入口**（子类实现，同一拍取）：`get_observation_joint()`（关节）、
    `get_observation_gripper()`（夹爪）、`get_observation_pose(joints=None)`（实测位姿，缺省不
    提供）、`get_target_pose(joints=None)`（目标位姿，缺省不提供）；`sample_state()` 用前两个
    `interleave_state()` 拼出状态向量，并把成功下发后的 `action` 转成同一公开布局。
-   **`action` 的值段是实际下发关节值**：底层就是一条关节通路，`pose` / `pose_delta` 在写入
    `target_action` 前已解算成关节；硬件完整下发成功后才发布到 `action`。实测位姿见
    `observations/pose`。

## 控制通路（不改：底层始终是关节控制）

| 动作空间     | 下落点                                                   | 落地后                         |
| ------------ | -------------------------------------------------------- | ------------------------------ |
| `joint`      | 关节段目标 = 给定关节角（维度校验）                      | 关节段限速插值 → `set_joint`   |
| `pose`       | 关节段目标 = **一次静态逆解**的结果                      | 同上（底层不知道它曾是个位姿） |
| `pose_delta` | 关节段目标 = **目标位姿正解 + 增量**后一次静态逆解的结果 | 同上                           |
| `gripper`    | 夹爪段目标 = 给定夹爪值（钳 `[0, 1]`）                   | 夹爪段直接跟随 → `set_gripper` |

-   **没有第二种控制模式**：`step()` 每拍只做「关节段按 `step_rad` 限速插值 + 夹爪段直接跟随」，
    然后 `_apply_action()` 拆段下发；不引入 `move_p` / 力控，`set_joint` 只给 MIT 的
    `p_des`；`v_des` / `kp` / `kd` 取自启动时选定的 MIT 档案（见
    [MIT 参数档案](./robot_pipeline_mit_profiles.md)）。档案中的 `t_ref` 是未启用其它前馈时的
    `t_ff` 基线；启用重力前馈后，每拍会用实测关节角计算的限幅力矩覆盖它（见
    [Piper MIT 重力前馈](./robot_pipeline_impedance.md)）。内置 `default` 的 `t_ref = 0` 只表示
    profile 本身不提供固定力矩前馈，不代表运行时一定没有重力前馈。
-   **下发空间只是“目标怎么写”**：`joint` 直写关节段、`pose` 解算后写关节段、`gripper` 写夹爪段；
    三者落地后完全同一条通路，观测也不会因此改变。
-   **目标只有一条**：底层目标向量 = `[关节段 | 夹爪段]`（关节段在前），各空间只写自己那段，
    因此 `gripper` 命令不会把机械臂拉回旧关节目标。

## 机器人内部状态（实现约定）

控制拍仍只有一条通路，内部只维护**一条目标向量**（关节段在前 + 夹爪段在后）；**对外的观测**则按
「每臂 值 + 夹爪」**交错**（`BaseRobot.interleave_state()` / `split_state()` 两种排布互转）——内部
保持分段是为了让 `step()` / 限速 / 遥操作 / `_apply_action()` 的切片逻辑单点定义：

| 字段                                       | 内容                                     | 维度              |
| ------------------------------------------ | ---------------------------------------- | ----------------- |
| `action` / `target_action`                 | 底层实际执行 / 目标 `[关节段 \| 夹爪段]` | `JOINT + GRIPPER` |
| `action[:JOINT]` / `target_action[:JOINT]` | 关节段（实际执行 / 目标）                | 6 / 臂            |
| `action[JOINT:]` / `target_action[JOINT:]` | 夹爪段（实际执行 / 目标）                | 1 / 臂            |

-   限速插值（`step_rad`）只作用于关节段，夹爪段每拍直接跟随目标；下发（`set_joint` +
    `set_gripper`）逐段处理，行为与原先「14 维一起插值」等价（夹爪本就不插值）。
-   各空间只写自己的段：`joint` → 关节段；`pose` → 解算后写关节段；`gripper` → 夹爪段。
    因此 `execute(gripper)` 不会让机械臂回到旧关节目标（未初始化的段以**当前实际状态**补上）。
-   遥操作：主臂读数拆成「关节段 + 夹爪段」，`absolute` / `delta` 两套映射对两段同源处理
    （见 [遥操作](./robot_pipeline_teleop.md)）。
-   配置：`init_joint`（关节）与 `init_gripper`（夹爪）分开；BaseRobot 的通用契约是
    `init_joint` 必填、`init_gripper` 缺省全 1，具体机型可以在构造前提供类默认（当前
    `SinglePiperRobot` 为两段分别提供全 0 / 全 1）。长度分别为 `6 × 臂数` / `1 × 臂数`
    （双臂 12 / 2，单臂 6 / 1）。配置键一律以**空间名**结尾（`init_joint` / `init_gripper`）——不再叫 `init_qpos`，
    免得被读成「当前空间的值」（`qpos` 这个名字留给**下发/观测的值参数**本身）。

## 观测共享内存布局（v6）

单块共享内存，区域顺序固定为
`header | qpos | action | pose | pose_target | images`；位姿维度为 0 时对应区域长度为 0。

| header 字段                                                     | 说明                                                                    |
| --------------------------------------------------------------- | ----------------------------------------------------------------------- |
| `version`                                                       | 固定为 **6**；旧布局不兼容，版本不符时拒绝 attach                       |
| `qpos_dim` / `qpos_offset`                                      | **状态向量**维度 / 偏移                                                 |
| `action_dim` / `action_offset`                                  | **实际执行向量**维度（与 `qpos_dim` 相同）/ 偏移                        |
| `pose_dim` / `pose_offset`                                      | 实测位姿维度（`6 × 臂数`）/ 偏移；`0` = 不占对应区域                    |
| `pose_target_dim` / `pose_target_offset`                        | 目标位姿维度 / 偏移；未实现位姿目标时为 `0`，否则必须与 `pose_dim` 相同 |
| `image_*` / `running` / `capturing` / `timestamp` / `frame_seq` | 图像布局、状态位、时间戳与 seqlock 序号                                 |

-   读者发现布局版本不匹配时拒绝 attach，并按「陈旧布局」处理（机器人进程需重启）。
-   `frame_seq` 使用 seqlock：奇数表示写入中，读者只接受前后相同的偶数序号；写入前先完成全部
    形状校验，避免非法输入留下半帧。
-   写者与读者共用本模块（`motrix_edge.adapter.shm_contract`），机器人侧直接复用，布局单点维护。

## Edge 侧兼容映射

Edge adapter 的能力广播、作用域裁剪、兼容入口与预览字段由
[Motrix Edge Adapter](./motrix_edge_adapter.md#robotadapter-契约) 单点定义；本文只定义机器人侧动作空间
及观测向量语义。

## 部署边界

公开 `observations/qpos` / `action` 仍是每臂 7 维的交错向量。所有机器人进程统一发布 v6；
`dual_piper`、`dual_alicia_piper` 与 `single_piper` 同时发布实测与目标位姿，`test_robot` 只发布实测 FK。
该布局不兼容旧 v2/v3，因此升级时应先停 Edge reader，按
**机器人进程 → Edge** 的顺序重启；若上次进程异常退出，再按[运行时](./robot_pipeline_runtime.md)
清理陈旧共享内存。
