# robot-pipeline 遥操作（绝对映射 / 增量接管）

## 摘要

robot-pipeline 的遥操作有两种映射模式：**绝对映射**（主臂关节直连从臂 target，用于示教采集）
与**增量接管**（推理即将失败时人工接管：以接管瞬间的主 / 从位姿为锚点，只把主臂**相对锚点的
增量**叠加到从臂 target）。两者共用同一条链路——多频模式按 `leader_read_hz`、兼容模式按控制拍读取
主臂 → 写 `target_action` → 控制拍逐拍限速逼近——差异全部收敛在 `BaseRobot` 的映射函数里，机器人
子类分别通过 `_get_teleop_target()` 与 `_get_teleop_gripper()` 提供主臂关节和夹爪读数。

## 目标与约束

-   **接管不突变**：下发接管指令的那一刻，从臂 target 必须等于从臂**当时位姿**——此前残留的
    （可能已发散的）推理 target 被丢弃。这是接管可用性的底线：突变会同时毁掉安全与数据质量
    （`action` 是采集的指令列，跳变会污染整条轨迹）。
-   **关节限速唯一出处**：增量链路只决定 `target_action`；源配置 `max_joint_speed_rad_s`（兼容机器
    档案的 `step_rad` 按历史 30Hz 换算）由 `BaseRobot` 按实际控制频率派生每拍限值 `step_rad`，再由
    `step_toward()` 执行关节逐拍逼近。两次主臂读取之间继续对缓存目标推进。夹爪目标按公开动作契约钳到
    `[0, 1]`，在主臂读数之间零阶保持。所有内置机型与代码兜底统一为 π rad/s。
-   **控制回路单写者**：主臂读取与 target 计算都在控制线程（`step()` 内）；HTTP 线程对
    `execute` / `rollout` 等待同步回执，其余运动指令只入队，robot 写入仍只发生在控制线程。
-   **不新增 edge 侧同义契约**：`mode` 字段与取值单点定义在
    `motrix_edge.adapter.http_contract`，robot server 复用；robot 层（`robot/`）保持契约无关。
-   **遥操作期间推理让位**：只要遥操作开着（**不分模式**：遥操作即人工接管），`rollout` 就被拒。

## 模式与映射

| 模式                    | 从臂 target                             | 用途                                 |
| ----------------------- | --------------------------------------- | ------------------------------------ |
| `absolute`（缺省）      | `master_now`（主臂绝对读数直连）        | 示教采集（主从同构、位姿已对齐）     |
| `delta`（**人工接管**） | `slave_ref + (master_now − master_ref)` | 推理中人工接管，从臂动作连续、无突变 |

遥操作另有与 `mode` 正交的 `follow_space`：

| 跟随空间 | 行为 |
| -------- | ---- |
| `joint`（缺省） | 直接在关节与夹爪空间执行上述 absolute / delta 映射 |
| `pose` | 主臂关节先经 FK 得到各自主臂 base 下的法兰 `xyz + rpy`，按 mode 映射到从臂自身 base 后由 IK 解算；夹爪仍独立映射 |

`follow_axes` 仅在 `follow_space=pose` 时有效，是 `x/y/z/roll/pitch/yaw` 的非空子集。选中轴按
absolute 或 delta 映射，未选轴固定为启用首拍的从臂法兰位姿；因此轴锁定不会在每拍重新采样而发生
漂移。Pose absolute 的逐分量数值从主臂 base 直接映射到从臂 base，要求两套基坐标的轴向和工作区已按
现场机械装配对齐；Pose delta 只使用两边各自 base 下的锚点变化，不要求绝对原点一致。该路径不读取
`frames.json`，外参不进入控制链路。位姿计算、IK 失败或输入非有限时整拍保持上一目标，不允许部分轴
或单臂半更新。

> 两种模式都算「人工接管」（`rollout` 一律被拒，见下文）；差别只在从臂 target 的算法。

-   **覆盖范围**：关节与夹爪使用同一套锚点增量语义，但子类通过两个钩子分别提供两段输入。
    基类只在两段均存在、维度正确且值有限时，将它们组装为公开逐臂
    `[joint..., gripper]` 向量并原子替换完整 target，避免部分输入污染控制状态。
-   **1:1 与常量偏置**：增量映射不带缩放（`k = 1`）；子类在主臂读数上叠加的**常量**偏置
    （如 `dual_piper` 的 `joint[1] += 0.1`）在锚点式下自动抵消，不进入增量。

## 增量锚点

**为什么是锚点而不是逐拍积分**：`target += (master_now − master_prev)` 会累积漂移，且主从
位姿差被永久保留（接管时主从差多少，全程就差多少）。锚点式把接管瞬间的主从差一次性
**零化**：人工把主臂摆到与从臂相近的位姿后进入 `delta`，主从差无论是 0.05 rad 还是
0.2 rad，从臂都从**自身位姿**出发；主臂推多少、从臂走多少；主臂回锚点则从臂回锚点。

锚点在 `delta` 启用后的**首次成功读数那一拍**一并采样（同一个 `step()` 内，两者同拍）：

| 锚点                | 取值                                                          |
| ------------------- | ------------------------------------------------------------- |
| `teleop_master_ref` | 该拍主臂扁平读数                                              |
| `teleop_slave_ref`  | 该拍从臂位姿：可信 `action`，否则现场读取硬件 joint + gripper |

-   **从臂参考取当前执行位置**：已有可信 `action` 时复用；否则现场读取硬件 joint + gripper。
    读取失败则本拍不采样锚点；接管瞬间增量恒 0 → `target_action = slave_ref` = 从臂当前位姿。
-   **采样推迟到首次成功读数**，而不是在指令处理时同步读主臂：主臂瞬时读不到时不进入半接管
    状态，target 保持不变（不突变），下一拍继续尝试；一旦读到，增量必然从 0 开始。
-   **锚点在接管期间固定**（`disable_teleop()` / 再次 `enable_teleop()` 时清空），
    即整段接管都以接管瞬间为基准，不会随时间重新对齐。

## 指令链路

```
console / Edge adapter  ──POST /v1/teleop {enabled, mode?}──▶  contract_server
        ▼（只入队；可带 follow_space / follow_axes）
env.commands 队列  ──▶  控制线程 _drain_commands  ──▶  robot.enable_teleop(mode)
                                                       └─▶ 下一拍 step()：采锚点 → 写 target
```

-   `/v1/teleop` 请求体包含 `enabled`，开启时可带 `mode`（`absolute` / `delta`）、
    `follow_space`（`joint` / `pose`）和仅 Pose 使用的 `follow_axes`。缺省为
    `mode=absolute, follow_space=joint`。
-   `mode` 非法 → HTTP 422（server 侧校验，robot 层再兜一层，非法模式保持原模式与 target）。
-   `enabled: false` 时忽略 `mode`。

## 遥操作期间的推理下发

遥操作一行开启即视为人工接管（**不区分 `absolute` / `delta`**），从臂 target 归人工，
**推理下发必须让位**：

| 指令                  | 遥操作中的行为                                                                        |
| --------------------- | ------------------------------------------------------------------------------------- |
| `rollout`（推理闭环） | **拒绝**：409 + detail，不改 target、不退出遥操作（`BaseRobot.rollout()` 返回 False） |
| `execute` / `reset`   | 照常执行（操作员明确抢回程控，`disable_teleop()` 结束遥操作）                         |
| `safe_stop`           | 照常执行（清 target + 结束遥操作）                                                    |
| `teleop=false`        | 人工交回：此后 `rollout` 自动恢复                                                     |

-   **双保险**：HTTP 线程用状态快照（`env.robot_rollout()` 查 `robot.teleop_enabled`）同步
    返回 409，调用方立刻可感知；控制线程执行时 `BaseRobot.rollout()` **再判一次**（权威）
    ——两者之间遥操作状态可能变化，以控制线程为准（该拍丢弃并记日志）。
-   **拒绝不置 `last_error`**：遥操作中被拒是**预期状态**（推理端在遥操作期间会持续尝试下发），
    不能把 `/v1/health` 打成不健康，只记日志。
-   Edge 侧：adapter 的 `rollout()` 遇 409 返回 False（日志限流），InferSession 持续推理时跳过
    该拍，遥操作关闭（`robot teleop false`）后自动恢复下发。

## 边界与未决

-   **遥操作 vs 程控优先级**：遥操作期间**仅** `rollout` 被拒（推理让位）；`execute` / `reset` /
    `safe_stop` 仍是程控 / 安全优先，执行即结束遥操作（见「遥操作期间的推理下发」）。
-   **交回模型**：`robot teleop false` 后第一拍 `rollout` 的 target 是模型当前输出，
    与人工位姿的差由 `step_rad` 逐拍拉过去。是否加「交回时机 / 缓慢过渡」（如 RTC 过渡、
    等待模型动作与当前位姿足够接近再交回）待定。
-   **接管期间的数据**：接管与推理共用同一条 `action` 轨迹，采集到的 `action` 因此连续；
    是否在 episode 里标记接管区间（元信息字段）待定。
-   **主臂读不到期间被人工移动**：恢复读数后增量会跳变，但从臂仍受 `step_rad` 限速保护
    （单拍 ≤ `step_rad`），不会飞车。
-   **接管前的对齐由人工完成**：主臂**不可被程序驱动**（Piper leader 模式只读），因此不提供
    「推理期主臂跟随从臂」；接管前操作员手动把主臂摆到与从臂相近的位姿，剩下的差值由锚点
    零化（见「增量锚点」）。
