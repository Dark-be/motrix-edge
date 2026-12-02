# Robot Pipeline 重力前馈

> 状态：#92 当前只实现重力前馈。阻抗 / 导纳控制不在本次范围，后续应另立 issue 和 plan。

## 目标与边界

Piper 的 MIT 控制仍由 profile 提供 `p_des / v_des / kp / kd / t_ref`。启用重力补偿后，仅将
`t_ff` 替换为：

```text
t_ff = clip(alpha * tau_g(q_meas), -limit, limit)
```

-   `q_meas` 必须是当拍实测关节角，不使用目标角。
-   固件硬上限为 ±16 N·m；配置只能收紧。
-   读数、计算或参数异常时，本拍退化为 0，不中断位置控制。
-   非 MIT 模式不计算、不接受前馈力矩。

## 单一模型与参数文件

回归器使用 [piper.xml](../../robot-pipeline/assets/robots/piper/mjcf/arm/piper.xml) 的逐连杆位姿，
与 FK / IK 共用同一运动学模型。参数文件记录 MJCF 的 SHA-256；指纹不一致时拒绝装载，避免维护第二份
手写 DH 真值。

每个连杆使用四个线性参数 `[m, m*cx, m*cy, m*cz]`，组合为：

```text
tau_g(q) = Y(q) * pi
```

参数文件使用严格 JSON（不允许 `NaN / Infinity`），并包含：MJCF 兼容性指纹、负载、标定来源和拟合报告。
采样文件同步记录 MJCF 指纹；拟合前必须与当前运动学模型比对，缺失或不一致时拒绝，避免用新模型解释旧模型
采集的力矩。新拟合产物记录样本文件名；历史样本未保留时显式记录来源说明，不伪造可追溯路径。
同型号、同运动学模型、同负载的 Piper 可以共享参数作为初值；更换机械臂类型、运动学模型或负载后必须
重标。若现场精度要求更高，可用 `robot.gravity.arms.<name>.params` 逐臂覆盖。

## 标定流程

以下命令从仓库根目录执行：

1. `cd robot-pipeline && uv run python scripts/verify_gravity.py --read`：只读关节、速度和力矩，确认通讯与单位。
2. `cd robot-pipeline && uv run python scripts/verify_gravity.py --hold`：以当前位置保持，核对完整 MIT 力矩与实测力矩符号。
3. `cd robot-pipeline && uv run python scripts/verify_gravity.py --sweep --out gravity_samples.json`：逐点判稳后采集正反向样本；若部署覆盖了 `robot.step_rad`，同时用 `--max-step` 传入相同值。
4. `cd robot-pipeline && uv run python scripts/fit_gravity.py --samples gravity_samples.json --install`：拟合并安装参数。
5. 先用较小 `alpha` 验收，再逐档升高；确认无削顶、振荡或符号错误。

数学正确性由 `tests/test_gravity.py` 统一覆盖，不在现场脚本中复制一套自检实现。

## 配置

双 Piper 与 Alicia 双 Piper 使用 `robot.arm_control_mode: mit | joint` 选择执行臂通路，
缺省为 `mit`；非法值在构造阶段拒绝，不接触硬件。两臂统一选择，主手连接方式不变。
`joint` 调用 SDK `move_j`，不加载重力前馈参数、不使用 MIT 增益或下发前馈力矩；
已有 MIT/profile 与 gravity 配置仍做结构校验，保留配置便于切回 MIT。
上层关节限速与 FK/IK 保持不变，但不保证两种 SDK 通路的动态响应等价。
修改现场 YAML 后须停止任务并重启机器人进程；不提供运动中热切换，须低速真机验收。

```yaml
robot:
    gravity:
        enabled: true
        alpha: 1.0
        t_ff_limit: 16.0
        params: gravity/piper_6dof.json
        arms:
            left:
                params: gravity/piper_left.json # 可选：逐臂精调
```

配置合并顺序为公共值 → `arms.<控制器名>` 覆盖。参数路径先查运行根配置，再查随包只读配置。

## 运行期与可观测性

`PiperController.set_joint()` 是唯一 SDK 下发边界：显式 `torque_ff` 优先，否则读取重力补偿器结果；
无论来源如何，最终关节目标和前馈力矩都会在这里检查形状及有限数。

模块依赖按职责单向分层：

-   `robot.dynamics.gravity` 只包含回归器、参数模型、配置归约和运行期补偿器，只依赖 NumPy 与共享运动学；
-   `robot.calibration.gravity` 包含位形规划、判稳、窗口统计、拟合和样本读写，可依赖 dynamics，反向依赖禁止；
-   `PiperController` 负责 SDK 连接、`q/vel/tau` 电机状态读取、最终指令校验和异常时的零前馈降级；
-   现场脚本只负责 CLI 与流程编排，不直接访问 SDK，也不复制模型或统计逻辑。

`--read` 使用 observer 连接：只启动 SDK 后台读线程，不切 leader/follower 模式、不使能电机。运动模式
只允许 follower。扫点期间每个稳态窗口持续复核速度、位移和力矩变化；每接收一个有效点即原子更新检查点，
异常或中断后仍保留此前样本，清理失败也不得跳过断连。

录制元信息只记录稳定的静态契约：`control.<执行臂>.mode` 为 `joint` / `mit` / `mit+gravity`，并记录
参数配置名；不增加 episode 级运行计数或 SHA 字段。多执行臂各自保留模式，不再额外生成可能与
明细重复或失配的顶层聚合字段。

电机遥测是独立硬件能力，不属于重力功能本身。Piper 的 `streams.motor.enabled` 总开关控制同一状态拍的
`observations/joint_velocity`（rad/s）、`observations/torque`（实测 N·m）与
`observations/tau_ff`（实际提交的 MIT 前馈 N·m），内置 Piper 机器档案缺省开启。三者按执行臂、每臂
六关节展开，只进入录制队列与 MCAP，不进入 Edge 共享内存和推理观测。

`PiperController.get_motor_state_snapshot()` 为速度、实测力矩和重力前馈提供共同数据源。当前 SDK 只能
逐关节读取后台缓存，因此该接口记录六次读取的单调时钟区间，并明确是控制器组装结果、不是硬件原子
快照。一次组装成功后同拍同时发布速度和力矩；任一关节无效则该拍两条实测流都缺失，不沿用旧值。
普通关节位置观测继续使用 SDK 的批量 `get_joint_angles()`，不退化为六次逐关节读取。`tau_ff` 取最近
一次完整成功提交的控制值；尚无有效 MIT 提交或当前不是 MIT 模式时该拍缺失，不伪造零值。

## 验证标准

-   回归器与势能数值梯度、法兰点质量雅可比结果一致。
-   模型指纹不一致或旧参数版本会拒装。
-   占位参数、异常读数、非有限配置和非有限最终力矩都有测试。
-   `--hold` 使用控制器实际选中的 MIT profile。
-   同型号共享配置与逐臂覆盖都能解析。
-   observer 连接不切模式、不使能电机；SDK 读取异常会使本拍前馈降级为 0。
-   稳态窗口受扰会丢弃该点；普通异常、用户中断和清理异常都不会丢失已接受样本或跳过断连。

## 后续范围

笛卡尔阻抗、关节刚度映射、外力估计和导纳控制涉及新的安全边界与现场验收，不与 #92 捆绑；开始前应
另建 issue、设计和实施计划。
