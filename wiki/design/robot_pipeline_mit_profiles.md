# robot-pipeline MIT 参数档案（robot.mit）

## 摘要

Piper 执行臂的 MIT 位置环参数（每关节 `vel_ref` / `kp` / `kd` / `t_ref`）由配置的命名档案
选定：默认只有内置 `default`，现场可在 `robot.mit` 定义自定义档案并按执行臂选择。配置在机器人
构造期一次解析成不可变对象，任何拼写、缺臂或危险数值都在连接硬件前失败。

## 目标与约束

-   **单一事实来源**：六关节默认值只在 `piper_mit_profiles.DEFAULT_MIT_PROFILE` 定义一次，机型
    配置无需抄写；自定义档案是**完整**档案（六关节 × 四字段），解析器不做与 `default` 的逐项合并。
-   **失败前置**：解析在 `__init__` 完成、早于任何 `connect()`，配置错误不会留下半连接硬件。
-   **只影响位置环**：档案只决定下发给固件的 MIT 增益与参考项，不引入其它控制模式；不改变
    `joint` / `pose` / `gripper` 动作空间与下发通路（见[动作空间](./robot_pipeline_action_spaces.md)）。

## 配置形态

```yaml
robot:
    mit:
        profile: { left: compliant, right: default } # 或单个档案名（对所有执行臂生效）
        profiles:
            compliant:
                - { vel_ref: 0.0, kp: 2.0, kd: 0.5, t_ref: 0.0 }
                # …共六个关节，顺序同物理关节
```

-   `profile`：档案名（全部执行臂共用）或「执行臂名 → 档案名」映射；映射键必须**恰好**覆盖该机型
    声明的 `ARM_NAMES`（双臂 `left` / `right`，单臂 `follower`），缺臂 / 多余臂均报错。
-   `profiles`：自定义档案；`default` 为保留名，不可覆盖。`robot.mit` 出现未知键直接报错（安全参数
    不接受拼写错误被静默忽略）。
-   每个档案必须恰好六个关节、每关节恰好四个字段；数值须为有限 `int` / `float`（布尔与字符串均
    拒绝），且 `kp` / `kd` 非负。

## 解析与消费

`resolve_mit_profiles()` 产出「执行臂 → `MitProfile`」；`MitProfile` 保留档案名与六关节最终值。
控制器在 `set_joint()` 的 `mit` 通路逐关节读取这些值，作为 `move_mit` 的 `v_des` / 增益 / `t_ff`。

`MitProfile.params()` 提供六关节字典视图；执行控制器的 `control_detail` 直接复用它，并通过
`BaseRobot.control_layout()` 写入 episode 的 `control.<执行臂>.mit_params`。档案名同步写入
`mit_profile`，因此后续修改 YAML 或内置默认值不会改变历史 episode 的控制含义。

## 与「缺省无力矩前馈」的关系

`default` 自身只有 P/D（`t_ref = 0`、`vel_ref = 0`），不提供固定力矩前馈，也不做力控。仅当重力
参数未装载、使用全零占位参数或运行时异常降级为 `t_ff = 0` 时，关节才会停在
`τ_gravity / kp` 附近的平衡点，上位「到位」判定（edge 的 `settle` / RPent 的 `reached`）须按实测
稳态误差设容差。自定义档案改变增益后，该平衡点随之改变；正常启用的逐帧重力前馈行为见
[Piper MIT 重力前馈](./robot_pipeline_impedance.md)。
