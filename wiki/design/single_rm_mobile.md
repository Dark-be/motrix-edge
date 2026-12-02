# Single RM Mobile

## 摘要与目标

`single_rm_mobile` 组合 RM65 单臂、夹爪和 WATER 差速底盘，复用
[executor 动作组](./robot_pipeline_action_layouts.md)。不接入升降、导航、Alicia 遥操作或新的前端。
部署必须保证只有一个运动指挥者；本地验证使用假设备，真机启用需独立验收。

## 动作与观测

-   `arm/arm` 沿用 RM 的 `joint` / `gripper` 布局和关节位置限速。
-   `base` 使用 `twist=[vx, vy, wz]`，机体系 x 向前、z 转向，单位 m/s、m/s、rad/s；
    差速底盘拒绝非零 vy。限制为配置内的线速度/角速度，不做关节位置插值。
-   整组先校验、在同一个提交守卫内更新目标；取消或校验失败不改变任何目标。
    硬件写入不是跨设备事务：发送失败清除全部目标并尽力归零，不声称物理同时执行或回滚。
-   机械臂 qpos/action 保持 7 维，不能把底盘速度伪装为关节。
    本期不提供底盘里程计/实测速度或底盘训练数据录制，现有 MCAP 仍仅覆盖臂与相机。

## 超时与停止

底盘速度必须持续刷新；每次含 base 的动作提交刷新单调时钟期限，不含 base 的请求不能续命。
独立软件看门狗监控命令期限及控制循环活性，超时清零；reset、safe_stop、断开和控制异常也归零。
禁止自动重放失败的非零速度，网络恢复后须收到新命令。停止失败必须报告，不能宣称底盘已停。
软件看门狗不能覆盖进程退出、主机掉电或网络完全失联；真机启用前必须核实底盘自身的失联停车
及急停能力。软件超时不是硬件安全保证。

## 配置与接入

机型和 adapter 分别为 `single_rm_mobile_robot` / `single_rm_mobile`，使用独立 SHM 名称。
`robot.base` 声明 `max_linear_m_s`、`max_angular_rad_s`、`command_timeout_s`；现场填写端口和相机。
默认低速 0.1 m/s、0.2 rad/s，命令有效期 0.3 秒；超过限制拒绝，不静默截断。
只注册 single_rm_mobile 机型，直接继承 BaseRobot；adapter 直接继承 HttpShmAdapter。
RM 协议驱动作为机型依赖复用，不引入独立 rm_lifter 机型或中间继承层。
当前策略输出仍是机械臂平面向量；底盘通过显式动作组控制，
不会仅因新增机型就自动获得模型联合推理或 Console 底盘操作面板。

## 验证

离线覆盖参数/机型配置、动作组校验与取消、差速与单位映射、超时归零、不续命、失败不重放、
停止与断开、机械臂回归和 HTTP/adapter 下发。真机移动需由操作者在清空场地、急停可达时另行验证。

## 使用入口

现场复制包内 `single_rm_mobile.yml` 并填写 `robot.ports.arm/chassis` 与腕部相机序列号。
启动机器人进程后通过 discover 绑定 `single_rm_mobile` adapter。
机器人 HTTP `/v1/execute` / `/v1/rollout` 接收动作组，Edge SDK 使用
`execute_actions` / `rollout_actions`；现有 Console 和策略平面输出不自动生成底盘动作。

```json
{ "actions": [{ "executor": "base", "layout": "twist", "values": [0.05, 0, 0] }] }
```

该命令为短时速度目标，必须在 command_timeout_s 内持续刷新；停止发零向量或调用 safe_stop。
`/v1/discover` 的 `executor_layouts` 广告底盘三维布局；在线速度阈值以机器人配置为准。
WATER 通道只确认 socket 写入，不把成功写入视为硬件已经停止或实际速度反馈。
