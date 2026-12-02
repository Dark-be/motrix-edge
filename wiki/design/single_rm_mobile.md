# Single RM Mobile

## 摘要与目标

`single_rm_mobile` 组合 RM65 单臂、夹爪和 WATER 差速底盘，复用
[executor 动作组](./robot_pipeline_action_layouts.md)。不接入升降或导航。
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
不会仅因新增机型就自动获得模型联合推理。

## Console 与 Alicia 主手

-   显示：RM65 使用独立运动学 profile，只做近似可视化，不参与控制或碰撞判断。
    当前装配沿用 RM 升降平台上的固定安装旋转 `[π/2, π/2, 0]`；更换机械安装须重新核对，
    不把该旋转当成关节 offset。显示功能不依赖遥操作或底盘控制面板。
-   限位：机器人进程发布实际生效的逐臂关节限位；Edge 当前 adapter 接口转发，Console 优先使用
    在线值。手动精确输入只修改待发送目标，仍须点 SEND。未知限位不得借用其他机型范围。
-   底盘面板：通过标准动作组下发短时 twist，只有持租约且节点 ready 才开放；按住持续刷新，
    松手、取消、失焦、页面隐藏、卸载和请求失败终止刷新并尽力发零。不得绕过后端命令过期与
    软件看门狗；页面交互不能代替硬件急停。网络慢时不堆积速度命令，不自动重试非零速度。
    命令过期规则与时钟同步要求见 [动作组契约](./robot_pipeline_action_layouts.md)。
-   主手：标准装配固定包含 Alicia，`robot.ports.master` 必填，连接失败回滚启动。
    不再接受 `robot.teleop.master` 选择项；SDK 仅在对应设备采集路径加载。
    主手必须连接，但跟随须显式开启；手动与推理不要求开启遥操作。
    未指定模式时选择 delta，默认禁止 absolute；完成方向与零位标定后才可显式开启。
    delta 只消除接管时零位差，不代替方向或比例标定。输入跨 ±π 连续展开，异常大跳变拒绝；
    停用、复位、重连清理累计状态，主手读数超时停止跟随并清除运动目标。
    不新增独立机型或主手专用 adapter。

## 验证

离线覆盖参数/机型配置、动作组校验与取消、差速与单位映射、超时归零、不续命、失败不重放、
停止与断开、机械臂回归和 HTTP/adapter 下发。真机移动需由操作者在清空场地、急停可达时另行验证。

## 使用入口

现场复制包内 `single_rm_mobile.yml` 并填写 `robot.ports.master/arm/chassis` 与腕部相机序列号。
启动机器人进程后通过 discover 绑定 `single_rm_mobile` adapter。
机器人 HTTP `/v1/execute` / `/v1/rollout` 接收动作组，Edge SDK 使用
`execute_actions` / `rollout_actions`；策略平面输出不自动生成底盘动作。

```json
{ "actions": [{ "executor": "base", "layout": "twist", "values": [0.05, 0, 0] }] }
```

该命令为短时速度目标，必须在 command_timeout_s 内持续刷新；停止发零向量或调用 safe_stop。
`/v1/discover` 的 `executor_layouts` 广告底盘三维布局；在线速度阈值以机器人配置为准。
WATER 通道只确认 socket 写入，不把成功写入视为硬件已经停止或实际速度反馈。
