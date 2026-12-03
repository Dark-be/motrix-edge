# robot-pipeline 末端 TCP 位姿

## 摘要

`pose` / `pose_delta` 动作以及 `observations/pose` / `observations/pose_target` 的原点可以从法兰
切换到工具末端（TCP）。TCP 相对法兰的偏移只写在 `robot.tcp`，当前只允许纯平移；读路径和写路径
在机器人侧同一边界完成互逆换算，MotrixSim FK/IK 与控制器仍保持纯法兰语义。

三个随包 Piper 机型默认启用 TCP，公共偏移为法兰 `+z` 方向 **0.13 m**。更换夹爪、探针或支架后
必须按实装长度修改，不能沿用示例值。

## 配置

```yaml
robot:
    tcp:
        enabled: true
        offset: [0, 0, 0.13]
        arms: {}
```

-   `offset` 是 TCP 在法兰系下的位置，单位米；必须是 3 个有限数。
-   `arms.<arm>.offset` 可覆盖公共偏移，适用于左右末端长度不同的机器。
-   `enabled: false` 或缺少 `tcp` 段时，换算严格为恒等，位姿原点仍是法兰。
-   当前拒绝 `rpy`、四元数等旋转配置；工具朝向与法兰保持一致。

## 坐标关系

记 `T_flange_tcp` 为配置的纯平移：

-   读：`T_base_tcp = T_base_flange · T_flange_tcp`；
-   写：`T_base_flange = T_base_tcp · inverse(T_flange_tcp)`。

因此实测位姿和目标位姿始终同系可比，`pose_delta` 仍是基座系的 `xyz + rpy` 增量。关节限位、IK、
π rad/s 关节限速、动作维度、共享内存布局和采集频率均不改变。

## 分层边界

-   `robot/kinematics/tcp.py`：配置校验和纯 NumPy 帧换算；
-   `BaseRobot`：持有生效偏移、位姿系名以及读写换算入口；
-   `DualPiperRobot` / `DualAliciaPiperRobot`：FK 后转换到 TCP；
-   `DualPiperRobot`：IK 前把 TCP 目标还原为法兰；
-   `TestRobot`：复用同一换算用于离线契约验证，但随包配置不默认启用 TCP；
-   `SinglePiperRobot`：已预置 13 cm 配置；当前机型尚未公开位姿空间，因此配置暂不参与动作换算。

机器人对象提供 `set_tcp()` 原子切换运行状态；HTTP/Edge **运行期开关**尚未开放，当前部署值以启动
配置为准。`POST /v1/discover` 会**只读上报** `pose_frame` 与逐臂 `tcp_offset`，Edge 据此把
`observations/pose` 还原到法兰系（腕相机外参合成、`env.get_env_meta` 自描述），不再猜
`flange`。后续接入运行期开关时，必须在无会话状态下切换，并从机器人 discover / health 回读实际
位姿系，不能在 Edge 另存影子状态。

## 验证

离线测试覆盖配置校验、逐臂覆盖、旋转姿态下的偏移、往返互逆、基类钩子、运行状态原子切换以及
三个 Piper 随包配置的 13 cm 缺省值。真机仍需验证：关闭 TCP 时与法兰基线一致；开启后下发位姿增量，
测得工具尖端位移与目标一致。
