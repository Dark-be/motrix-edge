# Piper 位姿求解器

## 摘要

Piper 控制器把末端位姿目标转换为关节目标，再沿用关节限速和硬件下发通路。求解器只处理运动学，不决定机器人级动作路由。

## 坐标与模型

位姿为臂基座坐标系中的 `[x, y, z, roll, pitch, yaw]`，位置单位米、角度单位弧度。观测 `pose` 与操作 `pose_target` 使用同一正逆运动学模型。模型使用 Piper MJCF，并在逆解时遵守软关节限位。轮式底盘的 `map` 位姿属于独立组件；需要 `map` 到臂基座变换的机型应在机器人级协同操作中显式合成。

RM65 控制器沿用同样的 IK、限位与逐拍限速流程，但在 IK 前把 TCP 目标还原为法兰目标，并在 FK 后把法兰位姿换算为 TCP 位姿；`tcp_delta` 在进入 IK 前按当前 TCP 系合成。RM65 的位姿点与动作语义见 [动作空间](./robot_pipeline_action_spaces.md)。

## 逆解与目标

`pose_target` 在命令时求解一次，成功后保存为关节目标，由控制拍限速推进。求解失败不替换已有目标。逆解初值优先取最近已下发关节位置；`pose_delta` 则相对已有目标的正解位姿叠加，初值取已有目标关节角。控制器的 `control.ik` 可按设备配置求解容差和迭代参数。

`joint_target`、`joint_delta`、`pose_target` 和 `pose_delta` 是同一机械臂控制器的操作，见 [动作空间](./robot_pipeline_action_spaces.md)。真机闭环需单独检查安装坐标、末端负载和可达性。
