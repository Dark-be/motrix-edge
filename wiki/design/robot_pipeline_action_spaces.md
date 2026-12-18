# robot-pipeline 动作空间

## 摘要

动作空间是控制器操作的一部分，按组件独立存在。机器人底座不规定机械臂关节数、位姿维度或底盘路径格式。

## RM65 机械臂

RM65 控制器把 TCP 作为默认位姿点。`controllers.arm.tcp_offset_m` 给出 TCP 在法兰系中的位置，单位为米，必须是三个有限数；当前 RM65 与闭合 EG2 夹爪的配置为 `[0, 0, 0.20]`，即沿法兰 `+z` 伸出 0.20 m。控制器在 FK 后把法兰位姿换算为 TCP 位姿，在 IK 前把 TCP 目标还原为法兰目标，运动学模型本身保持法兰语义。

`pose` 观测返回 TCP 在 `arm_base` 中的 `[x, y, z, roll, pitch, yaw]`，`pose_target` 接收同一坐标系中的绝对 TCP 目标。`pose_delta` 保留臂基座系增量语义：平移增量在 `arm_base` 中叠加，RPY 增量按 `arm_base` 的 `roll/pitch/yaw` 分量叠加并归一到 `[-π, π)`，位姿点同样为 TCP。`tcp_delta` 接收 `[dx, dy, dz, droll, dpitch, dyaw]`（米、弧度），表示当前 TCP 系下的刚体增量，按 `T_arm_tcp_target = T_arm_tcp_current @ ΔT_tcp` 合成；`+z` 沿夹爪伸出方向前进，`+y` 为 TCP 左侧，`droll`、`dpitch`、`dyaw` 分别绕当前 TCP 的 `x`、`y`、`z` 轴旋转。`pose_delta` 和 `tcp_delta` 都以当前目标位姿为基准，没有待执行目标时使用实测位姿；IK 失败不替换已有目标。`control` 观测提供 `pose_frame: "tcp"` 和 `tcp_offset_m`。

当前安装方向下，TCP 与法兰同向：`+z` 为前进方向，`+y` 为左侧，`-x` 为上方，旋转正方向遵循右手定则；更换夹爪或安装方向后需要重新确认。因此前进 5 cm 是 `[0, 0, 0.05, 0, 0, 0]`，左移 5 cm 是 `[0, 0.05, 0, 0, 0, 0]`；夹爪水平朝前时，左转 θ 对应绕 TCP `-x` 轴旋转，即 `[-θ, 0, 0, 0, 0, 0]`，右转为 `[+θ, 0, 0, 0, 0, 0]`，绕 TCP `z` 轴旋转是沿夹爪轴线的自转。关节目标、位姿目标的限位、IK 与逐拍限速规则沿用 [位姿求解器](./robot_pipeline_cartesian.md)。

## Piper 机械臂

`joint_target` 接收 6 个关节角的绝对目标，`joint_delta` 相对当前目标增加 6 个关节角。`pose_target` 接收 `[x, y, z, roll, pitch, yaw]` 的绝对位姿，`pose_delta` 相对当前关节目标的正解位姿增量；姿态角归一到 `[-π, π)`。位姿操作先做 IK，成功后与关节操作共用逐拍限速下发。`gripper_target` 接收 `[0, 1]` 的归一化开合值。运动学、限位和失败语义见 [位姿求解器](./robot_pipeline_cartesian.md)。

控制模式、MIT 参数、重力前馈和最大关节速度按每个控制器独立配置，见 [MIT 参数](./robot_pipeline_mit_profiles.md) 与 [重力前馈](./robot_pipeline_impedance.md)。

## WATER 底盘

`navigate_to_pose` 接收地图坐标目标，由厂家导航接口执行。请求只表示目标已接受；`navigation_status` 观测表示执行进度和结果。`map_pose`、`maps` 与 `current_map` 也是控制器观测。`stop` 停止当前导航。底盘不要求按机械臂动作向量编码，且不暴露短时速度控制操作。

通用命令格式与批量语义见 [组件命令契约](./robot_pipeline_action_layouts.md)。
