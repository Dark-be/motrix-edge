# robot-pipeline 动作空间

## 摘要

动作空间是控制器操作的一部分，按组件独立存在。机器人底座不规定机械臂关节数、位姿维度或底盘路径格式。

## Piper 机械臂

`joint_target` 接收 6 个关节角的绝对目标，`joint_delta` 相对当前目标增加 6 个关节角。`pose_target` 接收 `[x, y, z, roll, pitch, yaw]` 的绝对位姿，`pose_delta` 相对当前关节目标的正解位姿增量；姿态角归一到 `[-π, π)`。位姿操作先做 IK，成功后与关节操作共用逐拍限速下发。`gripper_target` 接收 `[0, 1]` 的归一化开合值。运动学、限位和失败语义见 [位姿求解器](./robot_pipeline_cartesian.md)。

控制模式、MIT 参数、重力前馈和最大关节速度按每个控制器独立配置，见 [MIT 参数](./robot_pipeline_mit_profiles.md) 与 [重力前馈](./robot_pipeline_impedance.md)。

## WATER 底盘

`navigate_to_pose` 接收地图坐标目标，由厂家导航接口执行。请求只表示目标已接受；`navigation_status` 观测表示执行进度和结果。`map_pose`、`maps` 与 `current_map` 也是控制器观测。`stop` 停止当前导航。底盘不要求按机械臂动作向量编码，且不暴露短时速度控制操作。

通用命令格式与批量语义见 [组件命令契约](./robot_pipeline_action_layouts.md)。
