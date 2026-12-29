# robot-pipeline 运行时

## 摘要

机器人进程在单一服务器入口加载机型配置，构造机型类并连接其控制器和传感器。组件按具名操作接收目标，按具名观测读取状态；需要周期推进的控制器由控制线程调用。录制由机型选择 ACT MCAP 映射并独立采样。

## 目标

-   一种运行时承载机械臂、轮式底盘和相机的任意装配，不在底座预设动作向量。
-   导航、关节目标和机器人级遥操作使用同一组件命令格式。
-   控制器各自负责连接、操作、观测、限速与停止；传感器各自负责采样及流格式。
-   相机和状态采样不阻塞独立控制器；录制失败不改变其他组件目标。

## 运行结构

```text
robot_server → 机型类 → BaseRobot
                        ├── controllers[name]
                        ├── sensors[name]
                        └── capture（仅录制机型）
```

服务器从 `robot.type` 选择具体机型，机器档案先按 [机器档案](./robot_pipeline_machine_profile.md) 合入配置。机型直接装配设备。`BaseRobot` 负责连接顺序、按组件名路由、控制拍和软停；遥操作映射属于机型。设备的操作与观测名由设备类声明，Edge 只转发命令与数据。组件契约见 [机器人控制器与传感器架构](./robot_assembly.md)。

## 控制与观测

`/v2/commands` 接收 `{component, operation, target}`；`/v2/commands/batch` 依序提交多个命令。批量命令可部分成功，响应列出已接受项和失败项。`/v2/observations` 返回 JSON，`/v2/streams` 返回图像二进制与采样时间。导航命令返回接受结果；是否到达通过底盘的 `navigation_status` 观测读取。

需要逐拍限速的控制器声明 `REQUIRES_TICK`，服务器按 `runtime.control_hz` 调用。WATER 地图导航由厂家执行，不需要 Edge 持续发送速度；`base.move_delta` 在机器人进程内以 10 Hz 闭环发送 `/api/joy_control`，任务终止时发送零速，不依赖 Edge 持续驱动。不同控制器有独立锁；底盘相对移动使用独立后台线程，不阻塞机械臂控制拍。

## 录制

录制机型创建自己的 MCAP 映射，按 [机器人装配](./robot_assembly.md) 中的约定写状态、实际下发目标与图像。录制线程从设备采样，控制拍只推进控制器。底盘导航不会自动产生采集 episode。
