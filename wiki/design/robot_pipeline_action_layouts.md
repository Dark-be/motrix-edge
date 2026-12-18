# robot-pipeline 组件命令契约

## 摘要

每个控制器独立声明可用操作，机器人按组件名路由。底座没有全机关节向量或统一 `layout`。同一次请求可提交多个组件目标，但硬件执行不保证原子性。

## 单条命令

`{component, operation, target}` 的 `component` 是控制器字典键，`operation` 是该控制器声明的操作名。`component: robot` 保留给机型级遥操作或协同动作。操作返回接受结果；长时任务的进度和完成状态通过观测读取。导航与机械臂动作遵循相同的入口和返回语义。

## 多条命令

`{commands: [命令...]}` 按数组顺序提交。若第 N 条失败，返回此前已接受的条目与失败位置；调用方可以按设备观测决定停止或重试。跨组件同时规划、同步启动等更强语义应由具体机型提供机器人级操作，不由通用底座伪造硬件事务。

## 参数归属

机械臂的 `joint_target`、`joint_delta`、`pose_target`、`pose_delta` 和 `gripper_target` 由机械臂控制器解释，IK 与限速在该控制器内；支持 TCP 系位姿或相对目标跟踪的控制器还可以声明 `tcp_delta` 与 `track_target`。底盘的 `navigate_to_pose`、`move_delta`、`stop` 由底盘控制器解释。`component: robot` 用于机型级协同操作，单 RM 机型用它提供 `track_map_target`，把地图目标换算到 `arm_base` 后驱动机械臂跟踪。相机只有观测和流。详见 [机器人装配](./robot_assembly.md) 与 [动作空间](./robot_pipeline_action_spaces.md)。
