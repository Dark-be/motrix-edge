# Single RM Mobile

## 摘要

单臂移动机器人由一个 RM65 机械臂控制器、一个 WATER 底盘控制器和可选腕部 RealSense 组成。设备直接装入机器人字典，通过同一个组件命令与观测契约访问；导航不参与 MCAP 采集。

## 目标

-   机械臂可读取 UDP 实测关节、下发限速关节目标及夹爪目标；位姿目标在臂基座系求解 IK。
-   底盘可读取 WATER 地图位姿、地图信息、导航状态，并向当前地图提交目标或取消导航。
-   两者可以分别操作，也可以通过批量命令依次提交；机型不添加尚未实现的臂底盘协调算法。
-   现场只需在机型配置或机器档案中填写连接值，不把现场地址写入源码。

## 装配与契约

`SingleRmMobileRobot` 继承 `BaseRobot`，装配 `controllers["arm"]`、`controllers["base"]`，按配置加入 `sensors["camera/wrist"]`。RM 控制器直接实现组件接口，内部持有 TCP JSON 命令通道和 UDP 状态监听；WATER 底盘沿用已有 `WaterBaseController`。无需 Alicia 主手即可启动和独立控制；未来若需要异构遥操作，由本机型单独实现。

`arm` 接收 `joint_target`、`joint_delta`、`gripper_target`、`pose_target`、`pose_delta`；读取 `joint`、`gripper`、`pose`、`control`。关节目标以弧度为单位，速度限制属于机械臂控制器。`base` 接收 `navigate_to_pose` 和 `stop`，读取 `map_pose`、`maps`、`current_map`、`navigation_status`。导航提交只代表接受，完成状态通过 `navigation_status` 查询。目标按地图的 `map_id`、`floor`、`x`、`y`、`yaw`、`timeout_s` 传入。

相机通过 `frame/color`、`frame/depth` 流提供，深度配置可选择对齐彩色图。无相机时仍能启动臂和底盘。机器人不定义录制映射，导航不生成 episode。

## 控制与现场验收

RM TCP 下发 `movej_canfd` 逐拍关节目标，UDP 接收实测状态；夹爪走 `set_gripper_position`。控制器连接时等待 TCP 心跳和 UDP 新鲜关节帧，不把仅端口可达当作就绪。软停清除待发送机械臂目标并请求取消底盘导航；已发出的机械臂透传帧不能撤回。

启动前确认 RM 控制器的 UDP 推送地址为 Edge 主机，且没有另一控制栈同时下发运动指令。随包模型是标准 RM65 的 144 mm 腕部版本，位姿 IK 使用前需核对真机型号。先分别验证机械臂观测、地图位姿和导航状态，再用小幅关节目标及已知空旷地图点测试运动。地图坐标与机械臂基座坐标尚未标定，不应跨坐标系生成抓取目标。实际导航、停车、夹爪和位姿精度须在真机确认。
