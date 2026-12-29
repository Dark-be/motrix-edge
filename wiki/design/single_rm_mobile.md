# Single RM Mobile

## 摘要

单臂移动机器人由一个 RM65 机械臂控制器、一个 WATER 底盘控制器和可选腕部 RealSense 组成。设备直接装入机器人字典，通过同一个组件命令与观测契约访问；导航不参与 MCAP 采集。

## 目标

-   机械臂可读取 UDP 实测关节、下发限速关节目标及夹爪目标；以 TCP 为默认位姿点，在臂基座系把 TCP 目标还原为法兰目标并求解 IK。
-   底盘可读取 WATER 地图位姿、地图信息、导航状态，并提交地图目标、短距离相对移动或取消运动。
-   两者可以分别操作；地图目标跟踪按底盘实时位姿和安装外参更新机械臂指向。
-   现场只需在机型配置或机器档案中填写连接值，不把现场地址写入源码。

## 装配与契约

`SingleRmMobileRobot` 继承 `BaseRobot`，装配 `controllers["arm"]`、`controllers["base"]`、`sensors["map_tracking"]`，按配置加入 `sensors["camera/wrist"]`。RM 控制器直接实现组件接口，内部持有 TCP JSON 命令通道和 UDP 状态监听；WATER 底盘沿用已有 `WaterBaseController`。无需 Alicia 主手即可启动和独立控制；未来若需要异构遥操作，由本机型单独实现。

`arm` 接收 `joint_target`、`joint_delta`、`gripper_target`、`pose_target`、`pose_delta`、`tcp_delta`、`track_target`；读取 `joint`、`gripper`、`pose`、`grip_center`、`control`、`tracking`、`move_status`。关节目标以弧度为单位，速度限制属于机械臂控制器。`pose` 观测、`pose_target` 绝对目标和 `pose_delta` 的位姿点均为 TCP，TCP 与法兰之间是 `controllers.arm.tcp_offset_m` 给出的纯平移；`tcp_delta` 在当前 TCP 系下合成刚体增量，用于前进、平移和转向。`track_target` 持续把工具轴对准 `arm_base` 下的给定坐标，底盘导航与相对移动仍在独立控制器上并行运行。语义见 [robot-pipeline 动作空间](./robot_pipeline_action_spaces.md)。`base` 接收 `navigate_to_pose`、`move_delta` 和 `stop`，读取 `map_pose`、`maps`、`current_map`、`navigation_status`、`move_delta_status`。长距离地图导航使用 `navigate_to_pose`，短距离搜索和对准使用 `move_delta`，后者不调用 `/api/move` 并依赖当前 `map_pose` 做闭环反馈。`navigation_status` 和 `move_delta_status` 分别报告两类运动的状态；`stop` 统一取消并发送零速。导航目标按地图的 `map_id`、`floor`、`x`、`y`、`yaw`、`timeout_s` 传入，相对移动目标按 `forward_m`、`left_m`、`turn_rad` 传入。

机型级 `robot.track_map_target` 把目标锚定在 map 坐标系，并按最新 `base.map_pose` 和机型配置的 `robot.map_tracking.T_base_arm` 在每个控制拍换算为 `arm_base` 点后更新 `arm.track_target`。输入支持 `{"frame": "arm_base", "point": [...]}`（先锚定到 map）和 `{"frame": "map", "point": [...]}`（直接使用地图点）；`target: null` 取消。`T_base_arm` 是由底盘坐标系到臂基座坐标系的 4×4 刚体变换，可用 16 个行优先数或 4×4 数组填写；侧装机械臂必须标定完整的旋转与原点偏移，不能使用单位阵。未配置外参时拒绝地图跟踪，并在 `map_tracking.status` 报告 `mount_transform_unconfigured`。机器人进程用 10 Hz 后台缓存读取 `map_pose`，缓存过期、定位无效或楼层变化时保持机械臂目标并记录原因；`map_tracking.status` 提供地图位姿、当前相对目标、缓存年龄和原因。手动机械臂目标命令会先退出地图跟踪，底盘导航与夹爪命令不影响地图跟踪。

相机通过 `frame/color`、`frame/depth` 流提供，深度配置可选择对齐彩色图。无相机时仍能启动臂和底盘。机器人不定义录制映射，导航不生成 episode。

## 同步场景快照与坐标链

腕部相机启用深度时使用与彩色图对齐的深度流。相机组件提供 `intrinsics` 观测，返回 color 和 depth 输出流的有效像素内参；当 depth 为 `aligned_to_color` 时，depth 输出使用 color 内参。

机型在 `robot.calibration` 中声明静态 `frames`、`camera_name` 和臂基座系下的 `gravity_down_arm`，在 `robot.scene.camera` 中选择在线相机组件。静态标定独立用于相机调平与工具姿态规划，不要求配置在线相机；`calibration: null` 关闭这两项能力。单 RM 模板显式配置侧装重力 `[-1, 0, 0]`，其他安装方式必须覆盖该向量。标定相机必须挂在 `arm`，其局部法兰变换与标定文件的 `world` 命名无关。旧 `scene.frames` / `scene.camera_name` 仅在与共享标定一致时接受，不允许两套相机事实源。腕部相机存在时，机型装配计算型 `scene` 传感器；它读取 `robot-pipeline/src/config/calibration/single_rm_mobile_frames.json` 中的 `T_flange_cam`，并用当前关节 FK 组合：

```text
T_arm_flange(q) = 当前机械臂关节的正解
T_arm_tcp = T_arm_flange(q) @ T_flange_tcp
T_arm_cam = T_arm_flange(q) @ T_flange_cam
```

`scene.snapshot` 一次采集返回同一帧组的 color（JPEG）和 depth（PNG）及内参、当前关节与 `T_arm_flange`、`T_flange_tcp`、`T_arm_tcp`、`T_flange_cam`、`T_arm_cam`、底盘 `map_pose` 和来源时间戳。图像以 base64 放在 JSON 中，面向停稳后的低频观察；高频图像继续使用相机流。相机、机械臂或底盘在采集期间变化时，快照中的时间戳和机械臂变化标记用于判断数据是否可用。`T_flange_cam` 将相机坐标系变换到法兰坐标系；地图到臂基座的变换不属于本快照，后续由独立标定接入。

## 目标跟踪

`track_target` 的目标始终是 `arm_base` 下的相对坐标，不读取 `map_pose`，也不要求地图或 `T_map_arm_base`。跟踪模式与底盘导航、底盘相对移动互不阻塞：机械臂在控制拍中持续根据目标方向调整工具姿态，底盘可以同时执行地图导航或 `move_delta`；目标在世界中固定时，由视觉、上层或 `robot.track_map_target` 按底盘运动更新 `arm_base` 下的目标点。再次提交 `track_target` 会更新目标，`target: null` 取消跟踪并清空待执行机械臂目标；其他机械臂运动命令成功后自动退出跟踪，夹爪命令不影响跟踪。

跟踪不约束 TCP 的 `xyz`。机型配置了 `calibration` 时，先使目标进入腕部相机视野，再使用与水平抓取相同的重力投影几何，把期望工具方向限制在偏离水平 25° 内；只有保持相机光轴与目标夹角不超过 35° 时才向该方向靠拢。实际工具角度可能受相机可视性和关节限位约束而大于 25°，此时跟踪不宣称收敛，由上层重新站位或重新观察并调整站位。在指向任务的零空间中调平相机画面。相机距离只形成靠近阻力与最低安全间隙，不会为了恢复理想距离主动后退；最终接近和接触由上层基于新观测编排。没有相机标定时使用原有无滚转姿态目标。控制器遵守关节限位和逐拍限速，误差收敛后保持目标而不持续优化其他姿态；目标可以超出臂展，只要方向可达。`tracking` 观测区分受约束的期望方向误差、指向实际目标点的误差和光轴误差，并报告工具偏离水平的角度、画面倾斜误差和收敛状态，详细契约见 [动作空间](./robot_pipeline_action_spaces.md)。

## 工具姿态与底盘对位

`arm.grip_center` 提供夹持中心、工具轴和几何来源。`robot.prepare_level_tool` 按观测点高度选择近水平工具姿态，返回机械臂 `move_id`；`robot.align_base_to_tool` 使用重新测量的点计算短距离直行底盘对位。两者只处理通用几何与单步运动，不识别商品，也不判定夹持成功。接口、等待和标定边界见[装配设计](./robot_assembly.md)与[使用说明](../../robot-pipeline/README.md#单-rm-工具与底盘对位)。

## 控制与现场验收

RM TCP 下发 `movej_canfd` 逐拍关节目标，UDP 接收实测状态；夹爪走 `set_gripper_position`。机械臂配置的 `tcp_offset_m` 必须给出三个有限数，缺省或非法值在启动时报错；控制器连接时等待 TCP 心跳和 UDP 新鲜关节帧，不把仅端口可达当作就绪。软停清除待发送机械臂目标，停止底盘相对移动并请求取消底盘导航；已发出的机械臂透传帧不能撤回。

启动前确认 RM 控制器的 UDP 推送地址为 Edge 主机，且没有另一控制栈同时下发运动指令。随包模型是标准 RM65 的 144 mm 腕部版本，位姿 IK 使用前需核对真机型号。先分别验证机械臂观测、地图位姿和导航状态，再用小幅关节目标及已知空旷地图点测试运动。`move_delta` 的现场验收应先使用 0.05 至 0.1 m 的小步长确认方向、停止距离和车轮死区，再用于搜索与抓取对准。须实测 `T_base_arm` 后才能启用地图目标跟踪；实际导航、停车、夹爪和位姿精度仍须在真机确认。
