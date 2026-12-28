# robot-pipeline 动作空间

## 摘要

动作空间是控制器操作的一部分，按组件独立存在。机器人底座不规定机械臂关节数、位姿维度或底盘路径格式。

## RM65 机械臂

RM65 控制器把 TCP 作为默认位姿点。`controllers.arm.tcp_offset_m` 给出 TCP 在法兰系中的位置，单位为米，必须是三个有限数；当前 RM65 与闭合 EG2 夹爪的配置为 `[0, 0, 0.20]`，即沿法兰 `+z` 伸出 0.20 m。控制器在 FK 后把法兰位姿换算为 TCP 位姿，在 IK 前把 TCP 目标还原为法兰目标，运动学模型本身保持法兰语义。

`pose` 观测返回 TCP 在 `arm_base` 中的 `[x, y, z, roll, pitch, yaw]`，`pose_target` 接收同一坐标系中的绝对 TCP 目标。`pose_delta` 保留臂基座系增量语义：平移增量在 `arm_base` 中叠加，RPY 增量按 `arm_base` 的 `roll/pitch/yaw` 分量叠加并归一到 `[-π, π)`，位姿点同样为 TCP。`tcp_delta` 接收 `[dx, dy, dz, droll, dpitch, dyaw]`（米、弧度），表示当前 TCP 系下的刚体增量，按 `T_arm_tcp_target = T_arm_tcp_current @ ΔT_tcp` 合成；`+z` 沿夹爪伸出方向前进，`+y` 为 TCP 左侧，`droll`、`dpitch`、`dyaw` 分别绕当前 TCP 的 `x`、`y`、`z` 轴旋转。`pose_delta` 和 `tcp_delta` 都以当前目标位姿为基准，没有待执行目标时使用实测位姿；IK 失败不替换已有目标。`control` 观测提供 `pose_frame: "tcp"` 和 `tcp_offset_m`。

当前安装方向下，TCP 与法兰同向：`+z` 为前进方向，`+y` 为左侧，`-x` 为上方，旋转正方向遵循右手定则；更换夹爪或安装方向后需要重新确认。因此前进 5 cm 是 `[0, 0, 0.05, 0, 0, 0]`，左移 5 cm 是 `[0, 0.05, 0, 0, 0, 0]`；夹爪水平朝前时，左转 θ 对应绕 TCP `-x` 轴旋转，即 `[-θ, 0, 0, 0, 0, 0]`，右转为 `[+θ, 0, 0, 0, 0, 0]`，绕 TCP `z` 轴旋转是沿夹爪轴线的自转。关节目标、位姿目标的限位、IK 与逐拍限速规则沿用 [位姿求解器](./robot_pipeline_cartesian.md)。

### 目标跟踪

`track_target` 接收 `arm_base` 下的三维目标点 `[x, y, z]`（米），进入持续跟踪模式；再次提交会更新目标，`target: null` 取消跟踪并清空待执行机械臂目标。该操作只读取 `arm_base` 下的目标，不查询底盘 `map_pose`，也不依赖预建地图；目标在世界中固定时，由视觉或上层按基座运动持续更新该相对坐标。跟踪期间收到 `joint_target`、`joint_delta`、`pose_target`、`pose_delta` 或 `tcp_delta` 后，新命令成功后自动退出跟踪；`gripper_target` 不影响跟踪。

`plan_grasp` 是不下发运动的抓取姿态规划操作，输入 `{"point": [x,y,z], "approach": [x,y,z], "cone_angle_rad": 0.25, "pregrasp_offset_m": 0.08}`。`point` 是 `arm_base` 中的 TCP 抓取位置，`approach` 是工具 `+z` 轴朝物体的期望方向；后两个字段可省略。规划器固定抓取 XYZ，在接近锥内搜索工具方向，用标定相机的图像轴和重力方向约束画面水平，再对抓取及预抓取位姿做多起点 IK，并按关节行程、限位余量和奇异性排序。返回 `state: feasible/unreachable`、最多三个候选的 `joint`、`pregrasp_joint`、TCP 位姿、误差及分数。无相机标定时拒绝规划；规划不改变当前机械臂目标和地图跟踪。候选仅验证端点 IK 和关节限位，`collision_checked`、`path_checked` 均为 `false`；执行前仍须检验环境碰撞和完整路径，不能将候选关节角直接视为安全抓取轨迹。

跟踪不约束 TCP 的 `xyz`。单 RM 机型有腕部相机标定时，先使工具 `+z` 轴从腕心（关节 4/5 交点）指向目标，让相机光轴尽量看到目标；视线进入 35° 视锥后，沿重力水平投影把期望工具偏离水平角限制为 25°。该投影和水平抓取共用几何定义；若再倾斜会使目标离开相机视锥，则保持当前姿态，报告尚未收敛。图像横轴相对重力方向计算画面倾斜，并在指向的零空间中调平。无相机标定时沿用无滚转姿态目标，`desired_rpy` 才有值。目标可以超出机械臂的触及范围，只要方向可达。

控制器使用角速度雅可比和阻尼最小二乘求解，不以完整 6D 位姿 IK 为目标。有相机标定时，指向是高优先级的两个角度约束，画面水平是其次级约束；关节限位使用活动集处理，关节目标逐拍限速。相机距目标不足 5 cm 时禁止进一步靠近；理想观察距离只增加靠近阻力，不单独驱动后退。收敛后保持固定关节目标，不持续执行关节居中或腕心位置正则。目标过近（小于 5 cm）时报告 `target_too_close`；水平投影退化时报告 `horizontal_target_too_close`；画面竖直导致水平线不可定义时报告 `horizon_undefined` 并仍允许指向；无法继续改善时报告 `tracking_stalled` 并保持当前目标。无相机标定时使用原有无滚转求解，目标方向接近正上或正下时保持上一拍 `yaw`。

`tracking` 观测返回 `enabled`、`frame`、`aim_frame: "tool"`、`target`、`desired_rpy`、`target_distance_m`、`camera_distance_m`、`pointing_error_rad`、`target_pointing_error_rad`、`tool_vertical_deviation_rad`、`optical_error_rad`、`horizon_error_rad`、`orientation_error_rad`、`converged` 和 `reason`。`target_distance_m` 是腕心到目标的距离；`pointing_error_rad` 是实测工具 `+z` 与受水平约束的期望方向的夹角，`target_pointing_error_rad` 是它与腕心到目标的真实方向的夹角，`optical_error_rad` 是相机光轴与相机到目标方向的夹角。无相机标定时新增三个角度字段为 `null`。有相机标定时 `horizon_error_rad` 是画面倾斜角，`orientation_error_rad` 是它与期望方向误差的合成值，两者均不超过 0.02 rad 才算收敛；无相机标定时 `horizon_error_rad` 为 `null`，`orientation_error_rad` 是到无滚转姿态的完整转角。

### 地图目标跟踪

单 RM 机型在 `robot` 级提供 `track_map_target`，把目标锚定在 `map` 坐标系，并在导航期间持续换算回 `arm_base` 后驱动上面的姿态内环。目标有两种输入形式：`{"frame": "map", "point": [x, y, z]}` 直接给出地图坐标；`{"frame": "arm_base", "point": [x, y, z]}` 使用当前地图定位把来自深度相机/手眼的相对点转换为地图点后再开始跟踪。`target: null` 取消跟踪并清空待执行机械臂目标。

`T_base_arm` 必须使用现场标定的安装外参，包含臂基座相对底盘的完整旋转与平移；底盘的 `map_pose` 按平面位姿 `(x, y, theta)` 解释。侧装机械臂不能省略安装旋转，z 也不保证在两种坐标间保持不变。初始锚定与导航中的换算为：

```text
p_map = Rz(theta) @ p_arm + [x, y, 0]
p_arm = Rz(-theta) @ (p_map - [x, y, 0])
```

机器人进程用后台线程按 10 Hz 读取并缓存 `base.map_pose`，避免在 30 Hz 控制拍里同步调用厂家接口。缓存的 `map_pose` 超过 1 s 未更新、定位无效、或 `current_floor` 与锚定时不一致时，不更新机械臂目标；`map_tracking.status` 分别报告 `map_pose_stale`、`map_pose_unavailable`、`map_pose_invalid` 或 `floor_changed`。地图目标只对当前地图有效，切换地图后需要重新锚定。

`robot.track_map_target` 与 `base.navigate_to_pose` 并行运行。跟踪期间收到 `arm` 的 `joint_target`、`joint_delta`、`pose_target`、`pose_delta`、`tcp_delta` 或 `track_target` 时，先取消地图跟踪再执行新的机械臂命令；`gripper_target` 不影响地图跟踪；`robot reset` 和机器人软停会取消地图跟踪。机械臂侧仍通过 `arm.tracking` 报告工具轴指向与画面水平状态；`map_tracking.status` 报告地图锚点、最近换算的 `arm_base` 目标、缓存的 `map_pose`、缓存年龄和转换原因。

## Piper 机械臂

`joint_target` 接收 6 个关节角的绝对目标，`joint_delta` 相对当前目标增加 6 个关节角。`pose_target` 接收 `[x, y, z, roll, pitch, yaw]` 的绝对位姿，`pose_delta` 相对当前关节目标的正解位姿增量；姿态角归一到 `[-π, π)`。位姿操作先做 IK，成功后与关节操作共用逐拍限速下发。`gripper_target` 接收 `[0, 1]` 的归一化开合值。运动学、限位和失败语义见 [位姿求解器](./robot_pipeline_cartesian.md)。

控制模式、MIT 参数、重力前馈和最大关节速度按每个控制器独立配置，见 [MIT 参数](./robot_pipeline_mit_profiles.md) 与 [重力前馈](./robot_pipeline_impedance.md)。

## WATER 底盘

`navigate_to_pose` 接收地图坐标目标，由厂家 `/api/move` 接口执行。请求只表示目标已接受；`navigation_status` 观测表示执行进度和结果。该操作适用于长距离地图导航，不用于 0.1 m 量级的微调。

`move_delta` 以接受命令时的底盘位姿为基准执行短距离相对移动，不调用厂家全局规划器。目标字段为 `forward_m`（沿当前车头方向，前进为正）、`left_m`（沿当前车体左侧，左为正）和 `turn_rad`（相对当前朝向，逆时针左转为正），可选 `timeout_s`。请求描述相对起始位姿的最终位姿，控制器读取 `map_pose` 作为反馈，按 10 Hz 持续发送 `/api/joy_control`，并在完成、超时、停滞、急停、取消或通信异常时发送零速。WATER 底盘只能前后行驶和原地转向，因此 `left_m` 或斜向位移通过“对准行进方向、直线行驶、转到目标朝向”的非完整约束动作实现，不产生横向滑移。控制器默认限制单次平移距离、转角、线速度、角速度和执行时间；超出范围、地图定位不可用或底盘处于急停状态时拒绝执行。

`move_delta_status` 观测返回相对移动的状态、目标位姿、当前阶段、最近位姿、最终误差和原因；任务尚未执行时状态为 `idle`。`stop` 取消当前 `navigate_to_pose` 或 `move_delta` 并发送零速。同一底盘控制器内两类运动互斥，运行中提交另一类运动返回冲突。`map_pose`、`maps` 与 `current_map` 继续作为只读观测。底盘不暴露任意持续速度控制操作。

通用命令格式与批量语义见 [组件命令契约](./robot_pipeline_action_layouts.md)。
