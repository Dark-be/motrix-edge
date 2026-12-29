# robot-pipeline

机器人进程直接装配具名控制器和传感器，并通过 HTTP 把操作、观测和流暴露给 Edge。机器人级逻辑负责遥操作、跨组件协同和该机型的录制映射。架构契约见 [机器人控制器与传感器架构](../wiki/design/robot_assembly.md)。

## 机型与配置

包内示例位于 `src/config/`：

-   `dual_piper.yml`：双 Piper 主从臂与三个 RealSense 相机；支持 ACT MCAP 录制。
-   `dual_alicia_piper.yml`：双 Alicia 主臂、双 Piper 从臂及三个相机；支持 ACT MCAP 录制。
-   `single_piper.yml`：单 Piper 主从臂。
-   `mobile_base.yml`：WATER 轮式底盘导航。
-   `single_rm_mobile.yml`：RM65 单臂、WATER 底盘与可选腕部 RealSense；现场填写机械臂 TCP 偏移、底盘地址和 UDP 监听端口。
-   `test_robot.yml`：无需硬件的双臂三相机演示机型，头部相机提供合成深度。

`robot.controllers` 和 `robot.sensors` 以组件名为键。每个控制器自行解析端口、MIT、重力、IK 和限速配置；执行臂的 `control.init_joint` 是 `robot reset` 提交的六关节目标，可在机器档案中单独覆盖。每个相机自行解析分辨率、帧率及深度对齐设置。机器档案放在 `$MOTRIX_ROBOT_PIPELINE_DIR/config/robot/<machine>.yml`，按配置树深合并，适合填入现场端口和相机序列号。缺少必需连接参数时启动会报错。

## 启动

在本目录执行：

```bash
uv sync
bash scripts/start.sh dual_piper --machine pc16
# 离线演示：无需机器档案或硬件
bash scripts/start.sh test_robot
# 或
uv run python src/server/robot_server.py --config mobile_base --machine rm01
```

单臂移动机器人可将现场接线写在 `$MOTRIX_ROBOT_PIPELINE_DIR/config/robot/rm01.yml`：

```yaml
robot:
    controllers:
        arm: { host: 192.168.10.18, port: 8080, udp_port: 8089, tcp_offset_m: [0.0, 0.0, 0.20] }
        base: { host: 192.168.10.20, port: 31001 }
    # 启用腕部 D435 时再添加以下传感器；序列号换成现场值。
    sensors:
        camera/wrist:
            driver: realsense
            serial: "<D435 serial>"
            stream:
                color: { width: 640, height: 480, fps: 30 }
                depth: { width: 640, height: 480, fps: 30, alignment: aligned_to_color }
    calibration:
        frames: calibration/single_rm_mobile_frames.json
        camera_name: cam_wrist
        gravity_down_arm: [-1, 0, 0] # 此侧装机型；其他安装方向必须修改
    scene:
        camera: camera/wrist
```

上述地址仅示意。`tcp_offset_m` 是 TCP 在法兰系中的位置，单位为米，必须为三个有限数；RM65 与闭合 EG2 夹爪当前取 `[0.0, 0.0, 0.20]`，即沿法兰 `+z` 伸出 20 cm。先确保 RM 控制器将 UDP 关节状态推送至 Edge 主机的 `udp_port`，然后运行 `bash scripts/start.sh single_rm_mobile --machine rm01`。不接相机时删去档案中的 `sensors` 和 `scene`；静态 `calibration` 可独立保留，用于调平和局部抓取 IK（设为 `null` 则禁用），机型示例默认不装相机。启用腕部相机时，`camera/wrist` 提供 `intrinsics` 观测和 color/depth 流，`scene` 提供同一帧组的 `snapshot`；`scene.snapshot` 以 base64 返回 color/depth，并附带内参、机械臂关节与法兰/TCP FK、手眼变换和底盘 `map_pose`，适合停稳后的低频观察，不替代高频流。真机控制指令需要经 Edge 租约入口提交；本地调试可直接调用机器人进程 `/v2/commands`。先查询 `/v2/observations?component=arm&name=joint`、`/v2/observations?component=arm&name=pose` 与 `/v2/observations?component=base&name=map_pose`，再提交小幅臂目标或地图内导航目标。

机器人进程本地调试示例（用 `current_map` 和 `map_pose` 的实测值替换导航目标）：

```bash
# 状态读取
curl 'http://127.0.0.1:8090/v2/observations?component=base&name=current_map'
curl 'http://127.0.0.1:8090/v2/observations?component=arm&name=joint'
curl 'http://127.0.0.1:8090/v2/observations?component=arm&name=pose'
curl 'http://127.0.0.1:8090/v2/observations?component=arm&name=tracking'
curl 'http://127.0.0.1:8090/v2/observations?component=map_tracking&name=status'

# 单条臂目标示例
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"arm","operation":"joint_target","target":[0,-1.5708,0,0,0,0]}'
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"arm","operation":"tcp_delta","target":[0,0,0.05,0,0,0]}'

# 长距离地图导航
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"base","operation":"navigate_to_pose","target":{"map_id":"<current_map.map_name>","floor":1,"x":0.5,"y":0.5,"yaw":0,"timeout_s":30}}'

# 短距离底盘相对移动：前进 0.10m，最终朝向相对当前左转 30°，不调用 /api/move
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"base","operation":"move_delta","target":{"forward_m":0.10,"left_m":0.0,"turn_rad":0.5236,"timeout_s":20}}'
curl 'http://127.0.0.1:8090/v2/observations?component=base&name=move_delta_status'

# 导航期间持续对准 arm_base 下的相对目标
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"arm","operation":"track_target","target":[1.0,0.0,0.6]}'
curl 'http://127.0.0.1:8090/v2/observations?component=arm&name=tracking'
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"arm","operation":"track_target","target":null}'

# 把深度相机给出的 arm_base 点锚定到 map，并由机器人自动换算跟踪
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"robot","operation":"track_map_target","target":{"frame":"arm_base","point":[1.0,0.0,0.6]}}'
curl 'http://127.0.0.1:8090/v2/observations?component=map_tracking&name=status'
curl -X POST 'http://127.0.0.1:8090/v2/commands' -H 'Content-Type: application/json' \
  -d '{"component":"robot","operation":"track_map_target","target":null}'
curl 'http://127.0.0.1:8090/v2/observations?component=base&name=navigation_status'
```

关节和跟踪示例只说明报文形式，执行前应使用当前关节读数及现场安全空间确认目标；导航坐标和楼层必须取现场地图中的有效值。`robot.track_map_target` 必须配置现场标定的 `robot.map_tracking.T_base_arm`，结合当前 `map_pose` 的平面 `x/y/theta` 换算目标；后台按 10 Hz 缓存地图位姿，超过 1 s 未更新会保持机械臂目标并在 `map_tracking.status` 报告原因。

必须显式选择机型；交互终端可直接运行 `bash scripts/start.sh` 从菜单选择。服务器和 Edge 使用相同主机与端口配置。`MOTRIX_ROBOT_PIPELINE_CFG` 可设置默认机型，`MOTRIX_ROBOT_PIPELINE_MACHINE` 可设置机器档案。

默认不输出逐请求的 Uvicorn access 日志（包括高频 `/v2/health` 探测），启动与错误日志仍显示在终端。设置 `MOTRIX_EDGE_LOG_FILE=1` 后，access 日志写入运行目录的 `logs/uvicorn.log`，不会刷终端。

## 操作与观测

Edge 从 `/v2/discover` 获取组件名称和操作名，通过 `/v2/commands` 发送 `{component, operation, target}`，通过 `/v2/commands/batch` 依次发送多个目标。`/v2/observations` 返回 JSON 状态，`/v2/streams` 返回相机二进制帧。批量提交不是硬件原子事务；失败响应指出已接受项和失败项。

Piper 臂支持 `joint_target`、`joint_delta`、`pose_target`、`pose_delta`、`gripper_target`，位姿以法兰为点。RM65 臂支持同一组操作，并把 `pose`、`pose_target`、`pose_delta` 的位姿点改为 `tcp_offset_m` 定义的 TCP；额外的 `tcp_delta` 在当前 TCP 系下合成六维增量，`+z` 为夹爪前进方向，`droll/dpitch/dyaw` 分别绕当前 TCP 的 `x/y/z` 轴旋转。`track_target` 接收 `arm_base` 下的三维相对目标，持续把工具 `+z` 轴对准目标，并在配置工具相机标定后按重力方向调平画面；TCP 的 `xyz` 自由，可通过 `tracking` 观测查看指向误差、画面倾斜误差和收敛状态。单 RM 机型的机器人级 `track_map_target` 可把 map 点或当前 `arm_base` 点锚定到地图，导航期间自动换算回 `arm_base` 并更新 `track_target`；`map_tracking.status` 报告缓存的 `map_pose`、换算目标、缓存年龄和失效原因。姿态目标在控制器内做 IK 后逐拍限速下发。WATER 底盘支持 `navigate_to_pose`、`move_delta` 和 `stop`：长距离地图导航使用厂家 `/api/move`，短距离搜索和对准使用 `move_delta` 以 10 Hz 通过 `/api/joy_control` 闭环执行并在结束时发送零速，避免全局规划器对微小目标的绕行。`navigation_status` 和 `move_delta_status` 分别报告两类运动的状态。机器人级 `teleop` 操作处理主从臂映射。采集机型使用 `/v1/capture/*` 控制 episode，并继续写 `observations/qpos`、`action` 和相机图像 MCAP 话题。

## 检查

```bash
uv run ruff check src scripts tests
uv run pytest
```

硬件连接、导航到位和真实采集吞吐需要在对应设备上验证。

## 真机与仿真共用的像素定位

先读取 `GET /v2/observations?component=scene&name=snapshot`，从返回的 `value` 获取 `snapshot_id`、彩色图及深度查询元数据。在该彩色图的原始分辨率下选择整数像素，再提交：

```json
{
    "component": "robot",
    "operation": "pixel_to_point",
    "target": {
        "snapshot_id": "从快照返回值获取",
        "u": 160,
        "v": 120,
        "frame": "arm_base"
    }
}
```

机器人服务入口为 `POST /v2/commands`；通过 Edge 时沿用现有具名命令路由和租约。`frame` 支持 `camera`（光学坐标：右、下、前）和 `arm_base`（机械臂基座系）。返回 `point`、`depth_m`、`length_unit: "m"`、像素、快照 ID 和深度时间戳；不执行运动，也不提供仿真物体真值。物体表面点不是完整抓取位姿；上层应根据任务选择并验证后续动作。

快照最多缓存 8 帧、保留 30 秒，断开后清空；查询只使用该快照的深度和标定，不重新取图或读取当前机械臂位姿。无效深度、越界、未知/过期 ID、未对齐深度、缺少深度比例、超过 50 ms 的 RGB/深度时间差、采集期间机械臂运动都会明确报错。图像缩放后需要先把像素换算回原分辨率。支持无畸变、Brown-Conrady 和 Inverse Brown-Conrady，其他畸变模型明确拒绝；运动检查并不等于硬件时间同步，真机请停稳后取图。

真机需启用深度并设置 `alignment: aligned_to_color`，`depth_scale_m` 从设备读取；仿真默认开启对齐深度。深度流同为 PNG/`16UC1`，头字段包含 `X-Depth-Scale-M`、`X-Depth-Invalid-Value: 0`、`X-Depth-Alignment`、`X-Timestamp-Ns`；Edge 保留这些字段。解码后 `depth_m = raw_depth * depth_scale_m`，不能默认所有设备单位都是毫米。真机的 `scene.snapshot.images.depth` 也包含比例与无效值定义；仿真快照按所选像素查询深度。

多个像素可通过 `pixels_to_points` 一次查询：target 为 `snapshot_id`、`pixels: [[u, v], ...]`（1–64 点）和 `frame`，返回 `samples`。无效深度只在对应 sample 返回 `error`；其余快照或参数错误使整个请求失败。真机从缓存深度图采样，仿真对截图时刻冻结的完整场景计算射线；两者坐标与单位契约一致。

## 单 RM 到位与抓取对位反馈

单 RM 有限机械臂动作（`joint_target`、`joint_delta`、`pose_target`、`pose_delta`、`tcp_delta`）的接受结果包含 `move_id`。等待方轮询 `arm.move_status`，首先比较 ID，再处理 `accepted/running` 或末态 `succeeded/canceled/failed/timed_out`；ID 不一致表示动作已被替换或连接已重建，不能等待新动作后把成功归给旧动作。观测使用现有 `GET /v2/observations?component=arm&name=move_status`，Edge 通用观测路由直接透传。RPent 的等待封装可按此契约实现，无须刷新图像。

默认到位条件为所有实测关节误差不超过 0.05 rad，且新样本在 0.2 s 内相对稳定基准的变化不超过 0.002 rad；限速目标也必须已下发至终点。重复同一 UDP 样本不能完成动作，超过 0.5 s 的反馈不可用于成功判定。超时由 `controllers.arm.control.move_timeout_s` 配置，默认 30 s，超时后取消继续下发该目标；这不替代硬件急停。仿真期限使用物理时间。状态包含误差、实测关节、反馈有效性、已用时间及稳定时长；末态保存的是完成时结果。仿真水平伸直姿态约 0.016 rad 的重力稳态误差处于该容差内；仍须满足稳定时长，不能只据“已停止变化”宣称到位。

## 单 RM 工具与底盘对位

`arm.grip_center` 返回当前夹持中心、工具轴及几何来源。真机目前使用配置 TCP 近似，仿真使用指垫几何；`finger_spacing_m` 只在有实测来源时有值。这是几何观测，不判定是否夹到指定物品。

`robot.prepare_level_tool` 接收停稳后测得的 `arm_base` 点，选择接近该点高度、工具轴近水平的关节姿态，并返回 `move_id` 和预计底盘前进量。调用方按 `arm.move_status` 中同一 `move_id` 等待到位，再重新测量目标。该操作只准备工具高度和姿态，不把目标平面坐标当作机械臂 IK 终点。无可行姿态时应重新测量或调整升降台。

`robot.align_base_to_tool` 接收新的 `arm_base` 点及可选 `surface_offset_m`（0–0.03 m），根据当前夹持中心计算短距离直行底盘动作；返回 `ready`、`move` 或带原因的 `reposition_required`。`move` 含底盘命令回执，调用方等待 `base.move_delta_status` 后重新测量。侧向、工具高度或姿态不合适时不会猜测绕行路线。操作需要底盘、升降台、机械臂停稳，并有 `T_base_arm` 标定。

这些接口只提供单步几何和执行结果。选取商品、连续观察、夹爪闭合、回撤以及确认物品是否仍在夹爪之间由任务层编排。机械臂端点求解与短距离底盘动作不检查完整碰撞路径。
