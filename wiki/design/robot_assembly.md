# 机器人装配与组件契约

## 摘要

机器人是具名控制器与传感器的装配体。组件声明自己实际提供的操作与观测；机器人只负责组合、生命周期、命令仲裁和录制。机械臂向量策略、遥操作、导航和图像流是可选能力，不是所有机器人必须满足的基类条件。

## 目标

-   单臂、双臂、轮式底盘及其组合由同一装配结构表达；纯底盘无需伪造关节、夹爪或相机。
-   新增组件时只注册组件及其配置，不修改机器人核心的设备类型判断。
-   操作有明确归属、输入结构、执行方式和状态；观测有名称、类型、坐标系、时间和来源。
-   机器人层统一管理录制的开始、结束和流选择；没有录制能力的组件不需实现录制方法。
-   机器档案只覆盖现场差异，不能默默填充安全相关参数。

## 拓扑

```text
RobotAssembly
├── controllers["arm/left"]  → PiperArmController
├── controllers["arm/right"] → PiperArmController
├── controllers["base"]      → WaterBaseController
├── sensors["camera/head"]  → RealsenseSensor
├── compositions            → 机型明确实现的跨组件行为（如 dual_piper_teleop）
└── recorder                → 机器人层选择观测流并管理 episode
```

组件名称是稳定身份；`kind` 仅用于分类，不驱动分发。组件声明操作目标的 JSON Schema、任务/取消语义，以及观测名称、可选值结构、坐标系和读取方式。装配层检查名称唯一、实现存在、机型组合的依赖齐全，再生成 discover 清单。`ready` 表示各组件已完成 `connect()`；设备通信健康仍需组件主动检查或从操作结果判断，不能仅凭静态清单推断。

`Controller` 封装设备连接、执行、状态与软停。机械臂组件自己管理关节限速、MIT 参数、IK 与关节状态；底盘组件自己管理导航任务和地图定位；其它执行器使用同一接口。`Sensor` 管理连接、采样与流参数（分辨率、帧率、深度对齐等）。机器人不解释组件专属参数，也不预设所有组件需要控制循环。

机器人定义跨组件能力，且必须提供实现。例如双 Piper 的主从映射与接管状态属于 `DualPiperRobot`，它读取主手并向从手提交目标；通用装配层不知道主手、夹爪或遥操模式。组合能力声明其组件依赖和资源占用，避免仅凭两个能力名称猜测支持遥操。

## 命令与观测

命令按 `component`、`operation`、`target` 路由。短目标返回 `accepted`，长任务返回 `task_id`；任务状态可查询和取消。所有写命令先经过机器人层的唯一写者与资源仲裁，再委托组件执行。一个组件的任务不占用其他组件的控制拍；跨组件原子动作只有机型明确实现时才声明。底盘只提供导航目标，不强制提供短时速度接口。

观测按组件读取。当前 JSON 观测经 `/v2/observations` 查询；相机颜色 JPEG 与深度 PNG 经 `/v2/streams` 二进制返回，Edge 对应代理 `/v1/components/observations` 与 `/v1/components/streams`。清单标明 `json` 或 `stream`、可用通道和可选值结构。相机流带可取得的时间戳，深度流还带对齐方式和 `16UC1` 编码；实际深度尺度应另从相机标定获取。不同通道的单独请求不保证同一帧组。`observations/qpos`、`action` 只属于旧机械臂策略契约，不是通用机器人必备键。WATER `map_pose` 明确标注供应商地图位姿、有效性、来源时间和接收时间，不能冒充里程计。

Edge 不维护每个机型一套硬件语义。它消费组件清单、健康、观测与命令结果，并负责租约、会话和策略调度。策略声明自己需要的观测与操作；无法满足时在启动前拒绝。现有固定维度机械臂策略是一种消费者，不能定义机器人基类的结构。

## 配置与机器档案

机型配置按组件名称组织：

```yaml
robot:
    type: dual_arm_teleop
    controllers:
        arm/left:
            driver: piper
            port: can_left
            control:
                mode: mit
                max_joint_speed_rad_s: 3.14
                mit: { profile: default }
        arm/right:
            driver: piper
            port: can_right
            control:
                mode: mit
                max_joint_speed_rad_s: 3.14
                mit: { profile: default }
    sensors:
        camera/head:
            driver: realsense
            serial: ""
            stream:
                color: { width: 640, height: 480, fps: 30 }
                depth: { width: 640, height: 480, fps: 30, alignment: aligned_to_color }
```

机器档案沿用[机器档案](./robot_pipeline_machine_profile.md)的深合并规则，按组件名覆盖 `port`、`serial` 等现场值。明确声明的空值或缺少必填连接信息在启动时失败。类型、控制模式、限速和 MIT 参数在机型配置中给出且逐组件校验；机器档案可显式覆盖，但不根据其他组件隐式复制。配置解析与组件工厂是单点，机器人子类只定义组合逻辑和默认组件拓扑。

## 录制边界

机器人配置的 `recording.streams` 显式列出组件、观测、可选通道和采样频率。机器人层管理 episode 生命周期；每条选定流独立采样，JSON 观测写 JSONL、图像写独立文件，`meta.json` 保存流清单和业务元信息。导航不会自动录制；若需要定位轨迹，必须显式选入。这个通用 recorder 不承诺旧 ACT/MCAP 数据格式，旧采集链路仍在机械臂专用运行时。

## 当前边界

装配式机器人已接入 Edge 的发现、组件命令、任务状态、观测、图像流及机器人层录制命令。固定关节向量的旧采集/推理会话仍使用机械臂专用适配器；装配式机器人的通用策略会话与能力需求校验尚未接入。WATER 导航使用厂家地图目标 API，真机地图、定位、任务状态和停止行为须现场验收。机械臂、主手及相机也尚未做真机验证。

## 实施顺序

先建立独立的装配核心与组件契约，再迁移一个机型和它的观测/命令路径；然后迁移双 Piper 遥操、相机与录制，最后把 Edge adapter 改为消费动态清单。旧机械臂运行时可在迁移期间保留在单独类中，但不得继续作为新机型的基类。所有步骤以真实配置、发现结果和离线设备替身做端到端测试；真机连接与运动另行验收。
