# 机器人控制器与传感器架构

## 摘要

机器人直接持有具名 `controllers` 和 `sensors` 字典。控制器执行目标并提供状态，传感器提供观测和流；机器人子类实现遥操作、协同控制与录制映射。Edge 按名称转发命令与观测，不要求机器人进程生成 LLM 工具描述。

## 目标

-   单臂、轮式底盘、双臂及其组合使用同一种机器人底座；底座不预设关节、相机或导航。
-   设备配置与能力在对应控制器或传感器内定义，不另设 `Component` 包装层或空的机器人继承层。
-   机型直接持有两个字典，按名称索引设备；跨设备逻辑和采集映射属于机型。
-   采集机型继续生成既有 ACT MCAP 话题及 JSON 元信息；导航不自动参与采集。单臂和双臂遥操机型各自选择录制映射。

## 结构

```text
BaseRobot
├── controllers["arm/left"] → PiperController (关节目标、限速、IK、硬件通信)
├── controllers["base"]     → WaterBaseController → WaterNavigation (厂商导航)
└── sensors["camera/head"] → RealsenseCameraSensor → RealsenseSensor (采样驱动)

AliciaTeachController → 采样子进程 → AliciaController (SDK 通信)

DualPiperRobot / DualAliciaPiperRobot / SinglePiperRobot (TeleopRobot)
├── controllers / sensors: 在机型构造函数中直接装配
├── teleop: 主臂状态映射到从臂目标
└── capture: 机型专属的标准 MCAP 数据映射

MobileBaseRobot (BaseRobot)
└── controllers["base"] → WaterBaseController

SingleRmMobileRobot (BaseRobot)
├── controllers["arm"]  → RmController (TCP JSON + UDP 状态、限速、IK)
├── controllers["base"] → WaterBaseController
└── sensors["camera/wrist"] → RealsenseCameraSensor（可选）

TestRobot (BaseRobot)
├── controllers["arm/left", "arm/right"] → TestArmController
└── sensors["camera/head", "camera/left_wrist", "camera/right_wrist"] → TestVisionSensor
```

`BaseRobot` 只负责字典、连接与断开、具名路由、批量目标提交、控制拍和软停。设备参数、限速、IK、导航和相机流设置由设备类解释。机型类直接选择并实例化设备；工厂只根据 `robot.type` 选择机型，不维护第二份 driver 注册表。遥操作的采样与映射可由单臂和双臂机型共享，但配对拓扑属于具体机型配置。

配置中的 `driver` 是显式设备类型断言，组件构造时必须与机型实际装配的设备类一致；它不另行驱动工厂选型。

离线演示机型使用同一装配和 HTTP 契约。虚拟臂保存确定性的关节、夹爪状态，并在控制拍内按配置限速趋近目标；虚拟相机生成随帧变化的彩色图像，头部相机可提供与彩色图像对齐的合成深度。它不模拟硬件噪声或真实动力学，也不伪装成可录制的遥操作机型。

Piper 控制器直接保存目标并执行限速控制拍，同时保留 CAN SDK、IK、MIT 和重力前馈能力；不再另设机械臂组件包装类。Alicia 示教臂控制器直接暴露观测，其采样子进程独立持有 SDK 客户端，避免阻塞机器人控制线程。

控制器声明操作与 JSON 观测名，传感器声明 JSON 观测和流通道。这些名称只供进程间路由使用，目标格式由实现代码持有。机器人子类可以声明少量机器人级操作，例如 `teleop`。不提供 `Operation`、`Observation` 或通用 `Component` 对象，也不提供给 LLM 的参数描述 JSON。

## 代码边界与目录

-   `robot/` 根目录保留机型装配入口与共享机器人底座。
-   `robot/composition/` 保存跨组件协作：地图目标换算、场景快照和遥操作录制映射。机型负责构造、连接与取消；协作逻辑通过回调或最小读接口访问组件，不依赖厂商实现。
-   `robot/controller/` 保留控制器入口；`rm/`、`water/`、`piper/`、`alicia/` 收纳各自的算法、协议和 SDK 通信。臂基座系指向、IK、关节限位与局部抓取候选求解仍属于机械臂，地图跟踪属于机器人。
-   `robot/sensor/` 保留设备组件；`drivers/` 收纳底层图像采样。计算型场景观测属于组合层，通过同一 Sensor 观测契约对外提供，不新增设备包装层。
-   通用运动学、动力学、标定继续独立。静态工具相机标定不依赖在线图像；场景快照额外要求相机组件。

## 命令与观测

命令 `{component, operation, target}` 按组件名查控制器字典；`component: robot` 交给机器人子类。导航与关节目标使用同一入口，返回接受结果；完成状态由控制器观测读取。批量命令依次提交，失败时返回已提交项和失败项，不声称硬件原子性。跨组件同步由机型实现。

JSON 观测按名称读取，图像通过独立二进制流读取。发现结果只列出名称、操作和可读通道，供 Edge adapter 路由。Edge 继续负责统一入口、租约和会话；LLM 侧可自行从代码或 adapter 建立工具上下文，结构化命令经 Edge 下发。

`robot reset` 经 Edge 转发到机器人进程。机器人底座逐个调用控制器的复位动作；机械臂控制器从自己的 `control.init_joint` 读取目标，经已有 `joint_target` 与限速控制拍移动。未配置初始关节的控制器不动作，底盘也不因机械臂复位而移动。复位是提交目标，不等待到位；它不在 Edge 再维护一份关节 home 常量。

## 配置与录制

每个执行臂可在 `control.init_joint` 配置六关节初始目标；机器档案以整个列表覆盖机型默认姿态。

机型配置在 `robot.controllers` 和 `robot.sensors` 中按名称列出连接、控制或流参数。机器档案按原有合并规则填充现场端口和序列号。每个设备只解释自己的配置。录制机型把从臂关节、夹爪、实际下发动作和相机映射到既有 `observations/qpos`、`action` 和图像话题；通用底座不定义录制布局。服务器只有装配式契约入口，不再分流到旧 `ArmRobot`/`BaseEnv` 运行模式。

现有外参数据按机型分别保存在 `robot-pipeline/src/config/calibration/dual_piper_frames.json` 与 `robot-pipeline/src/config/calibration/single_rm_mobile_frames.json`。前者的 `world` 是左臂基座，后者的 `world` 是 RM65 臂基座，都不能作为其他机型的默认坐标系。单 RM 机型通过 `robot.calibration` 选择后者的 `T_flange_cam`，供相机调平、局部抓取 IK 和 `scene.snapshot` 共用；快照组合当前关节 FK，其他机型不会自动使用该文件。地图到臂基座的变换仍需独立标定。

## 验收边界

离线验证字典装配、命令和观测路由、双臂遥操作、采集格式与 Edge 代理。WATER 导航、机械臂限速、相机深度和实际采集吞吐仍需真机验收。

## 运动学资源与依赖

RM65 与 Piper 共用延迟初始化的 Motrix FK/IK 后端，模型按 `mjcf/arm/` 与来源资源分层。真机仅关节控制不加载运动学引擎；启用笛卡尔控制、相机调平或抓取规划时安装 `robot-pipeline[kinematics]`。模型布局在源码与 wheel 安装中保持一致。

## RGB-D 与快照像素定位

仿真与真机共用 RGB-D 契约：深度为光学 Z 距离，`16UC1` PNG，0 表示无效，并通过 `depth_scale_m` 显式声明每个整数单位的米制比例。仿真深度与彩色图对齐，使用同一物理状态生成；内部射线命中碰撞体，近似误差必须在资源说明记录，不向 Agent 返回物体真值。真机比例从深度设备读取，不假设毫米。

单 RM 机型提供共享组合操作 `pixel_to_point`，只接受具名 `scene.snapshot` 的快照 ID 和整数像素，输出相机或机械臂基座系坐标。快照缓存有数量和时间上限，保存对应深度、内参及外参；查询不读取最新位姿。未对齐深度、未知比例、无效深度、过期快照、采集期间机械臂移动和不支持的畸变模型必须明确拒绝。该操作仅计算坐标，不下发运动。

## 有限动作到位反馈

单 RM 的有限机械臂目标返回唯一 `move_id`，通过 `arm.move_status` 读取最新动作。到位依据连续新鲜实测关节样本的误差与稳定时长，不依据发送目标；观测不推进控制。停止、持续指向或新有限目标会取消尚未完成的动作，等待方必须核对 ID，不能把后续动作成功当作原动作完成。过期反馈不允许成功，动作超时停止继续下发该目标。真机按单调时间、仿真按物理时间推进期限。末态保留至下一动作，完成不代表碰撞安全或抓取成功。

## 底盘短距离相对移动

WATER 相对移动在目标附近以位置容差和稳定反馈结束，避免微小误差触发反复转向。运动偏离起点到目标的线段超过 0.10 m 时停止并返回 `off_route`；调用方重新观察后决定下一动作，不由控制器绕行接近。

## 工具高度与底盘对位

单 RM 机型提供与任务无关的局部能力。`arm.grip_center` 报告当前夹指中心、工具轴、
几何来源与可用的夹指间距；真机使用标定 TCP 近似，仿真读取夹指网格中心。
`prepare_level_tool` 接受 `arm_base` 目标点，选取目标高度附近可达的近水平工具姿态，
返回机械臂 `move_id`、计划夹指中心和预计的底盘前向余量。该操作不把目标的水平位置
作为机械臂 IK 终点，也不自动推动底盘。它检查关节变化、关节限位、高度残差和工具倾角；
不可达时不提交运动。`align_base_to_tool` 利用新测的 `arm_base` 点、夹指中心、工具轴和
标定的 `T_base_arm` 计算局部直进量，并由底盘执行；可选的 `surface_offset_m` 表示
目标可见表面到目标中心沿工具轴的距离。超过本地对位范围、存在显著高度或横向误差时，
返回 `reposition_required`，不自动生成回退或转向路线。每次移动后必须重新测量目标。

Edge 只负责坐标、运动和反馈，不提供瓶类抓取序列、站位搜索或任务成功判断。
RPent 根据当前图像选择商品和抓取位置，组合调高、相对接近、闭合及后退观察。
夹爪闭合或开度残差不能单独证明拿到了指定商品；真机的命令回显也不能当作实测夹持。
