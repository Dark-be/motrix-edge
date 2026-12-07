# Robot Pipeline

基于 Python 的机器人数据采集与执行工具（Motphys）。

通过「机器人进程服务器（robot server）」对外提供统一的 `/v1` HTTP 指令契约与共享内存
观测，作为 **motrix-edge** 仓库中 Edge 侧 `adapter`（硬件抽象层）的真实承载端，实现：

-   **数据采集**：把每轮采集（episode）写为 Foxglove MCAP（ROS2 官方消息格式），并输出
    同名 JSON 元信息；
-   **控制**：`reset` / `execute` / `rollout` / `teleop` / `safe_stop` 指令；
-   **遥操作**：Leader→Follower / master→slave 主从跟随；
-   **策略部署 / 数据回放 / 可视化**：规划中（脚本尚未提供）。

本目录是 motrix-edge 仓库根下的独立子项目（自带 `pyproject.toml` / `uv.lock` /
`.venv`）；与 motrix_edge 的耦合**仅限契约**（HTTP 端点 / 观测键 / 共享内存布局单点定义
在 `motrix_edge.adapter`，robot server 直接复用），业务与硬件逻辑彼此不依赖。

## 目录结构

```text
scripts/
  start.sh                # 通用启动入口（交互菜单选配置 / 直接指定配置名）
  can_muti_activate.sh    # USB 物理口 → CAN 名绑定（用法见「CAN 总线配置」）
src/                      # robot-pipeline 包（src 布局，包名 config/env/robot/server/...）
  config/                 # robot server 配置 + 加载逻辑
    __init__.py           # 运行目录解析与配置加载（现场配置优先，包内示例兜底）
    *.yml                 # test_robot / dual_piper / dual_alicia_piper / single_piper
  env/                    # BaseEnv：控制/状态/逐相机/预览线程 + 命令队列 + 采集控制
  robot/                  # BaseRobot + 具体机器人 + controller / sensor
    kinematics/           # MotrixSim + Piper MJCF：正解 / 雅可比 / 逆解
  server/                 # robot_server.py 入口 + contract_server.py（/v1 契约服务器）
  collector/              # 数据采集（act_mcap：MCAP 流式写入 + 元信息 JSON）
  streams/                # 有界录制队列 + 后端锁串行化 collector 的异步 writer
  utils/                  # 工具（data_handler / load_file）
pyproject.toml / uv.lock
```

**不含 adapter/**：/v1 HTTP 端点、观测键、共享内存布局等契约**单点定义**在 motrix_edge
（`src/motrix_edge/adapter/` 的 `base.py` / `http_contract.py` / `shm_contract.py`），
robot server 经 `import motrix_edge.adapter.*` 复用，不本地拷贝。

## 架构分层

```text
Edge adapter（HTTP 指令下行 + 共享内存观测上行）   ← motrix_edge 侧薄客户端
        │  /v1/* HTTP
        ▼
robot server（contract_server：HTTP + 共享内存发布）
        │
        ▼
env（BaseEnv：控制状态拍 / 逐相机 / 预览线程 + 命令队列）
        │  30Hz 主臂目标 → 100Hz step() + 同拍 sample_state_event()；逐相机 raw RGB
        ▼
robot（BaseRobot：关节限速逼近 / 夹爪直接跟随）
        │  原子 state 事件 + 每路 image 事件
        ▼
streams（独立有界队列 → recorder writer）
        │  writer 内 JPEG 编码 / episode 写入；无 writer 时后端锁串行化 metadata / cleanup
        ▼
collector（act_mcap：写 {uuid}.mcap + 同名 JSON）
```

**多频采集 / 异步落盘**：控制 worker 按低频主臂目标逐拍限速，并在状态拍末尾
原子采样 qpos/action；每路相机读取和预览分别调度。recorder writer 独占 episode 数据写入，相机
worker 只把 raw RGB 放进各自队列；writer 不存活时的 metadata / cleanup 由 recorder 的后端锁
串行化。JPEG 编码与 MCAP/JSON 落盘都在 writer 中完成，因此磁盘抖动不会占住控制循环。
**队列 / 单写者 / 频率与诊断 / 停机语义等设计细节**见
[robot-pipeline 运行时](../wiki/design/robot_pipeline_runtime.md)（单一事实来源）。

一个 robot server 对应一个 Edge adapter：观测键（`observations/qpos` **状态向量** = 每臂「值 +
夹爪」交错、`action` **实际执行向量** = 同维同布局、`observations/images/<cam>`，机器人提供末端位姿时
另有 `observations/pose`）、HTTP 端点、共享内存布局都由
**motrix_edge.adapter** 下的契约文件单点定义；robot server 复用这些定义，env 只负责控制 robot，
不碰 HTTP / 共享内存。

## 依赖与运行前提

-   依赖 Python 3.10，使用 [uv](https://docs.astral.sh/uv/) 管理：

    ```bash
    uv sync
    ```

-   robot server import `motrix_edge.adapter.*` 契约 → 本子项目已在 `pyproject.toml` 把同仓
    `motrix-edge` 声明为 **path 依赖（editable）**，`uv sync` 会自动安装，无需手工配置
    `PYTHONPATH`；独立部署（不与本仓同目录）时，把 `[tool.uv.sources]` 中 `motrix-edge`
    的 `path` 指向自己的 motrix-edge 即可。
-   硬件可选依赖（仅在对应机器人上安装）：

    ```bash
    uv sync --extra realsense   # RealSense 相机（pyrealsense2）
    uv sync --extra v4l2        # V4L2 相机（v4l2-python3）
    uv sync --extra udev        # pyudev
    ```

## 机器人注册与配置

具体机器人实现（`BaseRobot` 子类）在 `src/robot/__init__.py` 的 `ROBOT_REGISTRY` 中注册
（类型名 -> 模块 + 类名）；配置 `robot.type` 即按此自动匹配：

| 注册类型                  | 实现                                                 | 说明                                 |
| ------------------------- | ---------------------------------------------------- | ------------------------------------ |
| `test_robot`              | `robot.test_robot.TestRobot`                         | 虚拟（无硬件，离线联调）             |
| `dual_piper_robot`        | `robot.dual_piper_robot.DualPiperRobot`              | 双 Piper 主手 + 从手 + 3 相机        |
| `dual_alicia_piper_robot` | `robot.dual_alicia_piper_robot.DualAliciaPiperRobot` | 双臂：Alicia 主手 + Piper 从手遥操作 |
| `single_piper_robot`      | `robot.single_piper_robot.SinglePiperRobot`          | 单臂 Leader+Follower 遥操作          |

`src/config/*.yml` 是**随包分发的示例**（只读、不含现场值），实际运行配置在 `<根>/config/`
（见 [机器档案](#机器档案每台机器一份)）。顶层键为 `INFO_LEVEL`（日志级别 DEBUG / INFO / WARNING /
ERROR，robot server 启动时读）、`server`（监听 host/port）、`robot`（name / type /
`max_joint_speed_rad_s` / `step_rad` / `init_joint` / `init_gripper` / `ports` / `cameras`）、
`collector` 与可选的 `streams`：

-   `test_robot.yml` —— `robot.type: test_robot`（默认，虚拟机器人无硬件）
-   `dual_piper.yml` —— `robot.type: dual_piper_robot`
-   `dual_alicia_piper.yml` —— `robot.type: dual_alicia_piper_robot`
-   `single_piper.yml` —— `robot.type: single_piper_robot`

配置和日志共用运行根目录。加载配置时现场同名文件优先，不存在则读包内示例，且不会自动复制文件。

| 环境变量                        | 作用                                       | 缺省                          |
| ------------------------------- | ------------------------------------------ | ----------------------------- |
| `MOTRIX_ROBOT_PIPELINE_DIR`     | 运行根（`config/` 与 `logs/` 都在它下面）  | `<cwd>/motrix-robot-pipeline` |
| `MOTRIX_ROBOT_PIPELINE_CFG`     | 默认机型配置名（server / `start.sh` 共用） | `test_robot.yml`              |
| `MOTRIX_ROBOT_PIPELINE_MACHINE` | 机器档案名（一般不用设，见下节）           | 目录里唯一的那份档案          |

日志与环境变量（与 motrix_edge **共用同一套变量名**，同一份仓库根 `.env`；实现各自独立）：

-   **日志级别**：只读该机型 yml 的 `INFO_LEVEL`（`DEBUG` / `INFO` / `WARNING` / `ERROR`），不写或写了
    不认识的字符串 → 代码缺省 `INFO`；**值必须是字符串**（写成 `5` / `true` 会在启动时报带键名的
    `ValueError`，不会静默降级）；**没有环境变量开关**（多一个开关就会静默盖掉 yml）；启动时经
    `set_log_level()` 解析一次，**不写 `os.environ`**；
-   **文件日志开关**：`MOTRIX_EDGE_LOG_FILE`（缺省关闭）；开启后写 `<根>/logs/`
    （`<根> = $MOTRIX_ROBOT_PIPELINE_DIR`，未设 → `<cwd>/motrix-robot-pipeline/`），与 edge 的
    `$MOTRIX_EDGE_DIR/logs/` 分开；
-   **uvicorn 日志**：与 edge 同构（`utils/logging.uvicorn_log_config`）——HTTP access 缺省
    **静默**（防长期运行刷屏）；开启 `MOTRIX_EDGE_LOG_FILE` 后 access 只写 `<日志目录>/uvicorn.log`
    （轮转 10MB × 5，纯文本），uvicorn 启动 / 错误日志始终写终端。⚠️ 只有
    `python src/server/robot_server.py`（走 `serve()`）会应用该配置；用
    `uvicorn server.robot_server:app` 启动时是 uvicorn 默认行为；
-   **裸跑（无 docker）** 复用仓库根 `.env`：`uv run --env-file ../.env python src/server/robot_server.py`。

`robot.name` 是**进程展示名**（可选，覆盖机器人类常量 `NAME`），也是 `/v1/discover` 上报给 Edge
的名字（控制台 / 状态接口显示的就是它）；不写则用机型默认名 `NAME`。同型号多台机器按机器命名
（如 `dual_piper_pc16`），便于控制台区分与采集元信息（mcap 同名 JSON 的 `robot.name`）。

## 机器档案（每台机器一份）

同型号多台机器（不同 USB 口 / 序列号 / 数据目录）**共用一份机型配置**，差异只写在各自的机器档案里。
规则（目录布局、档案名与后缀、取值优先级、内容契约、缺档语义、启动清单字段）唯一存放在
[机器档案设计](../wiki/design/robot_pipeline_machine_profile.md)；这里只写怎么用：

-   **不用起名字**：一个部署根就是一台机器，目录里只有一份档案时自动叠加（部署工具默认写 `default.yml`，名字随意）。
-   **有多份档案时必须指定**（`--machine <名>` 或 `MOTRIX_ROBOT_PIPELINE_MACHINE`），否则报错并列候选。
-   档案是一份普通 YAML，只写「这台机器不同」的键，可直接手写（示例见设计文档「机器档案的内容契约」）。
-   档案里可以预先写 `can.bindings`，但 CAN 激活脚本目前仍用它自己那份映射表（见[「CAN 总线配置」](#can-总线配置)）。

## 接入机器人

**职责边界（依赖方向：robot → controller → kinematics）**：`robot/kinematics` 是纯运动学 / 求解器
（无状态）；`PiperController` 只管**关节 / 夹爪读写 + 限位把关**，并对外提供**静态**位姿转换
（`joint_to_pose` / `pose_to_joint`）；`BaseRobot` **只有骨架**（目标状态机、逐拍限速、遥操作映射、
观测组装）；机器人类**编排**——robot 收到 `pose` 目标时自己调解算得到关节角，再进同一条控制通路。

1.  在 `src/robot/controller/` 接入机械臂控制器（需提供 `get_joint` / `set_joint` / `get_gripper` /
    `set_gripper`；要支持 `pose` 动作还需**静态** `joint_to_pose`（正解）/ `pose_to_joint`（解算，
    只解算不下发）），在 `src/robot/sensor/` 接入传感器；
2.  在 `src/robot/` 组装机器人（`BaseRobot` 子类），用**类常量**固定 obs/action 形态：
    -   `JOINT` / `GRIPPER`：`joint` 空间维度（各臂关节角拼接）与 `gripper` 空间维度（每臂 1 夹爪）
    -   `ARM_NAMES` / `ARM_CONTROLLERS`：臂名（物理顺序）与「臂 → `controllers` 键」映射——自己的取数 /
        下发按它遍历
    -   `JOINTS_PER_ARM` / `POSE_DIM_PER_ARM`：每臂关节数（6）与每臂位姿维数（6）；每臂夹爪 1
    -   `POSE`：扁平末端位姿维度（各臂 `xyz + rpy`；**0 = 不提供位姿观测**）——实现
        `get_observation_pose()` 用静态正解返回它，robot server 据此把**实测位姿**写入共享内存
    -   `GRIPPER_DEADZONE`：`DualPiperRobot` 的夹爪死区私有约定（当前为 0.2）
    -   `IMAGE_NAMES` / `IMAGES`：相机名与分辨率；带相机的机型还须声明
        `INDEPENDENT_CAMERA_READS = True` 并提供逐相机读取，见[运行时观测钩子](../wiki/design/robot_pipeline_runtime.md#观测组装单点定义在-baserobot)
    -   `SHM_NAME`：观测共享内存名
    -   `ACTION_SPACES`：支持的动作空间（四个：`joint` / `pose` / `pose_delta` / `gripper`；缺省
        `joint` + `gripper`）——控制器能解算 `pose` 时才声明它；位姿动作需实现 `_prepare_target()`，
        `pose_delta` 还依赖 `get_target_pose()`。robot server 据此校验下发 layout；Edge adapter 的
        公共能力声明由其自身已接入的契约决定
    -   `CAPABILITIES`：能力声明（capture / execute / streaming）
    -   身份常量：`NAME`（展示名缺省值，配置 `robot.name` 可覆盖）/ `ADAPTER_TYPE` /
        `ROBOT_MODEL_ID` / `ROBOT_MODEL_VERSION`
3.  在 `src/robot/__init__.py` 的 `ROBOT_REGISTRY` 中注册；在 `src/config/*.yml` 配置
    `robot.type` 即按此自动匹配。

机器人控制配置见配置文件的 `robot` 段（`name` / `type` / `max_joint_speed_rad_s` / `step_rad` / `init_joint` /
`init_gripper` / `cartesian` / `mit`）。Piper 执行臂的 MIT 参数统一放在 `robot.mit`：`profile` 可写一个档案名，
也可按执行臂名精确选择（双臂为 `left` / `right`，单臂为 `follower`）；`profiles` 定义自定义档案。每个档案必须依次提供六个
关节的 `vel_ref` / `kp` / `kd` / `t_ref`，数值须有限且 `kp` / `kd` 非负。配置在机器人构造时一次
解析，任何拼写、缺臂或危险参数都会在连接 SDK 前失败。内置 `default`（与历史参数相同、不可被
`profiles` 覆盖），配置无需重复抄写；自定义示例：

```yaml
robot:
    mit:
        profile: { left: compliant, right: default }
        profiles:
            compliant:
                - { vel_ref: 0.0, kp: 2.0, kd: 0.5, t_ref: 0.0 }
                - { vel_ref: 0.0, kp: 2.0, kd: 0.5, t_ref: 0.0 }
                - { vel_ref: 0.0, kp: 2.0, kd: 0.5, t_ref: 0.0 }
                - { vel_ref: 0.0, kp: 1.5, kd: 0.4, t_ref: 0.0 }
                - { vel_ref: 0.0, kp: 1.5, kd: 0.4, t_ref: 0.0 }
                - { vel_ref: 0.0, kp: 1.0, kd: 0.3, t_ref: 0.0 }
```

解析结果保留档案名与六关节最终值（`MitProfile.name` / `MitProfile.joints`）；每轮 episode 的
`control` 段记录实际执行臂的档案名与解析后的六关节参数。

**硬件接线参数**也在此段描述（现场接线不同时只改这里，无需改代码）：

```yaml
robot:
    ports: # 控制器端口：CAN 接口名 / 串口设备节点（键 = 实现里的 PORT_ROLES）
        left_master: m_left # 左主手（遥操作输入）
        left: left # 左从臂（执行）
    cameras: # 相机设备（键 = 实现里的 IMAGE_NAMES）：RealSense 序列号 / V4L2 设备节点
        cam_head: "" # 头部序列号：现场填写（留空 → 启动即报错，不虚构占位值）
        cam_left_wrist: "" # 左腕序列号：现场填写（留空 → 启动即报错，不虚构占位值）
```

两个子段都是**键清单由代码声明、值必填**：缺失 / 未写 / 空串都会在机器人构造时报错——代码与
示例里都不放**现场值**，也不放**占位值**（假序列号只会把错误推迟到 SDK「找不到设备」）；未知
键名 → `WARNING`（帮助发现拼写错误）。
键名分别是实现里的 `PORT_ROLES` 与 `IMAGE_NAMES`（见 `src/robot/dual_piper_robot.py`、
`dual_alicia_piper_robot.py` 与 `single_piper_robot.py`）。相机值随机型不同：**RealSense 机型
（`dual_piper_robot`）三路都是 RealSense 序列号**；Alicia 机型（`dual_alicia_piper_robot`）
的腕相机是 V4L2 设备节点。

## CAN 总线配置

Piper 机械臂经 CAN 控制。`scripts/can_muti_activate.sh` 把**机械臂插的 USB 物理口**绑定到
**固定 CAN 名**（left / right / m_left / m_right）——换设备、重启、换顺序都不用改配置。

映射表维护在脚本顶部的 `USB_PORTS`：**键** = USB 物理口 `bus-info`（`ethtool -i <canX> |
grep bus-info` 的值，如 `3-2.2:1.0`；同一物理口稳定、与设备无关），**值** =
`<目标名>:<波特率>`。换 USB 口 / 换 HUB 时 `bus-info` 会变，用 `--list` 抄一遍即可。

```bash
sudo modprobe gs_usb                             # 前提：驱动已加载（无 CAN 接口时脚本会提示）
bash scripts/can_muti_activate.sh --list         # ① 看现状 ↔ 配置对照表（免 root），抄 bus-info
sudo bash scripts/can_muti_activate.sh --dry-run # ② 预演：只打印将要执行的 ip 命令
sudo bash scripts/can_muti_activate.sh           # ③ 绑定：down → 设波特率 → 改名 → up
```

-   参数：`--list`（只读对照表，免 root）/ `--dry-run`（只打印，免 root）/ `--ignore`（跳过
    「CAN 接口数 == 配置条数」的交互确认，非交互环境用）/ `-h`（用法）；
-   执行时会**短暂 down 接口并改名**：先确认机械臂已停止、没有正在跑的 CAN 通信；
-   退出码：`0` = 全部目标核对通过（接口存在 + link up + 波特率一致）；`1` = 有目标未达成或
    有 `ip` 命令失败；`2` = 参数错误。收尾会打印「目标态 vs 实际态」核对表，**以它为准**。

## 启动机器人服务

单一入口 `src/server/robot_server.py`，**按配置自动匹配**机器人（无需为每种机器人写
env/server）。配置名 = `<根>/config/` 下的机型 yml 文件名（不存在时用 `src/config/` 的包内示例；
`.yml` 后缀可省，默认 `test_robot.yml`）。

```bash
# 方式一：启动脚本（交互菜单选配置，dual_piper 排首位；直接指定配置名则跳过菜单）
bash scripts/start.sh
bash scripts/start.sh dual_piper.yml --host 0.0.0.0 --port 8090
bash scripts/start.sh --config dual_piper --host 0.0.0.0 --port 8090   # 与上一行等价

# 方式二：直接运行（--config / --machine / --host / --port 均可覆盖）
uv run python src/server/robot_server.py --config test_robot.yml --host 0.0.0.0 --port 8090
uv run python src/server/robot_server.py --config dual_piper.yml --machine pc16

# 方式三：uvicorn（app 惰性构建，按 $MOTRIX_ROBOT_PIPELINE_CFG 或 test_robot.yml 构建）
MOTRIX_ROBOT_PIPELINE_CFG=dual_piper.yml uv run uvicorn server.robot_server:app --host 0.0.0.0 --port 8090
```

配置名 `dual_piper` 与 `dual_piper.yml` 等价；名字写错（`.yaml` / 带路径 / 以 `-` 开头 / **命令行显式
空值**）会直接报错（`start.sh` 退出码 2、server 抛 `ValueError`；环境变量为空串按「未设置」处理）。取值
顺序与缺档语义见 [机器档案设计](../wiki/design/robot_pipeline_machine_profile.md)「取值链与优先级」。

`start.sh` 的退出码分两段：**预检**阶段（还没起服务）`2` = 用法错误（名字非法 / 重复或缺失 `--config` /
显式空值 / **交互菜单里按 Ctrl-D 取消**），`1` = 配置在「现场 ∪ 包内」都找不到；预检通过后脚本
`exec` 成服务进程，**之后**调用方拿到的是 `uv` / server 自己的退出状态（`0` = 服务正常结束，
server 启动失败时可能是 `1` 或 traceback 对应的码）——此时退出码不再表示「配置找不到」。
监听地址默认取配置 `server.host` / `server.port`，命令行 `--host` / `--port` 可覆盖。

## HTTP 指令契约（/v1）

robot server 提供自描述、健康诊断、动作、遥操作、安全停止和采集控制面；端点、请求字段与响应字段
统一由 [`http_contract.py`](../src/motrix_edge/adapter/http_contract.py) 定义，README 不维护第二份枚举。
采集者可据健康诊断判断是否开始或继续采集；逐流诊断、录制完整性、时间语义以及采集控制的异步回执
与 end/cancel 终态语义见
[录制队列与落盘边界](../wiki/design/robot_pipeline_runtime.md#录制队列与落盘边界)。

`execute` / `rollout` 请求体中的 `layout` / `arms`、`/v1/discover` 广播的可用布局以及校验与错误语义，
统一见 [layout + arms 下发契约](../wiki/design/robot_pipeline_action_layouts.md)。

`execute` / `rollout` 等待控制线程发布最终同步回执；控制线程会完成动作校验、目标提交和动作方法收尾后返回 `accepted`，这表示
命令已提交目标，不代表下一次 `robot.step()` 已完成硬件运动。请求可能返回 `422`（动作校验失败）、
`409`（遥操作中拒绝 rollout）、`504`（回执超时）或 `500`（控制器失败）。`commit_guard` 必须在
机器人动作方法返回前同步调用；不支持 deferred/asynchronous commit。`MOTION_REPLY_TIMEOUT` 约束从命令入队到目标提交开始的总预算，
包括排队和提交前的动作准备；调用方 HTTP 超时应覆盖该常量。目标提交开始后，为保证动作方法的最终错误仍能回传，调用方会继续等待同步动作方法返回，
因此极慢或卡死的自定义动作可能使请求超过该常量。异步提交、取消和回收语义见后续 issue #75。

另有调试端点 `GET /observe`（最新观测 qpos + 实际执行 `action` + 逐维 `state_layout` +
末端位姿（提供时）+ 相机 JPEG base64）。其中 `state_layout.state_dims` / `action_dims` 是逐维条目列表；
`/v1/discover` 的 `robot.action_dims` 则是动作段到总维度的映射，两者层级与用途不同。

## 数据采集

采集配置见配置文件的 `collector` 段：

```yaml
collector:
    type: act_mcap # 采集器类型：act_mcap（当前唯一；act_hdf5 已移除）
    save_dir: ./data/dual_piper # dual_piper 三路多频采集数据保存目录
    image_format: jpeg # 输入侧兼容字段（raw 也照收）；MCAP 落盘恒为 jpeg
    jpeg_quality: 90 # JPEG 编码质量（1..100）；由 recorder writer 真正传入编码器
    skip_until_motion:
        enabled: true # 遥操作录制时跳过主手尚未移动的片头
        joint_eps: 0.05 # rad
        gripper_eps: 0.05 # 归一化开合量

streams:
    enabled: true
    control_hz: 100
    follower_state_hz: 100
    motor:
        enabled: true # 可选电机遥测录制
    leader_read_hz: 30
    recording:
        buffer_seconds: 1.0
    cameras:
        profiles:
            cam_head: { width: 640, height: 480, stream_fps: 30, read_hz: 30 }
            cam_left_wrist: { width: 640, height: 480, stream_fps: 30, read_hz: 30 }
            cam_right_wrist: { width: 640, height: 480, stream_fps: 30, read_hz: 30 }
```

`streams` 的配置错误会在启动时失败；可选字段与默认相机 profile 的规则见
[robot-pipeline 运行时](../wiki/design/robot_pipeline_runtime.md)。有相机的包内机型配置显式写出各路频率。

-   `act_mcap`：Foxglove MCAP（**ROS2 官方消息格式**，CDR 编码），每条 episode 保存为
    `{uuid}.mcap`（文件名用 UUID，全局唯一）；每信号一个 topic——`observations/qpos`（**状态向量**
    = 每臂「值 + 夹爪」交错）/ `action`（**实际执行向量**，同维同布局）用
    `std_msgs/msg/Float64MultiArray`，`observations/images/<cam>` 用
    `sensor_msgs/msg/CompressedImage`（JPEG）。qpos 与 action 作为一个 state 事件原子入队和写入；
    两条消息使用相同 sequence/timestamp，任一写入失败都会使当前 episode 失效并删除本轮产物。
    每路相机独立读取并入队，不能把预览观测的组合节奏当成录制节奏。

-   队列拓扑、容量计算、满队列与停机语义以
    [运行时设计](../wiki/design/robot_pipeline_runtime.md)「录制队列与落盘边界」为单一事实来源。
-   相机入队内容是 raw RGB；recorder writer 按 `jpeg_quality` 编码并串行写 collector，避免在相机
    线程重复编码。
-   `jpeg_quality` 必须是 1–100 的整数，缺省为 95；已是 JPEG bytes 的兼容输入直接写入、不重复编码。
-   `collector.skip_until_motion` 缺省开启，`joint_eps` 缺省为 0.05 rad、`gripper_eps` 缺省为
    0.05（归一化开合量）；行为与状态含义见
    [遥操作录制的首段静止帧跳过](../wiki/design/robot_pipeline_runtime.md#遥操作录制的首段静止帧跳过)。
-   采集由 HTTP 异步控制，精确端点与字段见
    [`http_contract.py`](../src/motrix_edge/adapter/http_contract.py)：开始命令开放一轮，已打开 episode 时结束命令排空并落盘，
    取消命令丢弃尚未封闭的当前轮；命令在观测线程生效（≤ 1/`OBS_HZ`），与运动指令
    **跨队列顺序不保证**，见
    [运行时设计](../wiki/design/robot_pipeline_runtime.md)「跨队列顺序（有意弱化）」。

### 采集元信息（meta）

collector 的运行时 `meta` 在 `/v1/capture/status` 中保持扁平结构；结束一轮后将其投影为
**与 mcap 同名**的 schema v1 JSON（`{uuid}.json`），用于描述该 mcap：

```json
{
    "schema_version": 1,
    "robot": { "name": "piper_001", "type": "single_piper" },
    "task": { "operator": "Yu Hongzhen", "task_name": "put bowls" },
    "created_at": "2026-09-01T10:00:00",
    "duration_s": 12.34,
    "vector_layout": {
        "space": "joint",
        "dims": [
            { "index": 0, "arm": "follower", "kind": "joint", "name": "j1" },
            { "index": 1, "arm": "follower", "kind": "joint", "name": "j2" },
            { "index": 2, "arm": "follower", "kind": "joint", "name": "j3" },
            { "index": 3, "arm": "follower", "kind": "joint", "name": "j4" },
            { "index": 4, "arm": "follower", "kind": "joint", "name": "j5" },
            { "index": 5, "arm": "follower", "kind": "joint", "name": "j6" },
            { "index": 6, "arm": "follower", "kind": "gripper", "name": "gripper" }
        ]
    },
    "signal_layouts": {},
    "control": {
        "follower": {
            "mode": "mit",
            "ctrl_mode": "mit",
            "role": "follower",
            "mit_profile": "default",
            "mit_params": [
                { "vel_ref": 0.0, "kp": 6.0, "kd": 0.8, "t_ref": 0.0 },
                { "vel_ref": 0.0, "kp": 4.0, "kd": 1.0, "t_ref": 0.0 },
                { "vel_ref": 0.0, "kp": 6.0, "kd": 0.9, "t_ref": 0.0 },
                { "vel_ref": 0.0, "kp": 3.0, "kd": 0.5, "t_ref": 0.0 },
                { "vel_ref": 0.0, "kp": 3.0, "kd": 0.5, "t_ref": 0.0 },
                { "vel_ref": 0.0, "kp": 2.0, "kd": 0.4, "t_ref": 0.0 }
            ],
            "gravity": null
        }
    },
    "action_semantics": "submitted_command",
    "dropped": {},
    "sha256": "750033bde6a259a38030544f9d4a578a00088d8042054c5bcdbbe52b5bb68067"
}
```

-   示例中的 `sha256` 仅演示格式；实际值必须是配对 MCAP 文件字节的 SHA-256。
-   JSON 只保留解释、复现和校验所需字段；文件名/大小及各 topic 样本数可从配对文件与 MCAP
    重建。`dropped` 只记录未进入文件的事件。MCAP 保存各话题最终时间值，不保存设备/主机时间来源标签。
-   `signal_layouts` 记录启用的仅录制电机信号的单位和逐维含义；未启用时为空对象。
-   `vector_layout.space` 是状态向量值段的空间（不含夹爪），`dims` 按顺序描述完整状态向量的每一维；
    `action` 使用相同布局。
-   `control` 只列 follower。`mode` 是最终有效模式（`mit` / `mit+gravity` / `joint`），
    `ctrl_mode` 是底层通路；`gravity` 为 `null` 或已装载的可复现配置，是否生效由 `active` 标明。
-   `action_semantics` 固定为 `submitted_command`；`action` 话题记录最近一次完整下发的执行值，
    尚无可信执行值时回退为实测 qpos（见[动作空间设计](../wiki/design/robot_pipeline_action_spaces.md)）。
-   运行时 `/v1/capture/status` 的 `meta` 仍为扁平结构，包含文件名、帧数、文件大小等字段；
    recorder 的 `recording` 摘要在状态顶层单独上报，episode JSON 使用上方 v1 结构。
-   同步字段（`operator` / `task_name` / `description` 等）由机器人进程的 `POST /v1/capture/sync` 提供；
    同步成功的非空字段归入 `task`。多人 operator 统一为英文逗号分隔。Edge 侧录制门槛见
    [会话设计](../wiki/design/motrix_edge_session.md)。直接调用机器人进程的采集接口时，调用方也须先同步
    非空 `operator` 与 `task_name`；机器人进程的开始回执仅表示命令入队，不替代 Edge 会话门槛。
-   系统字段由 collector / recorder 生成，旧上下文键也保留；请求含任一保留键时整份返回 422。
    字段所有权见[运行时契约](../wiki/design/robot_pipeline_runtime.md#元信息所有权)。

## 位姿与作用域动作

`POST /v1/execute` / `POST /v1/rollout` 用 `layout` 描述每臂块内的段序，用 `arms` 选择本次写入的
机械臂；未选择的臂保持原目标。`pose` / `pose_delta` 由机器人侧 MotrixSim 后端解算为关节目标，
仍经既有 MIT 关节通路执行，失败返回 422 且不改目标。完整下发契约见
[layout + arms](../wiki/design/robot_pipeline_action_layouts.md)，运动学模型、求解器和坐标系见
[位姿动作](../wiki/design/robot_pipeline_cartesian.md)。

## 遥操作

-   `single_piper`：Leader 主臂（读取）+ Follower 从臂（执行），同构映射；
-   `dual_piper` / `dual_alicia_piper`：master 主手（alicia）+ slave 从手（piper），
    左 → 左、右 → 右。

`POST /v1/teleop` `{"enabled": true}` 开启后，统一按 `leader_read_hz` 从主臂读取目标，控制拍继续对最近
目标限速跟随。限速优先使用与控制频率解耦的
`robot.max_joint_speed_rad_s`，旧 `robot.step_rad` 仅按历史 30 Hz
换算为速度以兼容现场旧配置。遥操作默认关闭
（adapter 通讯控制中暂时均为 false）。`mode` 选映射模式：

-   `absolute`（缺省）：主臂**绝对**位姿直连从臂 target——主从同构、位姿已对齐的示教采集；
-   `delta`（**人工接管**）：`target = slave_ref + (master_now − master_ref)`——锚点在接管后
    首拍采样（主臂读数与从臂位姿同一拍），增量恒从 0 开始，从臂不会因主从位姿差突变；关节与
    夹爪同一套增量语义。模型即将失败时人工介入：先把主臂摆到与从臂相近的位姿，再
    `POST /v1/teleop {"enabled": true, "mode": "delta"}`。

两种模式的完整语义、锚点采样时机与边界见
[robot-pipeline 遥操作（绝对映射 / 增量接管）](../wiki/design/robot_pipeline_teleop.md)。

**遥操作期间推理让位**：遥操作开着（不分模式：遥操作即人工接管）时，`POST /v1/rollout` 返回
`409`（不改 target、不退出遥操作）；`execute` / `reset` / `safe_stop` 不受影响（执行即结束
遥操作）。Edge 侧 adapter 的 `rollout()` 据此返回 `False`，推理会话跳过该拍、遥操作关闭后
自动恢复。按臂子集的下发（`layout` + `arms`，如 `layout="joint+gripper"`）同款让位（同样回 409）。
