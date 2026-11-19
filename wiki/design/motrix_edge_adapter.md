# 机器人适配器（adapter / RobotAdapter）

## 摘要

`adapter/` 是**机器人硬件抽象层（HAL）**：核心（session / server / CLI）只依赖 `RobotAdapter`
接口与 **entry point 发现**；具体机器人由外部 SDK / 包实现本接口并注册。适配器是**薄客户端**：
身份与连接参数来自机器人进程 discover（`name` / `type` / `endpoint` / `shm_name`），能力
（动作维度 / 相机 / capabilities）由 adapter **类级常量**定义——连接参数类常量退化为缺省值，
指令经 HTTP 转发进程、观测经共享内存读取（SDK 自维护硬件与连接）。

## 目标与原则

1. **契约优先**：`RobotAdapter` 以抽象方法定义 HAL 契约，子类实现具体硬件逻辑。
2. **Entry point 发现**：`motrix_edge.adapters` group 是唯一注册机制；核心懒加载，`load()` 才 import。
3. **身份与连接来自进程、能力来自类**：discover 返回身份与进程自报连接参数（`endpoint` /
   `shm_name`），`action_dim` / 相机布局由类常量定义；连接参数类常量退化为缺省值（无 discover
   时兜底），保证「discover 可达 = 指令可靠可下达」。
4. **能力模型**：`AdapterCapability`（CAPTURE / EXECUTE / STREAMING）声明角色；会话启动时校验
   节点当前绑定的 adapter 是否具备所需能力。
5. **发现 + 实例化一步完成**：`discover_adapter(host, port)` 一步完成「发现 + 实例化」。

## 包结构

```
adapter/
├── __init__.py        # discover_adapter / get_adapter / robot_adapters / adapter_details（工厂 + entry point 发现）
├── base.py            # RobotAdapter ABC + AdapterCapability / RobotCapabilities / HealthStatus / CaptureStatus / DiscoveredRobot + 观测键契约
├── http_contract.py   # adapter ↔ SDK 进程的 HTTP 指令契约（端点 + body 字段单点定义）
├── shm_contract.py    # adapter ↔ SDK 进程的共享内存观测契约（ObsShmReader / ObsShmWriter）
├── http_shm_adapter.py    # HttpShmAdapter：HTTP 指令下行 + 共享内存观测上行的公共基类（行为全部在此）
├── test_adapter.py    # TestRobotAdapter（测试 / 无硬件联调；HttpShmAdapter 瘦子类）
├── dual_piper_adapter.py  # DualPiperAdapter（双臂 Piper；HttpShmAdapter 瘦子类）
└── dual_alicia_piper_adapter.py # DualAliciaPiperAdapter（仅 joint / gripper 动作）
```

## 能力裁剪（启用臂 / 相机，RobotAdapter.configure）

机器人**只运行一个进程 / 一个 adapter**（不新增单臂 adapter）：`configure()` 是 **`RobotAdapter`
基类**的通用能力（`DualPiperAdapter` / `TestRobotAdapter` 声明臂布局后继承）。子类通过类常量声明
**动作布局**（`ARM_NAMES` / `ACTION_SPACES` / `ACTION_DIM_PER_ARM` / `HOME` /
`DEFAULT_ENABLED_ARMS` / `IMAGES`），基类提供 `configure` / `_select_arm_segments` / `_expand_layout`：

-   `enabled_arms`（left / right）：`action_dims` 按空间报告启用臂维度；兼容字段 `action_dim`
    保持缺省 `joint+gripper` 布局。未显式传 `arms` 时，未启用臂用**同空间的 `HOME`**填充；
    无安全 home 的空间（如 `pose`）拒绝隐式填充。显式传 `arms` 时未选臂由机器人保持。
-   `enabled_cameras`：从 `IMAGES` 中挑选要暴露的相机（影响 `observe()` 与 `capabilities`）。
-   无臂概念（`ARM_NAMES` 为空）的 adapter 忽略 `enabled_arms`；参数**原子校验**：未知臂 / 未知
    相机 / 空臂 → `ValueError`，当前能力不变。不重启、不新建连接；缺省（全臂 / 全相机）与未裁剪
    行为一致。
-   **会话进行中（采集 / 推理）拒绝变更**：`configure()` 立即改变 `action_dims` 与 `observe()`
    布局，episode 中途变化会让同一 episode 内 qpos / action 维度不一致（mcap 下游按固定维度
    解析），推理侧按旧维度下发的动作也会被维度校验拒绝——`POST /v1/adapters/config` 回 `409`、
    `adapter config set` 回 rejected；先 `session quit` 再改。
-   查询：`adapter config current` / `GET /v1/adapters/current` 回执 adapter **实际生效**的启用臂 /
    相机 / 动作维度 / 位姿坐标系 / home；**未绑定 → rejected / 404**（能力布局是 adapter 类常量、
    discover 不传，未绑定就没有机型信息——不猜、不回退某个 adapter 的默认）。

**运行时配置（不写 edge.yml）**：由命令 `adapter config set <json>` 或前端
`POST /v1/adapters/config`（受控操作，须租约）设置，存于节点运行时状态 `adapter_config`，在
adapter discover 绑定时应用（`_probe_adapter` → `apply_adapter_config`）；**未绑定 adapter 时
也先按类常量**（`ARM_NAMES` / `IMAGES`）**静态校验**（错误停在 set 时刻，而非等绑定失败、节点
静默停在 IDLE）。非法配置 → 命令 rejected / HTTP 400，**会话进行中 → rejected / HTTP 409**
（先 `session quit`），两种情况下状态都不更新。查询用 `adapter config` /
`GET /v1/adapters/config`。

## RobotAdapter 契约

职责面与「角色」一一对应：

经适配器共享 HTTP 客户端转发的指令共用客户端超时，由各适配器的 `HTTP_TIMEOUT` 类常量定义（当前实现为 3 秒）。

| 职责面          | 方法                                      | 说明                                                                                                                                                               |
| --------------- | ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| discover/health | `health()`                                | 健康检查；实时 `GET /v1/health`，缓存 `running`，包含 `control_hz` / `measured_hz`；新版 SDK 的 `enabled` / `mode` 用于纠正遥操作本地镜像，旧 SDK 缺字段时保留镜像 |
|                 | `release()`                               | 释放本地资源（惰性 HTTP 客户端 / 共享内存读者）                                                                                                                    |
| capabilities    | `capabilities`（属性）                    | 声明能力：动作维度 / 支持的动作空间 / 观测键布局 / 能力 dict                                                                                                       |
| observe         | `observe()`                               | 读取**最新观测缓存**（键集见下方观测键契约）；**不推进 / 不影响运行**                                                                                              |
| execute         | `execute(action, layout=None, arms=None)` | 按布局与可选臂作用域下发 raw 动作并等待机器人进程发布最终同步回执；成功表示目标已提交                                                                              |
| teleop          | `set_teleop(enabled, mode=None)`          | 遥操作 / **人工接管**（`mode=delta` 为锚点增量）；支持者记录 `teleop_enabled` / `teleop_mode` 供 server 状态上报，不支持者默认 no-op 且保持 `False`                |
| capture status  | `capture_status()`                        | 采集状态：运行位（是否正在采集）+ 元信息（`meta`）+ 数据目录（默认 None）                                                                                          |
| capture sync    | `sync_capture_meta(meta)`                 | 把采集元信息同步到进程（保存一轮数据时附加）；默认 no-op                                                                                                           |
| capture episode | `start_capture()` / `end_capture()`       | 通知进程开始 / 结束一轮采集（episode）；默认 no-op                                                                                                                 |
| rollout         | `rollout(action, layout=None, arms=None)` | 推理闭环：按布局与可选臂作用域转发 action 并等待最终同步回执；遥操作中进程拒收 → 返回 `False`                                                                      |
| safe_stop       | `safe_stop()`                             | 安全停止（幂等、失败安全）；**软停：停发指令 + 保持位姿，不断电**                                                                                                  |
| 生命周期辅助    | `reset()`                                 | 程序复位到 home（非阻塞）                                                                                                                                          |

### 观测键契约（standard_obs 键名）

单点定义于 `base.py`：`KEY_QPOS = "observations/qpos"`、`KEY_ACTION = "action"`、
`KEY_POSE = "observations/pose"`、`KEY_POSE_TARGET = "observations/pose_target"`、
`CAMERA_PREFIX = "observations/images/"`（相机名 `observations/images/<name>`）。
`capabilities.observation_keys` 声明 `observe()` 在正常有效帧中返回的键集（qpos + action + 可选
pose / pose_target + 启用相机），随 `configure()` 实时变化；当前帧的可选位姿无效时允许暂时缺少
对应键（异常降级见下文）。`image_names` 由相机键推导。robot 进程 discover 上报的
`observation_keys` 同口径（不随 Edge 的 `configure` 变化，固定 qpos + action + 可选 pose /
pose_target + 该机型全部相机）。

其中 `action` 是**进程侧本拍实际执行动作**（关节段经过 `step_rad` 限速；夹爪段钳到 `[0, 1]`
后直接跟随，具体机型还可施加死区；整条向量均为已交给 SDK 的指令；尚无执行值时进程回退为 qpos），
经共享内存单独传输，**不是 qpos 的副本**——所以 preview 显示的是真实指令。裁剪后
`qpos` / `action` 与机器人提供位姿时的 `pose` 都按同一份启用臂列表和物理顺序裁剪，
观测内臂布局始终自洽。
`pose` = 实测末端位姿（每臂 6 维 xyz + rpy，单位米 / 弧度），只在机器人提供时出现；
`pose_target` = 关节段目标的 FK，只在机器人实现位姿动作时出现。二者同坐标系且随 qpos / action
同一帧发布；笛卡尔策略靠它们知道当前位置与底层目标（见
[边缘原语接口（primitives）](./motrix_edge_primitives.md)）。

观测读取在消费前校验形状与有限性：`qpos` / `action` 任一无效时丢弃整帧；可选 `pose` /
`pose_target` 无效时只省略对应键，其他键仍可消费。整帧丢弃时适配器置
`observation_dropped`，预览据此返回空观测（不把上一帧当作当前观测）。位姿另以 `|xyz| <= 10 m`、
`|rpy| <= 7 rad` 作为固定的宽松量纲哨兵，用于拦截明显的单位或坐标系错误；它不是机器人工作空间限制，
当前不按机型覆盖。连续同一原因只记录一条 ERROR，恢复出有效值后重新武装，后续复发仍会告警。

### Edge ActionSpace 与机器人 layout

`ActionSpace`（`base.py`）定义 `joint` / `pose` / `pose_delta` / `gripper` 单段语义；组合布局用
`+` 连接，书写顺序就是每臂块内顺序。adapter 的 `execute` / `rollout` 接受 `layout + arms`，
按 `ACTION_SPACES`、每段维度和作用域校验后转发。现有双臂 adapter 未传 `layout` 时继续使用历史
`joint+gripper`，兼容字段 `action_dim` 也保持 14 维；纯空间维度由 `action_dims` 明确报告。
Edge operator command 的参数形状、缺省值与迁移规则统一见
[命令总线](./motrix_edge_command_bus.md)。

设计取舍：

-   **observe 只读缓存、不采集**：观测由适配器自身持续运行更新；`observe()` 只取出缓存供
    「预览 + policy 推理」消费。数据采集（录制写盘）由适配器 / 进程自维护，**不驱动回合**，
    adapter 只预留 `capture_status()` 上报（运行位 + 元信息 `meta` + 数据目录）。
-   **观测图像为 JPEG**（adapter 提供原图，如 640x480）；Edge 侧可解码 / 降采样后用于预览与 WebRTC。

### 能力模型（AdapterCapability）

```python
class AdapterCapability(str, Enum):
    CAPTURE = "capture"      # 支持数据采集（数据生产者）
    EXECUTE = "execute"      # 支持动作执行（推理闭环）
    STREAMING = "streaming"  # 支持视频流（遥操作预览 / 只读流）
```

-   类级 `CAPABILITIES`（dict）：供「不实例化」按能力列出 / 过滤（`robot_adapters(required_capability=...)`）。
-   实例 `capabilities.supports(cap)`：供会话实例化后校验（`CaptureSession` 要求 CAPTURE、
    `InferSession` 要求 EXECUTE，不支持 → `ValueError`）。
-   一个适配器可同时声明多种能力（如 `TestRobotAdapter`：CAPTURE + EXECUTE + STREAMING）。

## Adapter 驱动（discover 参数化）

Edge 配置**不含** adapter 身份，只配置「在哪里找」（`adapter` 段 host/port，缺省
`127.0.0.1:8090`）。Adapter 内部仍通过 `/v1/discover` 完成机器人进程探活与身份 / 连接参数获取：

```yaml
adapter:
    host: 127.0.0.1
    port: 8090
```

### Discover 契约（HTTP）

`POST /v1/discover` 响应 `robot` 块含**身份 + 进程自报的连接参数**（能力仍由 adapter 类常量定义）。
以下 JSON 仅节选身份与连接字段；布局、观测与能力字段以本节后续契约说明为准：

```json
{
    "status": "accepted",
    "robot": {
        "name": "test_robot_my_pc",
        "type": "test_robot",
        "running": true,
        "endpoint": "http://127.0.0.1:8090",
        "shm_name": "test_robot_obs"
    }
}
```

-   `name` / `type`：adapter 身份；`name` 供展示，`type` = adapter 类 entry point 名（用于加载并实例化）。
-   `endpoint` / `shm_name`：进程自报的连接参数（HTTP 指令地址 / 观测共享内存名），实例化时
    传入 adapter，**类常量 `SDK_URL` / `SHM_NAME` 退化为缺省值**。`endpoint` 取进程收到的
    请求 `Host`（可连地址），因此「discover 可达」即「指令可达」——换端口不必再同步改类常量。
-   `running`：进程是否运行（False = 未就绪，Edge 不绑定）。
-   `DiscoveredRobot` dataclass（`base.py`）：`name` / `type` + 可选 `endpoint` / `shm_name`。

### 工厂（adapter/**init**.py）

| 函数                                                     | 职责                                                                                                                                       |
| -------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------ |
| `discover_adapter(host, port, required_capability=None)` | 发 `POST /v1/discover` 找进程；找到则**一步完成实例化**并返回 `RobotAdapter`；不可达 / 未运行 / 实例化失败 → `None`（节点持续重试）        |
| `get_adapter(discovered, required_capability=None)`      | **只做实例化**：按 `discovered.type` 经 entry point `load()` 实例化 `cls(name=..., endpoint=..., shm_name=...)`；类型未注册 → `ValueError` |
| `robot_adapters(required_capability=None)`               | 列出已注册适配器 `[(type, class, module)]`；缺省不触发类加载                                                                               |
| `adapter_details()`                                      | **静态列出全部**注册适配器 `[{type, available, capabilities}]`（不 discover / 不探活；缺 SDK 跳过）；暴露为 `GET /v1/adapters`             |

## 进程契约（adapter ↔ SDK）

-   **HTTP 指令下行**（`http_contract.py`）：端点路径 + body 字段**单点定义**。端点一览（前缀 `/v1`）：

| 方法 | 路径                                    | 请求 body                  | 响应 body                                                                           |
| ---- | --------------------------------------- | -------------------------- | ----------------------------------------------------------------------------------- |
| POST | `/v1/discover`                          | —                          | `{status, robot}`（身份 + 连接参数 `endpoint` / `shm_name` + `supported_adapters`） |
| GET  | `/v1/health`                            | —                          | `{ok, detail, control_hz, measured_hz, enabled, mode}`                              |
| POST | `/v1/reset`                             | —                          | `{status}`                                                                          |
| POST | `/v1/execute`                           | `{action, layout?, arms?}` | `{status}`                                                                          |
| POST | `/v1/rollout`                           | `{action, layout?, arms?}` | `{status}`；**遥操作中 → 409**（推理让位）                                          |
| POST | `/v1/teleop`                            | `{enabled, mode?}`         | `{status}`（`absolute` 缺省 / `delta` 人工接管）                                    |
| POST | `/v1/safe_stop`                         | —                          | `{status}`                                                                          |
| GET  | `/v1/capture/status`                    | —                          | `{running, meta, data_dir}`                                                         |
| POST | `/v1/capture/sync`                      | `{meta}`                   | `{status}`                                                                          |
| POST | `/v1/capture/start` / `/v1/capture/end` | —                          | `{status}`                                                                          |

`layout` / `arms` 的请求语义、`action_layouts` 词表、历史缺省值与 422 错误行为统一见
[robot-pipeline 下发动作布局契约](./robot_pipeline_action_layouts.md)，本文不再复述。该 robot HTTP
契约与 Edge adapter 公共动作 API 均已支持 `layout + arms`；具体机型是否暴露 `pose` /
`pose_delta` 由其 `action_layouts` 能力声明决定。Edge command 已使用 `action / layout / arms`；
policy 调用方仍使用历史入口，其迁移属于独立边界。

-   **共享内存观测上行**（`shm_contract.py`）：SDK 进程按 `run_hz` 持续把状态向量、实际执行
    action、实测 / 可选目标位姿与 raw RGB 图像写入 v6 共享内存，adapter 经 `ObsShmReader`
    读取并编码 JPEG 返回。v6 使用固定区域顺序与 seqlock；旧 v2/v3 不兼容，版本不一致时
    attach 直接报错并要求同步升级 / 重启机器人进程。
    `read()` 对**无帧 / 撕裂帧 / 陈旧帧**一律返回 `None`：写者每帧更新 header `timestamp`，
    超过 `STALE_AFTER`（1s）未更新即判定陈旧（写者停机、或进程重启后旧段被同名重建）——
    此时不返回冻结帧，并按同一节奏尝试重新 attach 同名新段，避免把过期观测当实时观测。
    图像**路数**由 header `image_count` 声明，`observe()` 与 adapter 类常量 `IMAGES` 严格逐路
    配对：两侧相机布局声明不一致（进程少 / 多一路）时首次 `observe()` 即报错，而非静默截断。
-   **`/v1/safe_stop` 是软停**：停发指令 + 保持当前位姿（关节仍带力矩），**不断电**，机械臂不
    会失力下垂。**断电急停（硬件 e-stop）不属本契约**——由现场急停按钮 / 作业流程负责；待实现
    「掉力后受控阻尼下坠」流程后再评估接入（届时本契约与 robot-pipeline 侧需同步更新）。

## 内置适配器

内置适配器都是 `HttpShmAdapter` 的**瘦子类**：行为全部继承自基类，子类只声明类常量。

-   **HttpShmAdapter**（`http_shm_adapter.py`）：中间件型 adapter 的公共基类——指令经 HTTP
    下发到机器人进程、观测经共享内存读取（硬件与连接由进程自维护），实现 `RobotAdapter`
    的全部契约方法。子类只声明形态常量：`ADAPTER_TYPE` / `ACTION_DIM_PER_ARM` /
    `ACTION_SPACES` / `DEFAULT_LAYOUT` / `HOME` / `IMAGES`（相机名 → 分辨率）/
    `CAPABILITIES`，以及连接参数缺省值 `SDK_URL` / `SHM_NAME`。
-   **TestRobotAdapter**（`test_adapter.py`）：测试 / 无硬件联调；缺省 `joint+gripper` 为 14 维，`IMAGES`
    = cam_head / cam_left_wrist / cam_right_wrist（640×480），共享内存 `test_robot_obs`。
-   **DualPiperAdapter**（`dual_piper_adapter.py`）：双臂 Piper（左右各 6 关节 + 夹爪 = 14）；
    相机布局同 TestRobotAdapter，额外广告 `pose` / `pose_delta` 动作，共享内存
    `dual_piper_obs`；真实承载端是同仓的
    [robot-pipeline](../../robot-pipeline/README.md)。
-   **DualAliciaPiperAdapter**（`dual_alicia_piper_adapter.py`）：发布从臂 FK 实测位姿，但只广告
    `joint` / `gripper` 动作；观测能力与下发能力独立，不暴露未实现的笛卡尔下发。

## 接入方式（外部 SDK / 包）

1. 实现 `RobotAdapter` 子类（构造函数接收展示名称 `name`，`type` 由类常量 `ADAPTER_TYPE` 确定；
   声明类级 `CAPABILITIES` 与连接 / 能力类常量）。
2. 在外部包 `pyproject.toml` 声明 entry point（名 = adapter 类型）：

    ```toml
    [project.entry-points."motrix_edge.adapters"]
    alicia_piper = "vendor_sdk.robot:AliciaPiperAdapter"
    ```

3. 安装外部包；discover 返回的 `type` 与 entry point 名一致时即可实例化。验证：
   `motrix-edge adapters list` 应列出该适配器。

## 相关文档

-   节点绑定 / 复用：[节点生命周期（node）](./motrix_edge_node.md)
-   会话启动时的能力校验：[会话（session）](./motrix_edge_session.md)
-   观测语义与预览：[FrameManager 与 WebRTC 推流](./motrix_edge_frame_webrtc.md)
-   代码入口：`src/motrix_edge/adapter/` —— 随 **feat/6**（任务运行时核心）落地
