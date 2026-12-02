# Edge Web Console（前端）

> **状态**：Console 已作为根目录 `console/` 子项目纳入本仓库，包含 React UI 与 Node BFF。文中契约分两类：
> master 已提供（`/v1/leases`、`/v1/captures` 的 `capture_status`、`POST /v1/uploads/pack`、
> `/v1/preview` 的 `pose`·`arms` / `gripper` / `pose_target` 等）与**后续 MR 才提供**
> （`<scope>/<verb>` 能力名如 `robot/estop`、人工接管 `mode=delta`、`infer rollout stop`、策略 schema
> 的 `multiline`、服务端 3 位小数取整）。未标注的均为 master 现状。

## 摘要

Edge Web Console 是 MotrixEdge 的**浏览器调试 / 测试前端**（Vite + React + TypeScript +
Node BFF + Tailwind CSS）：BFF 负责静态页面、登录与受信 Edge / Harness 发现，浏览器经 Edge HTTP API
（`/v1/*`）展示 Edge 状态、管理租约、驱动采集 / 推理会话、
发送控制信号，并经 WebRTC 播放机器人摄像头实时视频流。定位为**测试项目**——信息展示尽可能完整
（租约到期倒计时、命令名、状态、能力、磁盘等），按钮即信号。

## 目标与原则

-   **子项目隔离**：Console BFF 不改变 Edge 采集 / 推理内核，只消费现有 HTTP API 契约（见 [HTTP 控制面（server）](./motrix_edge_server.md)
    / [Edge 级租约（lease）](./motrix_edge_lease.md) / [FrameManager 与 WebRTC 推流](./motrix_edge_frame_webrtc.md)）。
-   **信息尽可能完整**：每个面板展示原始契约字段 + 派生信息（如租约到期倒计时）；错误展示 HTTP status / detail。
-   **按钮即命令**：每个控制按钮即一个 HTTP 动作，UI 标注其对应命令名。
-   **租约自动维护**：激活后按 `renew_interval` 自动续租（浏览器端定时器）+ 到期倒计时；可手动续租 / 释放。
-   **受控操作带租约**：所有受控请求携带 `X-Lease-Id` 头；退出经 query `lease_id` 提交。
-   **轮询刷新**：只读状态轮询（1s，`usePolling`）；**上一发未返回则跳过本轮**、页面不可见时暂停（切回立即补一次），避免慢请求叠加；观测预览（全部数值字段 / 图像）独立开关。

## 页面布局（单页分区）

总体：**顶部 sticky 状态条** + 两栏（左：观测与操作，右：租约与状态）；操作结果即时 toast，完整历史进左下角日志抽屉。

0. **顶部状态条（sticky）**：Edge Base URL（默认 `http://localhost:8000`，localStorage 记忆 + **刷新自动重连**）+ 连接 / 断开 + 在线 / **离线（数据已过期）** + `node_state` + 当前会话类型 / 状态 + 租约状态与到期倒计时 + **全局急停**（须持租约；快捷键 `Esc`）。原 `TX` 替换为可展开的 `RATES`：收起态同时摘要展示机械臂控制循环实测频率和相机成功读取实测频率；展开后分别列出控制循环、从臂状态采样、主臂读取目标、观测采样，以及每路相机的硬件 stream 目标、应用读取目标、实测值、样本年龄和错误。只有 health 明确提供的 measured 字段标为实测；`leader_read_hz` 等只有目标值的字段不得伪装成实际频率。缺少样本或旧机器人进程未上报时显示 `—`。
    - **顶部状态条常驻**：急停、租约倒计时、节点 / 会话状态不必滚到下面的卡片里找。
1. **观测预览面板（左栏首卡，瞩目位置）**：WebRTC `<video>` 逐相机播放 + 连接状态 + 连接 / 断开按钮 + `GET /v1/preview` 的**全部数值字段**（`qpos` / `gripper` / `action` / 末端位姿 EEF 实测 `pose` / 目标 `pose_target`）与摄像头名列表（图像不内联）。所有数值**按 `arms` 切成每臂一段、同一行并列**（`LEFT qpos: …  RIGHT qpos: …`；EEF 段内为 `pos=[…] rpy=[…]`），3 位小数；无臂名或除不尽时退化为整条一行。**观测无需进入会话**（节点级持续观测）；默认展开，头部「预览显示」开关可收起（收起时停止轮询与推流，保留会话状态 / 相机路数 / 视频状态摘要）。

> **原语接口（外部 agent 执行层）不走会话**：外部 agent 用 `GET /v1/primitives`（能力）/
> `POST /v1/primitives`（执行，同步等到位）直接驱动机器人（持租约即可），见
> [边缘原语接口](./motrix_edge_primitives.md)。**前端不做对话界面**（循环 / 记忆 / LLM 都在外部）；
> 计划中的只是一个只读的**原语状态卡片**（当前 op / 误差 / 终态 + 中止按钮）。

2. **会话区（采集 / 推理二选一）**：同一时刻只可能有一个会话，故两张卡共用一块位置——顶部「会话类型」分段控件切换（会话进行中则锁定为当前会话）；只有被选中的那张面板参与渲染。

3. **采集会话面板**：进入采集（enter）/ 退出采集（exit）；**采集开始 / 结束 / 取消（`capture episode start/end/cancel`）按采集运行位互锁**——`capture_status.running=true` 时「开始」置灰、「结束」与「取消」使能，反之亦然，避免把异步命令的入队回执误当作机器人侧状态已经切换；取消会丢弃尚未封闭的当前 episode。另提供「预检」（`GET /v1/captures/precheck`：节点 / 会话 / 机器人就绪 + 磁盘 + 可否签发租约）。**采集元信息**（`capture meta`）按 `GET /v1/captures/meta` 返回的**分类动态渲染**（不硬编码分类，`capture.yml` 新增分类即出现），选中后 `POST /v1/captures/sync` 同步到机器人进程（进程保存数据时附加）；采集人默认包含当前飞书登录人，旁边的 `+` 可追加多名采集人，最终按输入顺序去空白、去重并以英文逗号连接写入单个 `operator` 字段。飞书登录主体是控制面身份，不等同于这条数据署名。同一面板的「管理选项」展开后可直接增 / 改 / 删选项与分类（`POST` / `PATCH` / `DELETE /v1/captures/meta`，配置级、与节点 / 会话状态无关，写操作须持租约，回执 `{meta: 全量}` 就地刷新列表）。面板另按下文「契约要点」的统一字段定义展示 `GET /v1/captures` 的 `capture_status`。

4. **机器人命令卡片**：estop / reset / execute / teleop / **人工接管（`mode=delta` 增量）** 命令控制；示教与人工接管都发送规范能力 `robot/teleop`，分别携带 `mode=absolute` 与 `mode=delta`，关闭时向同一能力发送 `enabled=false`。头部显示**当前遥操作位**（程控 / 遥操作（absolute）/ 人工接管（增量）），开关只以轮询回读的 `teleop` / `teleop_mode` 为权威。

5. **租约面板（右栏）**：租约状态 + 到期倒计时 + 签发 / 续租 / 撤销 + 自动续租开关（默认开）。

6. **上传会话面板**：输入目录并扫描 `.mcap` / `.json`，按 episode 选择，加入上传队列或重试失败项；远端上传未配置时上传接口返回 `501`，此场景可用「**打包**」（`POST /v1/uploads/pack`）：包名默认 `pack<选中数量>`（预填 `suggested_pack_name`，可改名），把选中 episode 的 `.mcap` + `.json` **移动**到 `<扫描目录>/<包名>/`；同名目录已存在 → `409`（改名后重试）；成功后用回执的 `scan` 刷新列表（源文件已移走）。

7. **状态面板（右栏）**：节点状态（`node_state`）、会话状态（`state`）、**匹配到的适配器**（name / type / running / control_hz / measured_hz）、磁盘。

8. **推理面板（两张卡，配置在前）**：会话区选中「推理」后先渲染**策略配置卡片**（在推理卡片之前），
   再渲染**推理会话卡片**——用户顺序是「选策略 / 填配置 → 进入推理」。

    - **策略配置卡片**：从 `/v1/health` 的已注册策略列表中必选策略 + 按所选策略动态渲染配置项
      （schema 来自 `/v1/health` 的 `adapters.policies[].config_items`，会话内改用 `GET /v1/infers`
      的 `policy_config`）：**需端点的策略**（openpi / lerobot-act）清单最前是端点项 `host` /
      `port`（与其它项同层级、同一张表单），随后是策略项——openpi → 文本指令 `prompt`（必填）/
      `image_size`；lerobot-act → 模型路径 `pretrained_name_or_path`（必填）/ `device` /
      `actions_per_chunk` / `image_size`。长文本项（`prompt`，schema 标 `multiline`）渲染为**多行
      textarea**（占满整行、可拖拽调高）。
      **配置在「进入推理」时随会话下发并锁定**（会话内整张卡片只读，没有「应用配置」按钮）；要改
      先退出推理（写内存态，下一会话生效）。必填项缺失（`missing` 非空）或端点项
      （`group=endpoint`）为空 / 越界时「进入推理」禁用（端点门控按 schema 的端点分组推导，
      不硬编码键名）。
      配置卡片还可从 YAML 导入整份 `policy`：Console BFF 的鉴权接口 `/api/policy-presets`
      优先读取运行目录 `policy/`，目录不存在时回退包内预设。预设可以先于对应策略实现落地；当前
      Edge 未注册该策略时仍可查看和编辑 YAML，但“解析并应用”会明确拒绝未知策略。
    - **进入推理 = 进入会话 + 自动连接预热**：`POST /v1/infers` 成功后**前端自动调用**
      `POST /v1/infers/connect`（`infer connect`：连接策略服务端 → lerobot-act 下发策略指令 /
      服务端加载模型，openpi 预热一帧），**连接成功后其余操作（推理一步 / 持续推理 / 重新连接 /
      RTC）才使能**；连接失败**不撤销会话**（提示「可点重新连接重试」，状态经 `GET /v1/infers` 的
      `connected` 回读）。
    - **推理会话卡片按钮区**（一个按钮 = 一个命令）：**进入推理**、**连接推理节点 / 重新连接**
      （同一命令 `infer connect`：未连接时作重试入口，已连接时用于服务端变更后重连并预热）、
      **推理一步**（`infer rollout`）、**持续推理**（`infer rollout continuous`）/ **停止推理**
      （`infer rollout stop`，`continuous` 运行位控制两者互斥）、**开始录制 / 结束录制**
      / **取消录制**（`POST /v1/infers/episode/start·end·cancel` → `capture episode start/end/cancel`，
      cancel 丢弃尚未封闭的当前 episode，robot 不关心模式；
      开始录制自动 `POST /v1/infers/sync` 同步 `{operator: "policy"}`，需要 prompt 的策略额外带
      `task_name=prompt`）、**退出推理**。推理只提供「单步」与「持续」两种模式。
    - 卡片下部：RTC 卡片 → **策略服务器 metadata**（只展示 `metadata` 与「已连接 / 未连接」徽标，
      连接 / 重连按钮统一在按钮区）→ 推理参数（Prompt / 录制 operator / task_name
      / 已同步 meta）。
    - **已同步 meta**（采集 / 推理两处）：只展示**非空值**（`null` / 空串 / 空列表 / 空对象不显示）——
      meta 分类多时不该把面板撑长；全空时提示「尚未同步元信息」。前端用 `metaEntries()` 统一过滤。

9. **RTC 卡片（推理面板内，默认收起）**：展示 `enabled` / 块长上限 H / 执行段 E / 后缀段 S / 前置段 P（跳过）/ 步号与剩余 / 最近切分 `P/E/S` / 实测推理耗时（`rtc.last_delay` 及其折算步数，供定 P 参考）；「展开参数」后可输入 H / P / S / E / 聚合函数并「应用 RTC 参数」（`POST /v1/infers/rtc`），参数会话内即时生效（下一块起）。
10. **操作反馈**：每次受控操作弹 **toast**（右下角，约 4.5s 自动消失，只给一行摘要），完整记录进**左下角日志抽屉**（可展开 / 清空）；完整 JSON 回执留在各面板内部，不刷日志。
11. **数值展示口径（日志 = 网页）**：动作 / qpos 等浮点**统一保留 3 位小数**（`-0.062` 而不是
    `-0.06196591258049011`）。⚠️ **本节的服务端取整随后续控制面 MR 提供**：master 上
    `utils/data_handler.py` 只有日志函数（无 `round_floats` / `DISPLAY_FLOAT_DIGITS`），
    `GET /v1/preview` 也原样返回 float。该 MR 之后的口径是：`utils/data_handler.round_floats`
    （常量 `DISPLAY_FLOAT_DIGITS = 3`）统一作用于推理 rollout 回执与日志、`GET /v1/preview`
    的**所有数值字段**（`qpos` / `gripper` / `pose` / `pose_target` / `action`）与
    `robot execute` 回执；**内部链路（推理、控制、录制）仍用全精度**。不论服务端是否取整，
    **前端展示一律按 3 位小数渲染**（`toFixed(3)`）。

## 动作 → 命令映射

| HTTP 动作                                              | 底层命令                   |
| ------------------------------------------------------ | -------------------------- |
| `POST /v1/captures`（enter）                           | `session run capture`      |
| `DELETE /v1/captures?lease_id=`                        | `session quit`             |
| `POST /v1/infers`（必填 `policy_type`；可选 `config`） | `session run infer`        |
| `POST /v1/infers/rollout`（缺省）                      | `infer rollout`（单步）    |
| `POST /v1/infers/rollout`（body `mode=continuous`）    | `infer rollout continuous` |
| `POST /v1/infers/episode/start`                        | `capture episode start`    |
| `POST /v1/infers/episode/end`                          | `capture episode end`      |
| `POST /v1/infers/episode/cancel`                       | `capture episode cancel`   |
| `POST /v1/infers/sync`                                 | `capture sync`             |
| `POST /v1/infers/config`                               | `infer config set <json>`  |
| `POST /v1/infers/prompt`                               | `infer prompt <text>`      |
| `POST /v1/infers/rtc`                                  | `infer rtc set <json>`     |
| `DELETE /v1/infers?lease_id=`                          | `session quit`             |
| `POST /v1/commands`（`capability=robot/estop`）        | `robot estop`              |
| `POST /v1/commands`（`capability=robot/teleop`）       | `robot teleop`             |

> ⚠️ 上表的 `<scope>/<verb>` 能力名（`robot/estop` 一类）来自**命名统一 MR**，master 上仍是
> `estop` / `robot_execute` 这样的扁平名（兼容别名也在同一 MR 内）。

## 契约要点（前端实现，单点定义）

-   受控请求封装：统一注入 `X-Lease-Id`；非 2xx 抛出 `{ status, detail }`；**请求带超时**（缺省 15s，上传扫描 / 打包 120s），超时抛明确文案而不是永久 busy。
-   命令回执 `POST /v1/commands`：`status` 即命令结果（`ok` / `rejected` / `error`；`accepted` = push 型无回执），`data` 带结果字段（teleop 的 `teleop`/`mode`、episode 的 `episode`；仅推理会话额外回显 `recording`）。采集按钮以 `capture_status.running` 为权威，推理录制按钮可按回执即时翻转。
-   租约状态 `GET /v1/leases`：`expires_at` 为 ISO 字符串（北京时区），倒计时 = 本地时间差；续租定时器 = `renew_interval * 1000` ms。
-   `GET /v1/health` 也返回与会话状态同构的 `adapter` 缓存快照；会话状态 `GET /v1/captures` / `/v1/infers` 继续提供 `node_state` / `session_type` / `state` / adapter / policy / lease_id。三者的 adapter 段都带 `streams` 与**遥操作位**（`teleop` / `teleop_mode`）。两种会话状态的 `capture_status` 都展示机器人进程缓存的 `running`、`meta` 元信息全集与 `recording` recorder 诊断；只有 `/v1/captures.capture_status` 额外提供 `data_dir`，`/v1/infers.capture_status` 不提供（机器人进程原始字段以 [`http_contract.py`](../../src/motrix_edge/adapter/http_contract.py) 为准）；推理状态额外返回连接成功后的 `metadata`、`prompt` / `recording` / **`continuous`**（持续推理运行位）。
-   采集元信息选项：`GET /v1/captures/meta` 读列表（免租约）与写回执同构 `{meta: {分类: [选项]}}`；前端按返回的分类动态渲染选择框与管理的下拉（不硬编码分类，新分类无需改前端）。
-   `operator` 是逗号分隔的数据署名，不承担鉴权；登录主体由 BFF / Edge 的可信身份字段单独表达。多名采集人只使用 ASCII `,` 连接，不写数组或中文逗号。
-   推理面板提供 Prompt 输入（`POST /v1/infers/prompt` 预置，推理/录制前必须非空）；单步响应展示最后动作及 `actions` 列表。
-   **RTC 卡片**：展示 `GET /v1/infers` 的 `rtc`（enabled / 块长 H / 执行段 E / 后缀 S / 聚合函数 /
    步号与剩余 / 最近一块的 prefix·execution·suffix 切分），并可经 `POST /v1/infers/rtc` 运行期改参数。
-   WebRTC：`RTCPeerConnection` recvonly 视频轨 → `createOffer` → `setLocalDescription` →
    `POST /v1/webrtc/offer`（body `{sdp: pc.localDescription.sdp, type}`）→ `setRemoteDescription(answer)`；
    **必须发送含 ICE 候选的 `localDescription.sdp`**。
-   错误语义：`409`（无租约 / 已在环境 / 非法状态转移 / 节点未就绪）、`403`（异租约）、`410`（租约过期）、
    `501`（服务未注入）。UI 一律展示。

## 布局与可用性

-   **卡片可折叠**：收起暂时不用的卡片；头部保留关键摘要（租约状态 + 到期倒计时、node_state / session_state、「可发命令」、日志条数），收起也不丢状态。
-   **默认收起**：RTC 参数（高级）默认收起，需要时再展开；观测预览是**左栏首卡、默认展开**（见第 1 条），只有头部「预览显示」开关能收起它。
-   **按钮互锁与原因提示**：采集 / 录制的开始与结束 / 取消、持续推理 / 停止按运行位互锁；置灰时 `title` 说明「为什么不能点」（而不只是默默变灰）。
-   **快捷反馈**：右下角 toast（一行摘要，自动消失）+ 左下角日志抽屉（完整历史）；快捷键 `Esc` = 急停（输入框 / 下拉聚焦时不抢键）。
-   按钮 / 输入框设最小长度与 `whitespace-nowrap`，防止文字被挤压到两行。
-   状态值（如会话状态）在小屏**纵向堆叠**（label 在上、value 在下），避免右对齐覆盖输入框。

## 后续

-   多路相机选择 / 切换；遥操作（双向数据通道）按钮。
-   部署：`vite build` 产物由 Edge 静态托管（`server` 挂载 dist）。
