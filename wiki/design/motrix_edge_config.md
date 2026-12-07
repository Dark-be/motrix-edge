# 配置与命令行（config / CLI）

## 摘要

`src/motrix_edge/config/` 统一解析配置与日志路径。Edge 与 robot-pipeline 各自只有一个运行根目录，
其下固定使用 `config/` 和 `logs/`；包内 YAML 仅作只读默认值。CLI 分两处：入口与子命令在
`__main__.py`（console script `motrix-edge` 与
`python -m motrix_edge` 共用同一 `main()`），交互式会话集中在 `utils/cli.py`（`CliSession`）。

> 迁移（issue #10）：仓库根顶层 `config/` 目录与 `_GLOBAL_CONFIG.py`（`ROOT_DIR` / `CONFIG_DIR` /
> `DATA_PATH` / `LOG_PATH` 仓库根推导常量）已删除——顶层 `config/` 与 robot-pipeline 顶层
> `config` 包同名会干扰 ruff isort 的 first-party 分类；`edge.yml` 移入包内作 package data。

## 运行目录契约

| 进程           | 根目录变量                  | 未设置时的根目录              |
| -------------- | --------------------------- | ----------------------------- |
| Edge           | `MOTRIX_EDGE_DIR`           | `<cwd>/motrix-edge`           |
| robot-pipeline | `MOTRIX_ROBOT_PIPELINE_DIR` | `<cwd>/motrix-robot-pipeline` |

每个根目录的布局固定：`<root>/config` 放现场配置，`<root>/logs` 放运行日志。路径函数在调用时读取
环境变量，不缓存 import 时的结果；测试、嵌入式调用和同一解释器内重配不会拿到陈旧路径。容器必须传入
**容器内可见路径**，并把对应目录挂载到持久卷；宿主路径不能直接作为容器内路径使用。

`MOTRIX_CONFIG_DIR` 与 `XDG_STATE_HOME` 不再参与这两个进程的路径解析。运行根变量为空时才使用
`<cwd>` 兜底，因此生产与容器部署应显式设置根目录，避免启动目录变化导致读写位置变化。

## 配置路径与加载

-   **优先级**：① `<root>/config/<name>` 中的现场配置；② 包内默认 YAML（只读兜底）。
-   `load_config(name)` 只读，不创建目录或复制文件。现场配置缺失时直接读取包内默认，避免普通启动
    在只读镜像或 bind mount 上产生副作用。
-   **`capture.yml`**（采集元信息选项，`capture meta` 命令族维护）：与 `edge.yml` 同一套优先级——
    现场文件可写、包内默认只读；`CaptureMetaStore` 首次访问时才把默认内容写入
    `<root>/config/capture.yml`（构造不做 IO，目录不可写时降级只读）；见
    [采集元信息选项（capture meta）](./motrix_edge_capture_meta.md)。
-   `load_config(name)`：外界文件存在 → 读取；否则若 `name ∈ DEFAULT_CONFIG_FILES`
    （`("edge.yml", "capture.yml")`）读包内默认；均缺失 → `{}`（兜底不抛错）。
    **robot-pipeline 侧刻意整体更严（错误前置）**——差异细节与单点出处在
    [机器人机型配置与机器档案](./robot_pipeline_machine_profile.md)，本文只描述 edge 侧行为。
-   `run --config <path>`：指定任意 yaml 路径（如 `/etc/motrix-edge/edge.yaml`）；
    **路径不存在 → `SystemExit("error: File ... does not exist.")`**（干净报错，不回显 traceback）。

路径助手（两个项目各自的 `config/__init__.py` 使用同一语义；`load_config` 的严格程度差异见上）：

| 函数 / 常量                  | 说明                                                                                                           |
| ---------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `get_root_dir()`             | 环境变量指定的根；未设置时回落到 `<cwd>/<project-name>`                                                        |
| `get_config_dir()`           | `<root>/config`                                                                                                |
| `config_path(name)`          | `<root>/config/<name>`                                                                                         |
| `writable_config_path(name)` | 仅 **edge** 侧：与 `config_path(name)` 相同，供写配置的组件（`capture_meta`）用；robot-pipeline 侧没有这个别名 |
| `get_log_dir()`              | `<root>/logs`                                                                                                  |

配置段：

| 段           | 说明                                                                                               | 消费方                |
| ------------ | -------------------------------------------------------------------------------------------------- | --------------------- |
| `INFO_LEVEL` | 日志级别（DEBUG / INFO / ERROR）                                                                   | 日志                  |
| `identity`   | 设备身份（edge_id / edge_name / edge_version）                                                     | identity              |
| `lease`      | 租约 ttl / renew_interval                                                                          | lease                 |
| `server`     | HTTP 监听 host / port                                                                              | server                |
| `adapter`    | 机器人进程发现 host / port（缺省 127.0.0.1:8090）                                                  | node / adapter        |
| `capture`    | 采集会话配置（观测由节点级持续写入，`obs_freq` 不再被会话消费）                                    | node / CaptureSession |
| `policy`     | 推理节点默认 host / port；策略类型、图像参数和 action_horizon 由客户端默认值或服务端 metadata 决定 | policy                |
| `upload`     | 本地采集目录（data_dir）                                                                           | CaptureFileCatalog    |

## 命令行接口（CLI）

| 命令                                | 说明                                                                  |
| ----------------------------------- | --------------------------------------------------------------------- |
| `motrix-edge run`                   | 启动节点（阻塞式主循环 + 内嵌 web 线程）；`--config` 指定配置文件路径 |
| `motrix-edge adapters list`         | 列出所有已注册的机器人 / 策略适配器（不触发 SDK 导入）                |
| `motrix-edge adapters detail`       | 列出已注册机器人适配器的能力详情（静态，不探活）                      |
| `motrix-edge version` / `--version` | 显示版本号（单一来源 `pyproject.toml [project].version`）             |
| `motrix-edge --help`                | 查看帮助与可用子命令                                                  |

交互式 `run` 使用 `prompt_toolkit` 统一处理终端输入与输出：

-   **单一落点**：`utils/cli.py` 的 `CliSession`（输入循环 + `CommandCompleter` 补全 + `execute_line`
    解析下发 + `format_result` 回执格式化），`__main__.py` 只做入口、子命令与装配。
-   `PromptSession` 提供可编辑行输入、历史记录与命令补全（基于 `CommandRegistry`，CLI / HTTP 共享同一命令契约），
    底部工具栏在识别出命令后提示其位置参数（如 `robot execute` → `参数: action layout`）。
-   `patch_stdout` 使 node / web / 会话线程的 `print` 输出（含 `debug_print`）不打断当前输入行。
-   EOF / Ctrl-C 仅退出 CLI 输入线程；`EdgeNode` 主循环与生命周期清理不受影响。
-   一次性子命令（`adapters` / `version`）直接打印后退出，无需交互会话。
-   行命令提交给共享 `CommandBus`（与 HTTP 同一注册表、同一状态校验与回执语义；参数保留 CLI
    文本形状，权限差异只有租约）——见 [命令总线（CommandBus）](./motrix_edge_command_bus.md)；`prompt-toolkit` 是
    显式依赖（`pyproject.toml`）。

运行拓扑：`run` = node 主线程持续运行 `EdgeNode`（CLI 键盘线程经注册表解析行命令 → `push` 到
共享 `CommandBus`）+ web 作为独立线程跑 FastAPI。

**启动概览（可观测启动）**：`run` 启动时打印一份「实际生效上下文」，规则单点在
`utils/banner.py`（字段契约 `StartupOverview`）：

-   **终端**（`stdout` 是 tty）：打印卡片——根目录 / 配置 / 日志 / 日志级别 / 服务地址 / 机器人
    探测目标，按**显示宽度**（CJK 全角 = 2 列）对齐；布局锚点（缩进 / 标签列 / 分隔线）只用
    宽度无歧义的字符（分隔线是 ASCII `-`），因此在「ambiguous 算 1 列」和「算 2 列」两类中文
    终端下都不会折行；
-   **非终端**（systemd / `nohup` / 管道 / `docker logs`）**或**开启文件日志：改打（补打）一行
    `key=value` 摘要，走 `debug_print(..., force=True)` —— 摘要是**程序输出**，不受 `INFO_LEVEL`
    过滤（`INFO_LEVEL: ERROR` 时也要有启动地址），便于 grep / 归档；
-   uvicorn 的启动 / 关停 INFO **一律**降为 WARNING（`uvicorn_log_config(quiet_startup=True)`）：
    卡片或摘要已给出服务地址，非终端的**启动期输出**只有那一行摘要（节点进入运行后的 IDLE / 主循环
    日志照常按 `INFO_LEVEL` 输出，不属于启动概览）；端口占用等 WARNING 以上照常输出。
    `debug_print` 只在终端上色，重定向 / 管道不带 ANSI；`stdin` 不是终端（含 fd 0 关闭时
    `sys.stdin is None`）时不启动 CLI 输入线程；`stdout` 关闭（`sys.stdout is None`）同样按非
    终端处理（走摘要、不着色，uvicorn 的着色判定也显式传入同一个 `stdout_is_tty()`）。
-   `server` 段 / `server.host` / `server.port` 经 `utils/ports.coerce_section|coerce_host|coerce_port`
    校验：只有「缺失 / `null` / 空串」算未配置（host 回落 `0.0.0.0`、port 回落 8000）；其它类型
    （`server: false`、`host: 0`、浮点 / 布尔端口等）启动期直接 `error: ...` 退出，**不静默降级**
    成 `0.0.0.0` 或截断值。`port: 0` 也会被拒（uvicorn 由内核分配临时端口，而卡片 / 摘要在绑定前
    生成，给不出可连接地址）。
-   卡片 / 摘要里的外部配置值（`root` / `config` / 服务与探测地址）经 `escape_control` 转义控制
    字符（换行 / ANSI 等），保证摘要恒为一行、非终端输出不含控制序列；`node.py` 的状态日志
    （IDLE 的探测 host、READY 的 discover 自报 name）同样转义，避免伪造日志行 / 污染看板。

机器人探测目标（`adapter` 段 host / port）由 `motrix_edge.adapter.resolve_discover_target` **单点**
推导：探测、IDLE 状态日志与启动概览共用；host / port 与 `server` 段同一口径——只有「缺失 / `null` /
空串」算未配置，其它类型启动期干净退出（段非映射 → `error: adapter 必须是映射`；host 非字符串 →
`error: adapter.host 必须是字符串`）。
节点内不抛崩：端口非法时**只**把端口回落缺省（host 仍取 `resolve_discover_host` 的配置值，不被端口
错误连坐），host 本身非法则连 host 一起回落缺省，两种情况都只告警一次。

**文件日志开关**：环境变量 `MOTRIX_EDGE_LOG_FILE=1` 开启文件日志（**缺省关闭**，防长期运行塞满
磁盘）——同时控制 `debug_print` 的 `logs/log_*.txt` 与 uvicorn 的 `logs/uvicorn.log`（access
只写文件）；关闭时只静默 HTTP access（不写文件、不刷终端），uvicorn 启动 / 错误日志仍写终端
（WARNING 以上：端口占用 bind 失败、uvicorn 内部异常排障可见；启动 / 关停 INFO 已按上文「启动概览」
一律降为 WARNING），终端 `print` 不受影响。

## 相关文档

-   各包配置细节见对应包文档：[按包索引](./motrix_edge_architecture.md#按包索引分包导航)
-   代码入口：`src/motrix_edge/config/`、`src/motrix_edge/__main__.py`（入口 / 子命令）与
    `src/motrix_edge/utils/cli.py`（交互式会话）—— 随 **feat/6**（任务运行时核心）落地
