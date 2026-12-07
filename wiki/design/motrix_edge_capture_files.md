# 本地采集文件目录

## 摘要

本地采集文件目录负责在允许的数据目录内发现、查看和打包已写出的 episode 文件对。它不属于机器人任务会话，不执行网络上传，也不持有上传任务状态。上传任务由独立的持久化 spool 与后台 Uploader 管理。

## 目标与边界

-   以原始文件名 stem 配对同名 `.mcap` 与 `.json`，逐项展示文件信息、侧车元信息和本地文件错误。
-   扫描只遍历指定目录的一层。允许目录限定为 adapter 上报的数据目录、`upload.data_dir` 及其子目录。
-   本地查看允许展示不符合 Loop 上传契约的文件；`ready` 仅表示可供本地选择或打包，不表示 Loop 可接收。上传前必须由 Uploader 重新完成严格预检。
-   页面选择集只服务扫描与打包交互，存在内存中；它不决定后台上传任务的身份或恢复。
-   打包是本地移动操作，上传保留源文件。移动、回滚和收尾重扫规则由下文定义。
-   本地文件目录与 `CaptureSession`、`InferSession` 的任务生命周期互不影响。

## 扫描与状态

缺省目录按请求 `folder_path` → adapter 数据目录 → `upload.data_dir` 选择。没有允许根时返回 `409`，越界目录返回 `400`；目录不存在返回 `404`。扫描按文件对生成 `ready` 或 `invalid`；配对缺失、JSON 无法解析或顶层不是对象时为 `invalid`。单个文件在扫描期间消失或不可读时只将该文件对标为 `invalid`，其余文件对仍可展示。每个文件计算完整 SHA-256；扫描不解析 MCAP 内容。文件对按文件名 stem 排序，数字后缀按数值排序。

侧车已知字段由读取侧的 [`CaptureFileCatalog.METADATA_SCHEMA`](../../src/motrix_edge/capture_files/catalog.py) 投影：`schema_version` 为整数、`duration_s` 为浮点数，`robot`、`task`、`vector_layout`、`signal_layouts`、`control`、`dropped` 为对象，`sha256`、`created_at`、`action_semantics` 为字符串。缺失或类型不符的已知字段在 `meta` 中为 `null`，不使文件对失效；未知字段保存在 `metadata_unknown`，完整 JSON 对象保存在 `metadata_content`。字段含义以写侧 episode JSON v1 为准，读取侧仅负责展示兼容。

扫描汇总返回 `folder_path`、`scanned_at`、`episodes`、`episode_count`、`ready_count`、`invalid_count`、`selected_episode_ids`、`suggested_pack_name`。每个 episode 返回 `episode_id`、`status`、`mcap`、`metadata`、`meta`、`metadata_content`、`metadata_unknown`、`errors`、`selected`。`mcap` 和 `metadata` 存在且可读时各含绝对路径、大小、修改时间及 SHA-256，否则为 `null`。为兼容旧页面，汇总仍带 `endpoint_configured`，固定为 `false`；它不是后台上传任务的配置或状态。

选择接口按 `episode_ids` 替换选择集，只接受当前扫描结果中的 `ready` 文件对；未知 ID 返回 `404`，不可选 ID 返回 `409`。重扫后不存在或变为 `invalid` 的文件对自动取消选择。扫描和打包共用一个非阻塞的重操作锁，并发返回 `409`；读状态不持有重操作锁。扫描结果是当前进程的页面快照，进程重启后由调用方重扫；上传进度另从持久化任务查询。

## HTTP 控制面

现有 `/v1/uploads` 扫描、选择、打包端点保持兼容，并要求有效的 `X-Lease-Id`（缺失 `409`、不匹配 `403`）。目录扫描、文件选择和打包由本地文件目录组件处理，具体路径与请求见 [HTTP 控制面](./motrix_edge_server.md#v1uploads本地-episode-扫描与打包)。旧的 `POST /v1/uploads/upload` 与 `/v1/uploads/retry` 固定返回 `501`，不改变文件或伪造排队状态；它们不作为新 Uploader 的入口。

后续上传 API 以文件对路径或稳定任务 ID 创建、查询和重试持久化任务；创建时必须复核允许目录和文件快照，不能依赖页面选择集作为权威输入。后台 worker 不依赖 HTTP 租约持续存在。其契约由后续 MR 的上传设计定义。

## 打包

包目录建在当前扫描目录的一级子目录，缺省名为 `pack<选中数量>`。包名必须是安全的单个路径段，非法名返回 `400`，重名返回 `409`；未扫描或未选择返回 `409`，源文件缺失返回 `404`。移动同名 `.mcap` 与 `.json`，不复制、不压缩；成功后清空已打包选择并重扫。回执包含 `name`、`path`、`episode_count`、`episode_ids`、`file_count`、`files`、`scan`、`warnings`。收尾重扫失败仍返回成功，`scan=null` 且 `warnings` 说明需要重新扫描。移动失败返回 `500` 并尽量回滚，未能移回的文件保留在包目录并报告路径，绝不删除残留数据。

## 配置

`upload.data_dir` 仅指定本地扫描的缺省目录和允许根。Loop endpoint、Mission 与身份属于后续 Uploader 配置，不由本地文件目录消费。
