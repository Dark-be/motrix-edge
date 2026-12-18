# Edge Console 0.1

## 摘要

Edge Console 是 Motrix Edge 的浏览器工作台。源码位于本仓库 `console/`，由 Vite、React 和 TypeScript 构建；采集页沿用 #140，手动操作页按装配式机器人实际组件生成。Console 可托管在操作电脑上，经同源代理访问选定的机器人 Edge。

## 目标与边界

-   操作员能按顺序获取控制权、进入采集会话、同步采集信息、开始及结束一轮录制，并能取消当前一轮。
-   手动页读取 `/v1/components`，仅展示实际存在的机械臂和轮式底盘：机械臂按声明的操作名选择关节、位姿或增量动作空间，夹爪和地图导航使用同一 `component/execute` 命令通道。导航完成状态从观测读取，不把命令接收视为到位。操作名的已知输入布局由 Console 持有，组件清单不承担参数描述。
-   节点、机器人、租约、磁盘、观测和录制诊断在同页可见；后端未提供的数据明确显示为空。
-   顶栏沿用 Loop 前端的 Motphys 标识与 Motrix Loop 品牌，Edge Console 作为弱化的子产品名称；导航提供采集和手动操作两页。租约与频率栏、中央实时观测、右侧相机由两页共享，仅左栏随标签切换。采集页左栏保留准备、录制与状态；手动页左栏按组件展示目标输入。窄屏纵向排列。
-   点击顶栏 Edge 在线/离线状态可打开连接弹窗，查看当前地址并选择新的 Edge HTTP 地址；Vite 开发服务和 Node 生产服务均代理 `/api/edge/v1/*`，浏览器只连接 Console 电脑。浏览器可从局域网 HTTP 地址访问，因此租约与命令 ID 使用 `crypto.getRandomValues` 生成，不依赖安全上下文中的 `crypto.randomUUID`。每个 Edge 地址有独立的本地租约记录，切换机器人不复用租约。

## 操作流

1. `GET /v1/health` 获取 Edge 身份；采集页用首位采集人、手动页用本地操作员身份签发租约到 `POST /v1/leases`，并按 `renew_interval` 自动续期。仅当前浏览器保存自己创建的 lease id；其他持有人显示为占用，不接管。
2. `GET /v1/captures/meta` 从 Edge 运行目录的 `config/capture.yml` 读取选项。统一弹窗中采集人最多四栏，每栏可选已有 `operator` 或手填，末栏的 `+` 添加下一栏，行尾预留固定操作位以保证宽度一致；任务 `task_name` 同样可选或手填。弹窗内按分类管理已有选项，持租约可调用 meta API 新增、改名、删除并写回 `capture.yml`。其他类别按配置动态显示。点击确认后保存选择；若已经持租约并进入采集会话，先将新值增入配置，再以首次出现去重的英文逗号拼接采集人并调用 `POST /v1/captures/sync`。若会话尚未就绪，则标记待同步，在之后进入会话时自动执行。主页面以 `GET /v1/captures` 返回的 meta 为已同步信息来源，不将弹窗草稿显示为已同步结果。
3. 节点 `node_state=active`、采集会话 `state=ready`，且 `GET /v1/captures/precheck` 报告就绪、元信息已同步后，向 `POST /v1/commands` 提交 `capture/episode/start`。`end` 保存，`cancel` 丢弃当前轮。按钮按 `capture_status.running` 互锁，回执不当作运行位；同一时间只允许一个操作提交。
4. 停止录制后可退出会话；退出后可撤销租约。页面不在卸载时自动撤销控制权，以免刷新页面中断操作。
5. 持有有效租约时，可在录制区通过 `robot/teleop` 的 `enabled` 参数切换遥操作；可使用 `robot/reset` 复位机器人；急停使用 `robot/estop`，即使其他普通操作正在进行也保持可点，接受 `accepted` 回执。开关状态来自适配器快照，不把命令回执当作当前状态。

## 状态与显示

-   `GET /v1/captures` 是节点、会话、适配器、录制运行位、元信息、写入诊断、数据目录及磁盘的状态来源，每 2 秒刷新。页面不可见时暂停轮询，切回立即刷新；慢请求不叠加。
-   旧 adapter 的 `GET /v1/preview` 需持有效租约。中栏按臂展示关节、夹爪、动作、EEF 实测和目标；右栏相机经 WebRTC 播放。装配式机器人从 `/v1/components` 取得 JSON 观测清单，按名称读取机械臂与底盘实时状态；相机从声明的 `frame/color` 流读取压缩帧，由用户主动开启。两种观测与视频模式均跨标签共享，不将图像塞进 JSON。
-   录制详情将 `capture_status.recording` 的逐流已接收/丢弃计数归纳为机械臂、相机等短摘要；上轮结果仅显示完成/取消/失败、时长及数据丢失情况，不把诊断 JSON 直接显示在页面。`recording` 是写入诊断对象，是否正在录制只看 `capture_status.running`。
-   控制权栏的“运行频率”按钮跨页共享只读浮层，使用采集状态中缓存的 adapter `control_hz`、`measured_hz` 和 `streams` 展示机械臂、观测与逐相机的目标/实测频率、样本年龄和错误。装配式 adapter 暂未上报这些字段时显示为空，不把前端轮询频率冒充设备实测频率。
-   请求结果与错误以右下角按成功、失败着色的提示卡显示，5 秒后自动消失；轮询离线只提示一次，恢复时再次提示。Edge 离线时状态标记离线，控制按钮不可用。旧状态不得作为新录制的许可。

## 不在 0.1 中

文件扫描、打包、上传、推理和原语。相关接口及行为分别由 [HTTP 控制面](./motrix_edge_server.md)、[采集会话](./motrix_edge_session.md) 和 [租约](./motrix_edge_lease.md) 定义。
