# Edge 机器人适配器

## 摘要

Edge 通过一个装配式 HTTP adapter 连接机器人进程。机器人进程拥有组件能力事实和目标解释；Edge 管理绑定、租约、命令转发与会话，不把臂数、关节维数或导航目标硬编码进 adapter。LLM 侧可依据代码或 Edge 的组件清单建立工具上下文，不要求机器人进程生成 LLM 描述。

## 边界

机器人进程的 `/v2/discover` 返回机型名、控制器和传感器的名称、操作名、观测名及流通道。发现结果只支持路由与 UI 展示，目标参数仍由具体控制器代码定义。Edge 的 `AssemblyAdapter` 缓存清单，通过 `AssemblyClient` 转发结构化请求。

```text
调用方 → Edge 组件路由 → AssemblyAdapter → robot-pipeline
                                           ├── robot.execute(component, operation, target)
                                           ├── robot.observe(component, name)
                                           └── robot.observe_stream(component, name, channel)
```

新机器人只需实现控制器、传感器和机型装配；无需增加 Edge 机型专属 adapter。Edge 的组件执行接口支持一条或一批 `{component, operation, target}` 命令。机器人端按实际组件能力执行，批量响应明确列出部分提交。

## 能力与会话

组件操作列表是具名控制能力的事实来源。Edge 旧 `EXECUTE` 会话标志表示可消费推理动作向量，不能用来表示具名组件命令；装配式 adapter 不宣称该标志。录制标志只表示机型提供 ACT MCAP episode 接口。录制会话期间可以调用组件操作，推理向量会话仍需单独适配。

Edge 不解析 `dual_piper.set_joint(...)` 之类的字符串，也不让 LLM 直接绕过 Edge。LLM 工具可由独立代码映射到 Edge 的结构化组件命令；Edge 仍统一处理连接状态和租约。

Edge 的 `robot reset` 通过装配式接口转发，初始目标只由机器人进程中的控制器配置决定。装配式 adapter 不使用旧向量 adapter 的 `HOME` 常量。可用视频流由发现结果中的通道直接列出；采集能力仍由机型录制实现声明。

对外以 `/v1/components` 的组件清单表示可用能力，包含各控制器和传感器的操作、观测与流。旧 `RobotCapabilities` 仅供现有采集/推理会话判断是否支持其固定向量契约，不作为装配式机器人的能力目录。

旧 adapter 的臂和相机裁剪配置只适用于向量布局。装配式 adapter 明确拒绝该配置，避免设置被接受却不生效；组件清单与流通道以机器人进程的发现结果为准。

## 观测与流

标量与结构化状态由 `/v2/observations` 按组件查询。图像与深度通过 `/v2/streams` 传输；传感器声明可用通道及采样参数。新机型不依赖关节向量共享内存布局，地图位姿和导航状态可与机械臂关节并列暴露。

具体装配规则见 [机器人控制器与传感器架构](./robot_assembly.md)，运行时见 [robot-pipeline 运行时](./robot_pipeline_runtime.md)。
