# robot-pipeline 深度流与深度观测

## 摘要

深度硬件流与深度观测发布是两个独立能力。机器人可只开启 RealSense 深度流以满足设备侧成像需求，
同时跳过主机侧对齐、深度像素读取、共享内存传输和数据落盘；只有 `aligned` 模式发布深度观测。

## 目标与边界

-   彩色流固定使用机型 profile 的 640×480、30 Hz，不用重复帧补足频率。
-   `stream_only` 只承担 USB/SDK 深度流成本，不承担对齐和深度数组复制成本。
-   深度仍是可选在线观测，不进入 MCAP、episode 元数据或彩色 JPEG 采集通路。
-   模式在机器人进程启动时确定；切换需要重启，不提供动态查询、后台对齐或独立深度频率。
-   本设计不调整曝光、自动曝光、RealSense SDK 或设备固件。

## 配置契约

```yaml
streams:
    cameras:
        profiles:
            cam_head:
                width: 640
                height: 480
                stream_fps: 30
                read_hz: 30
                depth_mode: stream_only # off | stream_only | aligned
```

| 模式          | 开启深度流 | 对齐到彩色 | 读取/复制深度数组 | 发布深度观测 |
| ------------- | ---------- | ---------- | ----------------- | ------------ |
| `off`         | 否         | 否         | 否                | 否           |
| `stream_only` | 是         | 否         | 否                | 否           |
| `aligned`     | 是         | 是         | 是                | 是           |

`depth_mode` 属于逐相机硬件流 profile。每路相机独立选择；省略时视为 `off`。`DEPTH_CAMERAS` 声明
机型的硬件能力，非深度相机只能省略该字段或显式使用 `off`，配置其他模式时启动失败。发布顺序始终按
`IMAGE_NAMES`，因此 YAML 键顺序不影响共享内存布局。

`robot.depth` 已移除，不提供旧字段兼容；该段只要出现（包括 `enabled: false`）就拒绝启动并提示迁移。
完全缺少逐相机 `depth_mode` 时保持 `off`。

## 运行时集合

机器人分别维护：

-   `DEPTH_CAMERAS`：机型声明的深度能力集合；
-   深度硬件流集合：profile 为 `stream_only` 或 `aligned` 的相机；
-   深度观测发布集合：profile 为 `aligned` 的相机。

`depth_camera_names()` 继续返回发布集合，作为机器人观测键、discover 能力和共享内存深度区的唯一
来源。硬件连接使用独立的流集合，不能用发布集合替代。

## RealSense 采集

`dual_piper` 与 `dual_alicia_piper` 均装配三路 RealSense，腕部 D405 按序列号连接；
两者默认三路均使用 `stream_only`。切换主手不改变相机硬件能力。
现场旧配置若使用腕部视频节点，须替换为 RealSense 序列号，并同步逐相机深度模式。

RealSense 连接参数明确区分 `enable_depth` 与 `align_depth`。`align_depth` 只能在深度流已开启时为真。
`stream_only` 仍配置并启动 Z16 深度流，但取帧后只检查并转换彩色帧，不创建或调用 `rs.align`，不调用
深度帧 `get_data()`，不返回深度数组、深度时间戳或深度时间元数据。

`aligned` 对帧组执行彩色对齐，并在本拍确有深度帧时返回独立的 `uint16` 副本。缺帧时本拍不得沿用
上一拍深度；相机读取失败沿用现有错误和健康状态机制。

## 在线契约与不落盘保证

只有发布集合中的相机可产生 `observations/depth/<camera>`：类型为
`uint16[height, width]`，并与同名彩色图对齐；原始值 `0` 表示无效像素。`off` 与 `stream_only` 的
discover、相机元数据及共享内存布局都声明深度不可用，不分配深度区。

深度使用独立的 `observations/depth/` 前缀。collector 只选择 `observations/images/`，状态事件也排除
深度前缀，因此任何模式都不把深度写入 MCAP。

## 验收

自动化测试覆盖配置映射、子集排序、驱动调用边界、共享内存布局、缺帧和无旧数据泄漏。实机使用同一
D405 在三种模式下分别预热并采集至少 60 秒，记录唯一彩色帧 FPS、丢帧、帧间隔及处理耗时 P95，
并完成亮 → 暗 → 亮恢复测试。`stream_only` 稳态目标为平均至少 29.5 FPS；达不到时报告瓶颈，不伪造帧。
