# robot-pipeline 深度观测

## 边界

深度是可选的在线观测，不是采集数据。启用后，机器人进程把与彩色图对齐的 16 位深度图发布为
`observations/depth/<camera>`，经共享内存交给 Edge adapter；默认关闭。

本能力不包含：MCAP/数据集落盘、点云、世界坐标、手眼标定或深度查询 HTTP 接口。这些能力若有
需求，应分别设计，不能借用彩色 JPEG 采集通路。

## 配置

```yaml
robot:
  depth:
    enabled: false
```

当前只提供整机型开关。开启后会启用该机型所有具备深度能力的相机，顺序由机器人型号声明，避免
机器人进程与 Edge 各自维护一份逐路映射。

| 机型                | 可提供深度的相机                   |
| ------------------- | ---------------------------------- |
| `dual_piper`        | 头部、左腕、右腕三路 RealSense     |
| `dual_alicia_piper` | 头部 RealSense                     |
| `test_robot`        | 头部合成深度（用于离线契约测试）   |
| `single_piper`      | 无                                 |

## 在线契约

- 键：`observations/depth/<camera>`；
- 类型：`uint16[height, width]`；
- 深度已由 RealSense SDK 对齐到同名彩色图，`depth[v, u]` 与彩色像素同网格；
- 原始值 `0` 表示无效像素；本阶段不在 Edge 中换算米或世界坐标；
- 共享内存 v7 在彩色图区域后追加可选深度区；关闭时深度路数为 0，不占数据区。

## 不落盘保证

深度使用独立的 `observations/depth/` 前缀。采集器只选择 `observations/images/` 写 JPEG，状态队列也
显式排除深度前缀，因此无论兼容调度还是多频调度，深度都不会进入 MCAP 或 episode 元数据。
