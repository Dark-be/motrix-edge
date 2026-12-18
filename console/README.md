# Motrix Edge Console 0.1

采集与手动操作界面，使用 Edge 现有 `/v1/*` API。采集流程与状态口径见 [设计文档](../wiki/design/motrix_edge_web_console.md)。

## 本地运行

先启动目标机器人的 Edge HTTP 服务，然后在本目录执行：

```bash
npm ci
npm run dev
```

访问 `http://localhost:5173/`，在页面顶部填写机器人 Edge 地址，例如 `http://10.30.40.89:8000`。开发服务通过 `/api/edge/v1/*` 代理访问该地址；浏览器只需能访问 Console 电脑。

采集人、采集任务及其他元信息选项经 `/v1/captures/meta` 从 Edge 运行目录的 `config/capture.yml` 获取。点击准备区的“编辑”可在弹窗内选择最多四位采集人和任务，也可手工填写；持有租约时还能在弹窗内新增、修改、删除已有选项。确认后若采集会话已就绪则立即同步，否则进入会话后自动同步；主页面只展示机器人回报的已同步信息。

手动操作页按 `/v1/components` 展示机械臂和底盘。取得控制权后可下发关节、夹爪和地图导航目标。相对移动会先用当前地图位姿换算导航目标；导航进度来自 `navigation_status` 观测。没有采集映射的机器人会直接打开手动页。

## 构建

```bash
npm run build
```

生产运行先构建，再执行 `npm run serve`（默认监听 `0.0.0.0:5173`，可通过 `PORT` 指定端口）。Console 服务同样代理所选 Edge；页面与 API 保持同源。租约由操作员显式获取和释放；录制、遥操作、复位、急停与手动动作均由操作员触发。
