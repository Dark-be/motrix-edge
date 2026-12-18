# Motrix Edge Console 0.1

单页采集界面，使用 Edge 现有 `/v1/*` API。采集流程与状态口径见 [设计文档](../wiki/design/motrix_edge_web_console.md)。

## 本地运行

先启动 Edge HTTP 服务（默认 `127.0.0.1:8000`），然后在本目录执行：

```bash
npm ci
npm run dev
```

访问 `http://localhost:5173/`。Vite 将 `/v1` 请求代理到 `127.0.0.1:8000`；如服务地址不同，调整 `vite.config.ts` 的代理目标。

采集人、采集任务及其他元信息选项经 `/v1/captures/meta` 从 Edge 运行目录的 `config/capture.yml` 获取。点击准备区的“编辑”可在弹窗内选择最多四位采集人和任务，也可手工填写；持有租约时还能在弹窗内新增、修改、删除已有选项。确认后若采集会话已就绪则立即同步，否则进入会话后自动同步；主页面只展示机器人回报的已同步信息。页面无需 BFF 或飞书登录。

## 构建

```bash
npm run build
```

生产环境需要让页面与 Edge API 同源，或为 `/v1` 配置反向代理。租约由操作员显式获取和释放；录制、遥操作、复位与急停仍由操作员手动触发。
