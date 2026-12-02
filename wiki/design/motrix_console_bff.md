# Motrix Console BFF

## 摘要

`console/` 是正式子项目：同一个 Node 进程托管 React 构建产物、飞书 OAuth、HttpOnly 登录会话、
静态 Edge / Harness Provider 注册表和浏览器到后端服务的 HTTP 代理。分布式 Edge 不保存飞书 App Secret，也不接收动态
OAuth 回调；Console 使用每台 Edge 独立的共享密钥签署登录主体，Edge 验证签名后将控制面身份与
采集元信息中的数据署名分别处理。

## 目标与边界

-   飞书只登记一个稳定回调地址，属于固定 Console 域名。
-   浏览器只持有 Console 的 HttpOnly Cookie，不把飞书 token 或代理签名密钥暴露给 JavaScript。
-   Edge 地址只能来自服务端静态注册表；浏览器不能提交任意代理目标，避免 SSRF。固定可信局域网可
    为单台设备显式启用 `trustedNetwork`，不配置 HMAC，但必须用网络 ACL 限制 Edge 入口。
-   Console 不取代 Edge 租约和状态机；受控请求仍携带原 `X-Lease-Id`，Edge 作最终校验。
-   Console 只在已登录后代理 Edge API；代理时附加签名身份。`operator` 是数据署名而非鉴权主体，
    可由浏览器提交多名采集人；服务端只在其缺失或空白时用登录人的展示名补默认值。
-   Console 不按浏览器或采集笔记本的来源 IP 设置白名单；设备更换网络地址不影响登录。飞书 Session、
    可选租户限制、租约和服务端静态 Edge 目标注册仍分别约束用户身份、控制权与代理目的地。
-   `http://localhost:8000` 是浏览器所在机器的内建直连目标，不经过 BFF、无需出现在静态注册表；请求不携带
    Console Cookie。若浏览器与 Console 部署机不是同一台机器，部署机上的 Edge 必须用部署机可达地址登记到
    `edges`，不能用 `localhost`。
-   首版代理普通 HTTP API 与 WebRTC offer 信令；WebRTC 媒体仍由浏览器和 Edge 直接协商。
-   Harness Provider 同样只来自 `harnessProviders` 静态注册表，并限制为任务目录、session、事件、
    primitive 和媒体读取路由；Provider 不能借代理访问任意路径。

## 拓扑

```text
Browser
  │  Cookie / same origin
  ▼
console/server (Node, fixed host)
  ├─ /api/auth/*
  ├─ /api/edges
  ├─ /api/edges/{edge_id}/v1/*
                 │ HMAC signed identity + X-Lease-Id
                 ▼
  │           Edge A/B/C
  └─ /api/harness/providers/{provider_id}/*
                          │ allowlisted session API
                          ▼
                    RPent / future Agent Provider
```

## 配置

Console 从 `console/console.config.json` 读取非敏感配置，Secret 只从环境变量读取：

```json
{
    "host": "0.0.0.0",
    "port": 5174,
    "frontendUrl": "https://console.example.com",
    "redirectUri": "https://console.example.com/api/auth/feishu/callback",
    "cookieSecure": true,
    "allowedTenants": ["tenant_key_1"],
    "harnessProviders": {
        "rpent-local": {
            "label": "RPent · Motrix Edge",
            "kind": "rpent",
            "baseUrl": "http://127.0.0.1:8765"
        }
    },
    "edges": {
        "piper-a": {
            "label": "双臂 Piper A",
            "baseUrl": "http://10.30.20.80:8000",
            "sharedSecretEnv": "MOTRIX_CONSOLE_EDGE_PIPER_A_SECRET"
        }
    }
}
```

`allowedTenants` 非空时只允许列出的飞书 `tenant_key` 登录；空列表仅用于不限制租户的开发环境。
环境变量 `MOTRIX_CONSOLE_FEISHU_ALLOWED_TENANTS` 可用逗号分隔列表覆盖该配置，生产环境应显式设置。

每台 Edge 只配置对应共享密钥：

```yaml
auth:
    console_proxy:
        enabled: true
        shared_secret_env: MOTRIX_EDGE_CONSOLE_SHARED_SECRET
        max_clock_skew_s: 30
```

Console 与该 Edge 的两个环境变量值必须相同。

### 可信局域网模式

实验室固定 IP **Edge** 可在单条静态注册项设置 `"trustedNetwork": true` 并省略 `sharedSecretEnv`。该模式
仍要求浏览器先登录飞书，且 Console 在转发 `POST /v1/captures/sync` 前删除浏览器提交的
历史 `operator_identity` / `capture_context`，用服务端登录 Session 校验控制面身份；合法的字符串
`operator` 原样保留，缺失或空白时才使用飞书展示名补默认负责人。但是 Edge
不再能独立验证请求是否来自 Console，因此部署必须通过主机防火墙、交换机 ACL 或隔离管理网保证 Edge
控制端口只接受 Console 主机。`trustedNetwork` 与 `sharedSecretEnv` 互斥；非固定可信网络必须使用
HMAC 模式。这里的“可信网络”描述 Console → Edge 链路，不是 Browser → Console 的采集笔记本 IP
白名单。

## 签名契约

Console 为每个代理请求生成：

-   `X-Motrix-Subject`：规范飞书主体；
-   `X-Motrix-Name`：展示名；
-   `X-Motrix-Timestamp`：Unix 秒；
-   `X-Motrix-Nonce`：一次性随机值；
-   `X-Motrix-Signature`：HMAC-SHA256。
-   `X-Motrix-Identity`：Base64URL 编码的完整飞书身份 claims。

签名输入依次包含版本、时间、nonce、HTTP 方法、原始路径、body SHA-256、subject、display name、
完整身份 claims。
Edge 校验时间窗口、常量时间签名比较和 nonce 未使用；同一 nonce 在窗口内重放会被拒绝。

## 采集身份

`POST /v1/captures/sync` 在启用 Console proxy 验证时必须带有效签名。Edge 要求签名 subject 与
活跃租约 `holder_subject_id` 相同；历史身份结构不再进入采集元信息，`operator` 只在缺失或空白时补
默认值。浏览器 body 中的 `operator_identity` / `capture_context` 永远不作为可信事实；普通
`operator` 只作为数据署名保存，不作为权限判断依据。

## 运行

先构建并启动 Node Console，再分别启动 Edge：

```bash
cd console
npm ci
npm start

uv run --env-file .env motrix-edge run --config /etc/motrix-edge/edge.yml
```

`npm start -- --host 127.0.0.1 --port 5183 --public-url http://127.0.0.1:5183` 会先构建，再以命令行值
覆盖本次进程的监听地址与公开 OAuth 地址；`npm run server -- --port 5183` 跳过构建、直接运行已有
`dist/`。`frontendUrl` / `redirectUri` 缺省仍来自 `console.config.json`；传 `--public-url` 时二者分别
变为该根地址和 `<根地址>/api/auth/feishu/callback`。飞书后台必须登记完全一致的 callback；程序不能
绕过这项平台校验。
