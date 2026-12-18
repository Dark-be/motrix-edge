/** Proxy one Edge request. The browser chooses the target for each request. */
export async function proxyEdge(request, response, path) {
    try {
        const address = request.headers["x-edge-url"];
        const edge = new URL(address);
        if (!["http:", "https:"].includes(edge.protocol)) throw new Error("Edge address must use HTTP(S)");
        const target = new URL(path, edge.origin);
        const upstream = await fetch(target, {
            method: request.method,
            headers: {
                ...(request.headers["content-type"] ? { "content-type": request.headers["content-type"] } : {}),
                ...(request.headers["x-lease-id"] ? { "x-lease-id": request.headers["x-lease-id"] } : {}),
            },
            body: request.method === "GET" || request.method === "HEAD" ? undefined : request,
            duplex: "half",
        });
        response.writeHead(upstream.status, {
            "content-type": upstream.headers.get("content-type") || "application/json",
        });
        response.end(Buffer.from(await upstream.arrayBuffer()));
    } catch (error) {
        response.writeHead(502, { "content-type": "application/json" });
        response.end(JSON.stringify({ detail: String(error) }));
    }
}
