import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { extname, resolve, sep } from "node:path";
import { proxyEdge } from "./proxy.mjs";

const root = resolve(import.meta.dirname, "../dist");
const port = Number(process.env.PORT || 5173);
const mime = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml" };

createServer(async (request, response) => {
    try {
        const pathname = new URL(request.url, "http://localhost").pathname;
        if (pathname.startsWith("/api/edge/v1/")) {
            await proxyEdge(request, response, request.url.slice("/api/edge".length));
            return;
        }
        const file = resolve(root, `.${pathname === "/" ? "/index.html" : pathname}`);
        if (file !== root && !file.startsWith(root + sep)) {
            response.writeHead(403).end();
            return;
        }
        const body = await readFile(file);
        response.writeHead(200, { "content-type": mime[extname(file)] || "application/octet-stream" });
        response.end(body);
    } catch (error) {
        response.writeHead(502, { "content-type": "text/plain" });
        response.end(String(error));
    }
}).listen(port, "0.0.0.0", () => console.log(`Edge Console listening on :${port}`));
