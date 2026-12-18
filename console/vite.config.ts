import { defineConfig } from "vite";
import { proxyEdge } from "./server/proxy.mjs";

export default defineConfig({
    plugins: [
        {
            name: "edge-proxy",
            configureServer(server) {
                server.middlewares.use("/api/edge", (request, response) => {
                    void proxyEdge(request, response, request.url || "/");
                });
            },
        },
    ],
    server: {
        port: 5173,
        watch: { usePolling: true, interval: 1000 },
    },
});
