import { defineConfig } from "vite";

export default defineConfig({
    server: {
        port: 5173,
        watch: { usePolling: true, interval: 1000 },
        proxy: { "/v1": { target: "http://127.0.0.1:8000", changeOrigin: true } },
    },
});
