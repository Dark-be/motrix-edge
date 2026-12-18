import { useEffect, useState } from "react";
import { api, componentStream, type Manifest } from "./api";
import { formatDecimal } from "./format";

function formatValue(value: unknown): string {
    if (typeof value === "number") return formatDecimal(value);
    if (Array.isArray(value)) return value.map(formatValue).join(" · ");
    if (value === null || value === undefined) return "—";
    if (typeof value === "object") return JSON.stringify(value);
    return String(value);
}

function observationSources(manifest: Manifest | null) {
    return Object.entries(manifest?.components ?? {}).flatMap(([component, descriptor]) =>
        descriptor.kind === "camera" || descriptor.kind === "scene"
            ? []
            : descriptor.observations
                  .filter(({ transport }) => transport !== "stream")
                  .map(({ name }) => ({ component, name }))
    );
}

export function useAssemblyObservations(manifest: Manifest | null) {
    const sources = observationSources(manifest);
    const [values, setValues] = useState<Record<string, unknown>>({});
    const [error, setError] = useState("");
    useEffect(() => {
        let disposed = false;
        let pending = false;
        const read = async () => {
            if (pending) return;
            pending = true;
            try {
                const next = await Promise.all(
                    sources.map(async ({ component, name }) => {
                        const query = new URLSearchParams({ component, name });
                        const result = await api<{ value: unknown }>(`/v1/components/observations?${query}`);
                        return [`${component}.${name}`, result.value] as const;
                    })
                );
                if (!disposed) {
                    setValues(Object.fromEntries(next));
                    setError("");
                }
            } catch (cause) {
                if (!disposed) setError(String(cause));
            } finally {
                pending = false;
            }
        };
        if (!manifest) return;
        void read();
        const timer = window.setInterval(() => void read(), 1000);
        return () => {
            disposed = true;
            window.clearInterval(timer);
        };
    }, [manifest]);

    return { values, error };
}

export function AssemblyObservations({
    manifest,
    values,
    error,
}: {
    manifest: Manifest;
    values: Record<string, unknown>;
    error: string;
}) {
    const sources = observationSources(manifest);

    return (
        <div className="observation-list">
            {sources.map(({ component, name }) => (
                <div className="observation-row" key={`${component}.${name}`}>
                    <span className="observation-label">
                        {component} · {name}
                    </span>
                    <div className="observation-segments">
                        <code>{formatValue(values[`${component}.${name}`])}</code>
                    </div>
                </div>
            ))}
            {!sources.length && <span className="empty-value">暂无 JSON 观测</span>}
            {error && <p className="inline-error">{error}</p>}
        </div>
    );
}

function AssemblyCamera({ component, name }: { component: string; name: string }) {
    const [open, setOpen] = useState(false);
    const [image, setImage] = useState<string | null>(null);
    const [error, setError] = useState("");
    useEffect(() => {
        if (!open) return;
        let disposed = false;
        let timer: number | undefined;
        let url: string | null = null;
        let controller: AbortController | null = null;
        const read = async () => {
            controller = new AbortController();
            try {
                const blob = await componentStream(component, name, "color", controller.signal);
                if (!disposed) {
                    const next = URL.createObjectURL(blob);
                    setImage(next);
                    if (url) URL.revokeObjectURL(url);
                    url = next;
                    setError("");
                }
            } catch (cause) {
                if (!disposed) setError(String(cause));
            }
            if (!disposed) timer = window.setTimeout(() => void read(), 500);
        };
        void read();
        return () => {
            disposed = true;
            if (timer) window.clearTimeout(timer);
            controller?.abort();
            if (url) URL.revokeObjectURL(url);
            setImage(null);
        };
    }, [component, name, open]);

    return (
        <figure className="camera-item">
            <div className="camera-box">
                {image && <img src={image} alt={`${component} 实时画面`} />}
                {!image && (
                    <div className="camera-placeholder">
                        <span className="camera-icon">▣</span>
                        <small>{open ? "正在读取画面…" : "暂无画面"}</small>
                    </div>
                )}
            </div>
            <figcaption>
                {component}
                <button className="text-button" type="button" onClick={() => setOpen(!open)}>
                    {open ? "停止" : "开启"}
                </button>
            </figcaption>
            {error && <p className="inline-error">{error}</p>}
        </figure>
    );
}

export function AssemblyCameras({ manifest }: { manifest: Manifest }) {
    const cameras = Object.entries(manifest.components).flatMap(([component, descriptor]) =>
        descriptor.kind !== "camera"
            ? []
            : descriptor.observations
                  .filter(({ transport, channels }) => transport === "stream" && channels?.includes("color"))
                  .map(({ name }) => ({ component, name }))
    );
    return (
        <div className="camera-rail">
            {cameras.map(({ component, name }) => (
                <AssemblyCamera key={`${component}.${name}`} component={component} name={name} />
            ))}
            {!cameras.length && <p className="empty-value">暂无相机</p>}
        </div>
    );
}
