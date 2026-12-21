import { useEffect, useState } from "react";
import { api, type Manifest } from "./api";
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

export function assemblyCameraNames(manifest: Manifest): string[] {
    return Object.entries(manifest.components).flatMap(([component, descriptor]) =>
        descriptor.kind !== "camera"
            ? []
            : descriptor.observations
                  .filter(({ transport, channels }) => transport === "stream" && channels?.includes("color"))
                  .map(({ name }) => `${component}.${name}`)
    );
}
