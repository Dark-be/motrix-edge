export interface CameraRate {
    stream_hz?: number | null;
    read_hz?: number | null;
    measured_hz?: number | null;
}

export interface CameraStreams {
    cameras?: Record<string, CameraRate>;
}

export interface CameraFpsSummary {
    value: string;
    title: string;
}

function rate(value: number | null | undefined): string {
    return typeof value === "number" && Number.isFinite(value) ? `${value.toFixed(1)}Hz` : "—";
}

/** 顶栏相机成功读取频率摘要；目标频率只放在 tooltip，不冒充实测值。 */
export function cameraFpsSummary(streams: CameraStreams | null | undefined): CameraFpsSummary {
    const entries = Object.entries(streams?.cameras ?? {});
    const measured = entries
        .map(([, camera]) => camera.measured_hz)
        .filter((value): value is number => typeof value === "number" && Number.isFinite(value));
    const rounded = measured.map((value) => value.toFixed(1));
    const value =
        rounded.length === 0
            ? "—"
            : new Set(rounded).size === 1
              ? `${rounded[0]}Hz`
              : `${Math.min(...measured).toFixed(1)}–${Math.max(...measured).toFixed(1)}Hz`;
    const title =
        entries.length === 0
            ? "相机实测读取频率尚不可用"
            : entries
                  .map(
                      ([name, camera]) =>
                          `${name}: stream ${rate(camera.stream_hz)} / read ${rate(camera.read_hz)} / measured ${rate(camera.measured_hz)}`
                  )
                  .join("\n");
    return { value, title };
}
