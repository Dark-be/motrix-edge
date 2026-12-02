export interface CameraRate {
    stream_hz?: number | null;
    read_hz?: number | null;
    measured_hz?: number | null;
}

export interface CameraStreams {
    state_hz?: number | null;
    measured_state_hz?: number | null;
    state_last_sample_age_s?: number | null;
    leader_read_hz?: number | null;
    observation_hz?: number | null;
    measured_observation_hz?: number | null;
    observation_last_sample_age_s?: number | null;
    cameras?: Record<string, CameraRate>;
}

export interface CameraFpsSummary {
    value: string;
    title: string;
}

export function formatRate(value: number | null | undefined): string {
    return typeof value === "number" && Number.isFinite(value) ? `${value.toFixed(1)}Hz` : "—";
}

/** RATES 收起态：机械臂控制实测值 + 相机成功读取实测值。 */
export function runtimeRateSummary(
    measuredControlHz: number | null | undefined,
    streams: CameraStreams | null | undefined
): string {
    return `arm ${formatRate(measuredControlHz)} · cam ${cameraFpsSummary(streams).value}`;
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
                          `${name}: stream ${formatRate(camera.stream_hz)} / read ${formatRate(
                              camera.read_hz
                          )} / measured ${formatRate(camera.measured_hz)}`
                  )
                  .join("\n");
    return { value, title };
}
