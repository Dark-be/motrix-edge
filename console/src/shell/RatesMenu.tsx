import type { ReactNode } from "react";

import { cameraFpsSummary, formatRate, runtimeRateSummary } from "../cameraFps";
import { useEdge } from "../edge";
import { Dropdown } from "./Dropdown";
import { Chip, type ChipTone } from "./controls";

function age(value: number | null | undefined): string {
    return typeof value === "number" && Number.isFinite(value) ? `${value.toFixed(3)}s` : "—";
}

/** 顶栏运行频率下拉：收起显示 arm / camera 实测摘要，展开区分目标、实测、样本年龄与错误。 */
export function RatesMenu() {
    const { health, adapter } = useEdge();
    const current = health?.adapter ?? adapter;
    const streams = current?.streams;
    const cameras = Object.entries(streams?.cameras ?? {});
    const cameraSummary = cameraFpsSummary(streams);
    const hasMeasured =
        typeof current?.measured_hz === "number" ||
        cameras.some(([, camera]) => typeof camera.measured_hz === "number");
    const hasError = cameras.some(([, camera]) => Boolean(camera.error));
    const tone: ChipTone = hasError ? "red" : hasMeasured ? "green" : "slate";

    return (
        <Dropdown
            panelClass="w-[26rem]"
            title="运行频率：目标与实测分开展示"
            label={
                <Chip
                    tone={tone}
                    label="rates"
                    value={runtimeRateSummary(current?.measured_hz, streams)}
                    title={cameraSummary.title}
                />
            }
        >
            <div className="space-y-2">
                <RateSection title="机械臂">
                    <RateRow label="控制循环" target={current?.control_hz} measured={current?.measured_hz} />
                    <RateRow
                        label="从臂状态采样"
                        target={streams?.state_hz}
                        measured={streams?.measured_state_hz}
                        sampleAge={streams?.state_last_sample_age_s}
                    />
                    <RateRow label="主臂读取" target={streams?.leader_read_hz} measured={null} />
                </RateSection>

                <RateSection title="在线观测">
                    <RateRow
                        label="观测聚合"
                        target={streams?.observation_hz}
                        measured={streams?.measured_observation_hz}
                        sampleAge={streams?.observation_last_sample_age_s}
                    />
                </RateSection>

                <RateSection title="相机">
                    {cameras.length === 0 ? (
                        <p className="text-[11px] text-faint">没有逐相机频率数据</p>
                    ) : (
                        cameras.map(([name, camera]) => (
                            <div key={name} className="rounded border border-line bg-panel px-2 py-1.5">
                                <div className="mb-1 flex items-center justify-between gap-2">
                                    <span className="truncate font-mono text-[11px] text-ink" title={name}>
                                        {name}
                                    </span>
                                    {camera.error && (
                                        <span className="truncate text-[10px] text-rose-300" title={camera.error}>
                                            {camera.error}
                                        </span>
                                    )}
                                </div>
                                <RateRow
                                    label="成功读取"
                                    target={camera.read_hz}
                                    measured={camera.measured_hz}
                                    sampleAge={camera.last_sample_age_s}
                                />
                                <DetailRow label="硬件 stream 目标" value={formatRate(camera.stream_hz)} />
                            </div>
                        ))
                    )}
                </RateSection>

                <p className="text-[10px] text-faint">
                    实测值来自 robot-pipeline 最近窗口；主臂读取当前只上报目标频率，不显示伪造的实测值。
                </p>
            </div>
        </Dropdown>
    );
}

function RateSection({ title, children }: { title: string; children: ReactNode }) {
    return (
        <section className="space-y-1 rounded border border-line bg-panel2 p-2">
            <h3 className="text-[10px] font-semibold uppercase tracking-wide text-faint">{title}</h3>
            {children}
        </section>
    );
}

function RateRow({
    label,
    target,
    measured,
    sampleAge,
}: {
    label: string;
    target: number | null | undefined;
    measured: number | null | undefined;
    sampleAge?: number | null;
}) {
    const detail = `目标 ${formatRate(target)} / 实测 ${formatRate(measured)}${
        sampleAge !== undefined ? ` / 样本 ${age(sampleAge)}` : ""
    }`;
    return <DetailRow label={label} value={detail} />;
}

function DetailRow({ label, value }: { label: string; value: string }) {
    return (
        <div className="flex items-baseline justify-between gap-3">
            <span className="shrink-0 text-[10px] text-muted">{label}</span>
            <span className="tnum min-w-0 truncate font-mono text-[11px] text-ink" title={value}>
                {value}
            </span>
        </div>
    );
}
