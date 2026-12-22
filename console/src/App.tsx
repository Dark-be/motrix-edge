import { useCallback, useEffect, useRef, useState } from "react";
import {
    api,
    command,
    getEdgeUrl,
    leaseStorageKey,
    newId,
    setEdgeUrl,
    type CaptureSnapshot,
    type Health,
    type LeaseStatus,
    type Manifest,
    type Precheck,
    type Preview,
} from "./api";
import { ManualPage } from "./ManualPage";
import { assemblyCameraNames, AssemblyObservations, useAssemblyObservations } from "./SharedTelemetry";
import { formatDecimal } from "./format";

const savedOperatorKey = "motrix-capture-operator";

function joinOperators(operators: string[]): string {
    return [...new Set(operators.map((name) => name.trim()).filter(Boolean))].join(",");
}

function nice(value: unknown): string {
    if (value === null || value === undefined || value === "") return "—";
    if (typeof value === "number") return value.toFixed(3).replace(/\.000$/, "");
    if (typeof value === "object") return JSON.stringify(value);
    return String(value);
}

function bytes(value?: number): string {
    if (value === undefined) return "—";
    return `${(value / 1024 ** 3).toFixed(1)} GB`;
}

function countdown(expiresAt: string | null, now: number): string {
    if (!expiresAt) return "—";
    const remaining = Math.max(0, Math.ceil((new Date(expiresAt).getTime() - now) / 1000));
    return `${Math.floor(remaining / 60)}:${String(remaining % 60).padStart(2, "0")}`;
}

function Detail({ label, value }: { label: string; value: unknown }) {
    return (
        <div className="detail">
            <span>{label}</span>
            <strong title={nice(value)}>{nice(value)}</strong>
        </div>
    );
}

function countSummary(value: unknown): string {
    if (!value || typeof value !== "object" || Array.isArray(value)) return "—";
    const counts = Object.entries(value).filter(
        (entry): entry is [string, number] => typeof entry[1] === "number" && Number.isFinite(entry[1])
    );
    if (!counts.length) return "0";
    const state = counts.filter(([name]) => name === "state").reduce((sum, [, count]) => sum + count, 0);
    const cameras = counts.filter(([name]) => name.startsWith("image:")).reduce((sum, [, count]) => sum + count, 0);
    const other = counts
        .filter(([name]) => name !== "state" && !name.startsWith("image:"))
        .reduce((sum, [, count]) => sum + count, 0);
    return (
        [state && `机械臂 ${state}`, cameras && `相机 ${cameras}`, other && `其他 ${other}`]
            .filter(Boolean)
            .join(" · ") || "0"
    );
}

function lastRoundSummary(value: unknown): string {
    if (!value || typeof value !== "object" || Array.isArray(value)) return "—";
    const result = value as Record<string, unknown>;
    const outcome = result.cancelled
        ? "已取消"
        : result.data_loss || (Array.isArray(result.errors) && result.errors.length)
          ? "异常结束"
          : "已保存";
    const start = result.started_ns;
    const stop = result.stopped_ns;
    const duration =
        typeof start === "number" && typeof stop === "number" && stop >= start
            ? ` · ${((stop - start) / 1e9).toFixed(1)} 秒`
            : "";
    return `${outcome}${duration}${result.data_loss ? " · 有数据丢失" : ""}`;
}

function rate(value: number | null | undefined): string {
    return typeof value === "number" && Number.isFinite(value) ? `${value.toFixed(1)} Hz` : "—";
}

function RateRow({
    label,
    target,
    measured,
    age,
}: {
    label: string;
    target: number | null | undefined;
    measured: number | null | undefined;
    age?: number | null;
}) {
    return (
        <div className="rate-row">
            <span title={label}>{label}</span>
            <strong>{rate(target)}</strong>
            <strong>{rate(measured)}</strong>
            <small>{age == null ? "—" : `${age.toFixed(2)}s`}</small>
        </div>
    );
}

function RatesMenu({ adapter }: { adapter: CaptureSnapshot["adapter"] | null }) {
    const [open, setOpen] = useState(false);
    const wrapper = useRef<HTMLDivElement>(null);
    useEffect(() => {
        if (!open) return;
        const closeOutside = (event: PointerEvent) => {
            if (!wrapper.current?.contains(event.target as Node)) setOpen(false);
        };
        const closeEscape = (event: KeyboardEvent) => {
            if (event.key === "Escape") setOpen(false);
        };
        document.addEventListener("pointerdown", closeOutside);
        document.addEventListener("keydown", closeEscape);
        return () => {
            document.removeEventListener("pointerdown", closeOutside);
            document.removeEventListener("keydown", closeEscape);
        };
    }, [open]);
    const streams = adapter?.streams;
    const cameras = Object.entries(streams?.cameras ?? {});
    return (
        <div className="rates-menu" ref={wrapper}>
            <button
                className="button subtle"
                type="button"
                aria-expanded={open}
                aria-controls="rates-panel"
                onClick={() => setOpen(!open)}
            >
                运行频率
            </button>
            {open && (
                <div className="rates-popover" id="rates-panel" role="region" aria-label="实时运行频率">
                    <div className="rates-title">
                        <strong>运行频率</strong>
                        <small>状态每 2 秒更新</small>
                    </div>
                    <div className="rate-row rate-head">
                        <span>数据源</span>
                        <span>目标</span>
                        <span>实测</span>
                        <span>样本年龄</span>
                    </div>
                    <div className="rates-group">机械臂</div>
                    <RateRow label="控制循环" target={adapter?.control_hz} measured={adapter?.measured_hz} />
                    <RateRow
                        label="从臂状态"
                        target={streams?.state_hz}
                        measured={streams?.measured_state_hz}
                        age={streams?.state_last_sample_age_s}
                    />
                    <RateRow label="主臂读取" target={streams?.leader_read_hz} measured={null} />
                    <div className="rates-group">在线观测</div>
                    <RateRow
                        label="观测聚合"
                        target={streams?.observation_hz}
                        measured={streams?.measured_observation_hz}
                        age={streams?.observation_last_sample_age_s}
                    />
                    <div className="rates-group">相机</div>
                    {cameras.length ? (
                        cameras.map(([name, camera]) => (
                            <div key={name}>
                                <RateRow
                                    label={name}
                                    target={camera.read_hz}
                                    measured={camera.measured_hz}
                                    age={camera.last_sample_age_s}
                                />
                                {camera.error && (
                                    <div className="rate-error" title={camera.error}>
                                        {camera.error}
                                    </div>
                                )}
                            </div>
                        ))
                    ) : (
                        <p className="rates-empty">暂无逐相机频率</p>
                    )}
                    <p className="rates-note">相机目标为应用读取频率；主臂仅上报目标值。</p>
                </div>
            )}
        </div>
    );
}

function Badge({ tone, children }: { tone: "good" | "warn" | "bad" | "neutral"; children: React.ReactNode }) {
    return (
        <span className={`badge ${tone}`}>
            <span className="badge-dot" />
            {children}
        </span>
    );
}

function MetaField({
    label,
    choices,
    value,
    onChange,
    disabled,
    required = false,
    id,
}: {
    label: string;
    choices: string[];
    value: string;
    onChange: (value: string) => void;
    disabled: boolean;
    required?: boolean;
    id?: string;
}) {
    const [manual, setManual] = useState(false);
    const custom = manual || Boolean(value && !choices.includes(value));
    return (
        <div className="field">
            <label htmlFor={id ?? `meta-${label}`}>
                {label} {required && <em>必填</em>}
            </label>
            {choices.length > 0 && (
                <select
                    id={id ?? `meta-${label}`}
                    value={custom ? "__manual__" : value}
                    disabled={disabled}
                    onChange={(event) => {
                        const next = event.target.value;
                        setManual(next === "__manual__");
                        onChange(next === "__manual__" ? "" : next);
                    }}
                >
                    <option value="">选择{label}</option>
                    {choices.map((choice) => (
                        <option key={choice} value={choice}>
                            {choice}
                        </option>
                    ))}
                    <option value="__manual__">手动填写…</option>
                </select>
            )}
            {(choices.length === 0 || custom) && (
                <input
                    id={choices.length === 0 ? (id ?? `meta-${label}`) : undefined}
                    aria-label={choices.length > 0 ? `手动填写${label}` : undefined}
                    value={value}
                    onChange={(event) => onChange(event.target.value)}
                    placeholder={choices.length > 0 ? `输入其他${label}` : `输入${label}`}
                    disabled={disabled}
                />
            )}
            {choices.length === 0 && <small>配置文件中暂无选项，可直接输入</small>}
        </div>
    );
}

type MetaSelection = { operators: string[]; taskName: string; extra: Record<string, string> };

function OptionEditor({
    category,
    choices,
    leaseId,
    onUpdated,
}: {
    category: "operator" | "task_name";
    choices: string[];
    leaseId: string;
    onUpdated: (meta: Record<string, string[]>, oldValue?: string, newValue?: string) => void;
}) {
    const [draft, setDraft] = useState("");
    const [edits, setEdits] = useState<Record<string, string>>({});
    const [busy, setBusy] = useState(false);
    const [error, setError] = useState("");
    const label = category === "operator" ? "采集人" : "采集任务";

    async function write(path: string, init: RequestInit, oldValue?: string, newValue?: string) {
        setBusy(true);
        setError("");
        try {
            const result = await api<{ meta: Record<string, string[]> }>(path, init, leaseId);
            onUpdated(result.meta, oldValue, newValue);
            if (!oldValue) setDraft("");
        } catch (cause) {
            setError(cause instanceof Error ? cause.message : String(cause));
        } finally {
            setBusy(false);
        }
    }

    return (
        <details className="option-editor">
            <summary>管理{label}选项</summary>
            <p className="modal-hint">选项保存在 Edge 的 capture.yml；增改删需要控制权。</p>
            <div className="modal-list">
                {choices.map((choice) => (
                    <div className="modal-row" key={choice}>
                        <input
                            aria-label={`修改${choice}`}
                            value={edits[choice] ?? choice}
                            disabled={busy || !leaseId}
                            onChange={(event) => setEdits((current) => ({ ...current, [choice]: event.target.value }))}
                        />
                        <button
                            type="button"
                            className="button subtle"
                            disabled={
                                busy || !leaseId || !(edits[choice] ?? "").trim() || edits[choice]?.trim() === choice
                            }
                            onClick={() =>
                                void write(
                                    "/v1/captures/meta",
                                    {
                                        method: "PATCH",
                                        body: JSON.stringify({ key: category, old: choice, new: edits[choice].trim() }),
                                    },
                                    choice,
                                    edits[choice].trim()
                                )
                            }
                        >
                            保存
                        </button>
                        <button
                            type="button"
                            className="button subtle danger-text"
                            disabled={busy || !leaseId}
                            onClick={() => {
                                if (window.confirm(`删除“${choice}”？`))
                                    void write(
                                        `/v1/captures/meta?${new URLSearchParams({ key: category, value: choice })}`,
                                        { method: "DELETE" },
                                        choice,
                                        ""
                                    );
                            }}
                        >
                            删除
                        </button>
                    </div>
                ))}
                {choices.length === 0 && <p className="empty-value">暂无选项</p>}
            </div>
            <div className="modal-row modal-add">
                <input
                    aria-label={`新增${label}`}
                    placeholder={`新增${label}`}
                    value={draft}
                    disabled={busy || !leaseId}
                    onChange={(event) => setDraft(event.target.value)}
                />
                <button
                    type="button"
                    className="button secondary"
                    disabled={busy || !leaseId || !draft.trim()}
                    onClick={() =>
                        void write("/v1/captures/meta", {
                            method: "POST",
                            body: JSON.stringify({ key: category, value: draft.trim() }),
                        })
                    }
                >
                    新增
                </button>
            </div>
            {error && (
                <p className="inline-error" role="alert">
                    {error}
                </p>
            )}
        </details>
    );
}

function CaptureMetaDialog({
    initial,
    options,
    leaseId,
    canEditOptions,
    canSync,
    onOptionsUpdated,
    onClose,
    onConfirm,
}: {
    initial: MetaSelection;
    options: Record<string, string[]>;
    leaseId: string;
    canEditOptions: boolean;
    canSync: boolean;
    onOptionsUpdated: (meta: Record<string, string[]>) => void;
    onClose: () => void;
    onConfirm: (selection: MetaSelection) => Promise<boolean>;
}) {
    const [operators, setOperators] = useState(initial.operators);
    const [taskName, setTaskName] = useState(initial.taskName);
    const [extra, setExtra] = useState(initial.extra);
    const [busy, setBusy] = useState(false);
    const [error, setError] = useState("");
    const extraKeys = Object.keys(options).filter((key) => key !== "operator" && key !== "task_name");

    function updateOptions(
        category: "operator" | "task_name",
        next: Record<string, string[]>,
        oldValue?: string,
        newValue?: string
    ) {
        onOptionsUpdated(next);
        if (oldValue && category === "operator")
            setOperators((current) => current.map((value) => (value === oldValue ? (newValue ?? "") : value)));
        if (oldValue && category === "task_name" && taskName === oldValue) setTaskName(newValue ?? "");
    }

    async function confirm() {
        const selection = {
            operators: operators.map((value) => value.trim()).filter(Boolean),
            taskName: taskName.trim(),
            extra,
        };
        if (!selection.operators.length || !selection.taskName) {
            setError("请填写至少一位采集人和采集任务");
            return;
        }
        setBusy(true);
        setError("");
        try {
            if (await onConfirm(selection)) onClose();
        } finally {
            setBusy(false);
        }
    }

    return (
        <div
            className="modal-backdrop"
            onMouseDown={(event) => {
                if (event.target === event.currentTarget && !busy) onClose();
            }}
        >
            <div className="modal capture-meta-modal" role="dialog" aria-modal="true" aria-label="编辑采集信息">
                <div className="modal-heading">
                    <div>
                        <span className="eyebrow">CAPTURE META</span>
                        <h2>编辑采集信息</h2>
                    </div>
                    <button type="button" className="icon-button" aria-label="关闭" disabled={busy} onClick={onClose}>
                        ×
                    </button>
                </div>
                <p className="modal-hint">
                    选择采集人和任务；{canSync ? "确认后自动同步到机器人" : "确认后进入采集会话时自动同步"}。
                </p>
                <div className="dialog-section">
                    <strong>
                        采集人 <em>必填 · 最多 4 人</em>
                    </strong>
                    {operators.map((value, index) => (
                        <div className="dialog-field-row" key={index}>
                            <MetaField
                                id={`dialog-operator-${index}`}
                                label={`采集人 ${index + 1}`}
                                choices={options.operator ?? []}
                                value={value}
                                disabled={busy}
                                onChange={(next) =>
                                    setOperators((current) => current.map((item, i) => (i === index ? next : item)))
                                }
                            />
                            {index === operators.length - 1 && operators.length < 4 ? (
                                <button
                                    type="button"
                                    className="icon-button dialog-row-action"
                                    aria-label="添加采集人"
                                    disabled={busy}
                                    onClick={() => setOperators((current) => [...current, ""])}
                                >
                                    ＋
                                </button>
                            ) : (
                                <span />
                            )}
                            {index > 0 ? (
                                <button
                                    type="button"
                                    className="icon-button dialog-row-action"
                                    aria-label={`移除采集人 ${index + 1}`}
                                    disabled={busy}
                                    onClick={() => setOperators((current) => current.filter((_, i) => i !== index))}
                                >
                                    ×
                                </button>
                            ) : (
                                <span />
                            )}
                        </div>
                    ))}
                </div>
                <div className="dialog-section">
                    <strong>
                        采集任务 <em>必填</em>
                    </strong>
                    <div className="dialog-field-row">
                        <MetaField
                            id="dialog-task"
                            label="任务"
                            choices={options.task_name ?? []}
                            value={taskName}
                            disabled={busy}
                            onChange={setTaskName}
                        />
                        <span />
                        <span />
                    </div>
                </div>
                {extraKeys.length > 0 && (
                    <details className="extra-fields">
                        <summary>
                            更多采集信息 <span>选填 · {extraKeys.length} 项</span>
                        </summary>
                        <div className="form-grid">
                            {extraKeys.map((key) => (
                                <MetaField
                                    key={key}
                                    label={key}
                                    choices={options[key]}
                                    value={extra[key] ?? ""}
                                    disabled={busy}
                                    onChange={(value) => setExtra((current) => ({ ...current, [key]: value }))}
                                />
                            ))}
                        </div>
                    </details>
                )}
                <div className="dialog-options">
                    <OptionEditor
                        category="operator"
                        choices={options.operator ?? []}
                        leaseId={canEditOptions ? leaseId : ""}
                        onUpdated={(next, oldValue, newValue) => updateOptions("operator", next, oldValue, newValue)}
                    />
                    <OptionEditor
                        category="task_name"
                        choices={options.task_name ?? []}
                        leaseId={canEditOptions ? leaseId : ""}
                        onUpdated={(next, oldValue, newValue) => updateOptions("task_name", next, oldValue, newValue)}
                    />
                </div>
                {error && (
                    <p className="inline-error" role="alert">
                        {error}
                    </p>
                )}
                <div className="modal-footer">
                    <button type="button" className="button subtle" disabled={busy} onClick={onClose}>
                        取消
                    </button>
                    <button type="button" className="button primary" disabled={busy} onClick={() => void confirm()}>
                        {busy ? "同步中…" : "确认"}
                    </button>
                </div>
            </div>
        </div>
    );
}

function ObservationRow({
    label,
    values,
    arms,
    pose = false,
}: {
    label: string;
    values: number[] | null | undefined;
    arms: string[];
    pose?: boolean;
}) {
    const split = values?.length && arms.length > 1 && values.length % arms.length === 0;
    const segments = !values?.length
        ? []
        : split
          ? arms.map((_, index) =>
                values.slice((index * values.length) / arms.length, ((index + 1) * values.length) / arms.length)
            )
          : [values];
    const format = (part: number[]) =>
        pose && part.length === 6
            ? `pos=[${part.slice(0, 3).map(formatDecimal).join(", ")}]  rpy=[${part
                  .slice(3)
                  .map(formatDecimal)
                  .join(", ")}]`
            : part.map(formatDecimal).join(", ");
    return (
        <div className="observation-row">
            <span className="observation-label">{label}</span>
            <div className="observation-segments">
                {segments.length === 0 ? (
                    <span className="empty-value">暂无数据</span>
                ) : (
                    segments.map((part, index) => (
                        <div className="observation-segment" key={`${label}-${index}`}>
                            {split && <span className="arm-tag">{arms[index]}</span>}
                            <code>{format(part)}</code>
                        </div>
                    ))
                )}
            </div>
        </div>
    );
}

function Camera({ leaseId, names, enabled }: { leaseId: string; names: string[]; enabled: boolean }) {
    const cameraKey = names.join("\u0000");
    const peer = useRef<RTCPeerConnection | null>(null);
    const videos = useRef<(HTMLVideoElement | null)[]>([]);
    const [streams, setStreams] = useState<(MediaStream | null)[]>([]);
    const [state, setState] = useState<"idle" | "connecting" | "live" | "error">("idle");
    const [error, setError] = useState("");
    const [autoConnect, setAutoConnect] = useState(true);

    const disconnect = useCallback(() => {
        peer.current?.close();
        peer.current = null;
        setStreams([]);
        setState("idle");
        setError("");
    }, []);

    useEffect(
        () => () => {
            peer.current?.close();
            peer.current = null;
        },
        []
    );
    useEffect(() => {
        if (!enabled) disconnect();
    }, [enabled, disconnect]);
    useEffect(() => disconnect(), [cameraKey, leaseId, disconnect]);
    useEffect(() => {
        if (enabled && autoConnect && state === "idle" && names.length) void connect();
    }, [enabled, autoConnect, state, cameraKey, leaseId]);
    useEffect(() => {
        streams.forEach((stream, index) => {
            if (videos.current[index]) videos.current[index]!.srcObject = stream;
        });
    }, [streams]);

    async function connect() {
        const pc = new RTCPeerConnection();
        peer.current = pc;
        setState("connecting");
        setError("");
        names.forEach(() => pc.addTransceiver("video", { direction: "recvonly" }));
        let trackIndex = 0;
        pc.ontrack = (event) => {
            if (peer.current !== pc) return;
            const index = trackIndex++;
            setStreams((current) => {
                const next = [...current];
                next[index] = event.streams[0] ?? new MediaStream([event.track]);
                return next;
            });
            setState("live");
        };
        pc.onconnectionstatechange = () => {
            if (peer.current === pc && pc.connectionState === "failed") {
                pc.close();
                peer.current = null;
                setStreams([]);
                setError("视频连接中断，请重试");
                setState("error");
            }
        };
        try {
            await pc.setLocalDescription(await pc.createOffer());
            await new Promise<void>((resolve, reject) => {
                if (pc.iceGatheringState === "complete") return resolve();
                const timeout = window.setTimeout(() => {
                    pc.removeEventListener("icegatheringstatechange", gathered);
                    reject(new Error("视频协商超时"));
                }, 10000);
                const gathered = () => {
                    if (pc.iceGatheringState !== "complete") return;
                    window.clearTimeout(timeout);
                    pc.removeEventListener("icegatheringstatechange", gathered);
                    resolve();
                };
                pc.addEventListener("icegatheringstatechange", gathered);
            });
            if (peer.current !== pc) return;
            const answer = await api<RTCSessionDescriptionInit>(
                "/v1/webrtc/offer",
                { method: "POST", body: JSON.stringify({ sdp: pc.localDescription?.sdp, type: "offer" }) },
                leaseId
            );
            if (peer.current !== pc) return;
            await pc.setRemoteDescription(answer);
        } catch (cause) {
            pc.close();
            if (peer.current !== pc) return;
            peer.current = null;
            setError(cause instanceof Error ? cause.message : String(cause));
            setState("error");
        }
    }

    return (
        <div className="camera-rail">
            <div className="camera-controls">
                <Badge tone={state === "live" ? "good" : state === "error" ? "bad" : "neutral"}>
                    {state === "live" ? "直播中" : state === "connecting" ? "连接中" : "未连接"}
                </Badge>
                <button
                    type="button"
                    className="text-button"
                    disabled={!enabled}
                    onClick={() => {
                        if (state === "live" || state === "connecting") {
                            setAutoConnect(false);
                            disconnect();
                        } else {
                            setAutoConnect(true);
                            setState("idle");
                        }
                    }}
                >
                    {state === "live" || state === "connecting"
                        ? "断开视频"
                        : state === "error"
                          ? "重试视频"
                          : "开启视频"}
                </button>
            </div>
            {(names.length ? names : ["暂无相机"]).map((name, index) => (
                <figure className="camera-item" key={name}>
                    <div className="camera-box">
                        <video
                            ref={(element) => {
                                videos.current[index] = element;
                            }}
                            autoPlay
                            playsInline
                            muted
                        />
                        {!streams[index] && (
                            <div className="camera-placeholder">
                                <span className="camera-icon">▣</span>
                                <small>{state === "connecting" ? "正在连接视频流…" : "暂无画面"}</small>
                            </div>
                        )}
                    </div>
                    <figcaption>{name}</figcaption>
                </figure>
            ))}
            {error && <p className="inline-error">{error}</p>}
        </div>
    );
}

export default function App() {
    const [address, setAddress] = useState(getEdgeUrl);
    const [edgeDialogOpen, setEdgeDialogOpen] = useState(false);
    const [currentAddress, setCurrentAddress] = useState(getEdgeUrl);
    const [page, setPage] = useState<"capture" | "manual">("capture");
    const [manifest, setManifest] = useState<Manifest | null>(null);
    const { values: componentObservations, error: componentObservationError } = useAssemblyObservations(manifest);
    const [health, setHealth] = useState<Health | null>(null);
    const [status, setStatus] = useState<CaptureSnapshot | null>(null);
    const [lease, setLease] = useState<LeaseStatus | null>(null);
    const [precheck, setPrecheck] = useState<Precheck | null>(null);
    const [preview, setPreview] = useState<Preview | null>(null);
    const [options, setOptions] = useState<Record<string, string[]>>({});
    const [operators, setOperators] = useState(() => [localStorage.getItem(savedOperatorKey) ?? ""]);
    const [taskName, setTaskName] = useState("");
    const [editorOpen, setEditorOpen] = useState(false);
    const [extra, setExtra] = useState<Record<string, string>>({});
    const [localLease, setLocalLease] = useState(
        () =>
            localStorage.getItem(leaseStorageKey()) ??
            sessionStorage.getItem(`assembly-console:lease:${getEdgeUrl()}`) ??
            ""
    );
    const [busy, setBusy] = useState("");
    const [transition, setTransition] = useState<"start" | "end" | "cancel" | null>(null);
    const [message, setMessage] = useState("");
    const [error, setError] = useState("");
    const [online, setOnline] = useState(false);
    const [now, setNow] = useState(Date.now());
    const renewal = useRef(false);
    const polling = useRef(false);
    const offlineNotified = useRef(false);
    const pendingMeta = useRef<MetaSelection | null>(null);
    const syncingMeta = useRef(false);

    const refresh = useCallback(async () => {
        if (!currentAddress || polling.current || document.hidden) return;
        polling.current = true;
        try {
            const [h, s, l, p] = await Promise.all([
                api<Health>("/v1/health"),
                api<CaptureSnapshot>("/v1/captures"),
                api<LeaseStatus>("/v1/leases"),
                api<Precheck>("/v1/captures/precheck"),
            ]);
            setHealth(h);
            setStatus(s);
            setLease(l);
            setPrecheck(p);
            setOnline(true);
            let hasManifest = false;
            try {
                const discovered = await api<Manifest>("/v1/components");
                hasManifest = true;
                setManifest((current) =>
                    JSON.stringify(current) === JSON.stringify(discovered) ? current : discovered
                );
                setPreview(null);
                if (discovered.capture === false) setPage("manual");
            } catch {
                setManifest(null);
            }
            if (offlineNotified.current) {
                offlineNotified.current = false;
                setError("");
                setMessage("Edge 已恢复连接");
            }
            if (localLease && l.lease_id !== localLease) {
                setLocalLease("");
                if (localStorage.getItem(leaseStorageKey()) === localLease) localStorage.removeItem(leaseStorageKey());
                setPreview(null);
            }
            if (!hasManifest && localLease && l.lease_id === localLease && l.state === "active") {
                try {
                    setPreview(await api<Preview>("/v1/preview", {}, localLease));
                } catch {
                    setPreview(null);
                }
            }
        } catch (cause) {
            setOnline(false);
            if (!offlineNotified.current) {
                offlineNotified.current = true;
                setMessage("");
                setError(`Edge 连接失败：${cause instanceof Error ? cause.message : String(cause)}`);
            }
        } finally {
            polling.current = false;
        }
    }, [localLease, currentAddress]);

    useEffect(() => {
        void refresh();
        const timer = window.setInterval(() => {
            void refresh();
        }, 2000);
        const onVisible = () => {
            if (!document.hidden) {
                setNow(Date.now());
                void refresh();
            }
        };
        document.addEventListener("visibilitychange", onVisible);
        return () => {
            window.clearInterval(timer);
            document.removeEventListener("visibilitychange", onVisible);
        };
    }, [refresh]);

    const loadOptions = useCallback(async () => {
        if (!getEdgeUrl()) return;
        try {
            const data = await api<{ meta: Record<string, string[]> }>("/v1/captures/meta");
            setOptions(data.meta);
        } catch (cause) {
            setError(`读取采集选项失败：${cause instanceof Error ? cause.message : String(cause)}`);
        }
    }, [currentAddress]);

    useEffect(() => {
        void loadOptions();
    }, [loadOptions]);

    useEffect(() => {
        const timer = window.setInterval(() => setNow(Date.now()), 1000);
        return () => window.clearInterval(timer);
    }, []);

    useEffect(() => {
        if (!message && !error) return;
        const timer = window.setTimeout(() => {
            setMessage("");
            setError("");
        }, 5000);
        return () => window.clearTimeout(timer);
    }, [message, error]);

    const ownsLease = Boolean(
        online &&
        localLease &&
        lease?.lease_id === localLease &&
        lease.state === "active" &&
        lease.expires_at &&
        new Date(lease.expires_at).getTime() > now
    );
    const cameraNames = manifest ? assemblyCameraNames(manifest) : (preview?.observation.images ?? []);
    const inCapture = status?.session_type === "capture" && status.node_state === "active" && status.state === "ready";
    const recording = Boolean(status?.capture_status?.running);
    const meta = status?.capture_status?.meta ?? {};
    const operator = joinOperators(operators);
    const metaMatches = Boolean(
        operator &&
        taskName.trim() &&
        meta.operator === operator &&
        meta.task_name === taskName.trim() &&
        Object.entries(extra).every(([key, value]) => !value.trim() || meta[key] === value.trim())
    );
    const canRecord =
        ownsLease &&
        inCapture &&
        precheck?.ok &&
        status?.capture_status &&
        !transition &&
        !pendingMeta.current &&
        metaMatches;
    const otherSession = Boolean(status?.session_type && status.session_type !== "capture");

    useEffect(() => {
        if (!inCapture) {
            if (taskName && operators.some((name) => name.trim())) {
                pendingMeta.current = { operators, taskName, extra };
            }
        }
    }, [inCapture]);
    useEffect(() => {
        if (transition && status && recording === (transition === "start")) setTransition(null);
    }, [recording, status, transition]);

    useEffect(() => {
        const heldHere =
            online &&
            localLease &&
            lease?.lease_id === localLease &&
            (lease.state === "active" || lease.state === "expired");
        if (!heldHere || !lease.expires_at || renewal.current) return;
        if (new Date(lease.expires_at).getTime() - now > (lease.renew_interval || 60) * 1000) return;
        renewal.current = true;
        void api<{ lease_version: number; expires_at: string }>(`/v1/leases/${encodeURIComponent(localLease)}:renew`, {
            method: "POST",
            body: JSON.stringify({
                lease_version: (lease.lease_version ?? 0) + 1,
                expires_at: new Date(Date.now() + (lease.default_ttl || 120) * 1000).toISOString(),
            }),
        })
            .then((result) => {
                setLease((current) =>
                    current?.lease_id === localLease
                        ? { ...current, lease_version: result.lease_version, expires_at: result.expires_at }
                        : current
                );
                void refresh();
            })
            .catch((cause) => setError(`租约续期失败：${cause instanceof Error ? cause.message : String(cause)}`))
            .finally(() => {
                renewal.current = false;
            });
    }, [lease, localLease, now, online, refresh]);

    async function act(label: string, action: () => Promise<unknown>, success: string): Promise<boolean> {
        setBusy(label);
        setError("");
        setMessage("");
        try {
            await action();
            setMessage(success);
            await refresh();
            return true;
        } catch (cause) {
            setError(`${label}失败：${cause instanceof Error ? cause.message : String(cause)}`);
            return false;
        } finally {
            setBusy("");
        }
    }

    function verifyCommand(result: { status: string; error: string | null }) {
        if (result.status !== "ok") throw new Error(result.error || `命令状态：${result.status}`);
    }

    function acquire() {
        const subject = page === "manual" ? operators[0].trim() || "local-operator" : operators[0].trim();
        if (!subject || !health) return;
        const id = `${page}-${newId()}`;
        const takingOver = lease?.state === "active" && !ownsLease;
        void act(
            takingOver ? "抢占控制权" : "获取控制权",
            async () => {
                const current = await api<LeaseStatus>("/v1/leases");
                if (!current.leasable && current.lease_id) {
                    await api(`/v1/leases/${encodeURIComponent(current.lease_id)}:revoke`, { method: "POST" });
                }
                await api("/v1/leases", {
                    method: "POST",
                    body: JSON.stringify({
                        lease_id: id,
                        edge_id: health.identity["X-Edge-Id"],
                        holder_subject_id: subject,
                        purpose: page === "capture" ? "capture" : "maintenance",
                        state: "active",
                        lease_version: 1,
                        ttl: current.default_ttl ?? 120,
                        expires_at: new Date(Date.now() + (current.default_ttl ?? 120) * 1000).toISOString(),
                    }),
                });
                setLocalLease(id);
                localStorage.setItem(leaseStorageKey(), id);
                localStorage.setItem(savedOperatorKey, subject);
            },
            takingOver ? "已抢占控制权，租约将自动续期" : "已获取控制权，租约将自动续期"
        );
    }

    function release() {
        if (!ownsLease) return;
        void act(
            "释放控制权",
            async () => {
                await api(`/v1/leases/${encodeURIComponent(localLease)}:revoke`, { method: "POST" });
                setLocalLease("");
                if (localStorage.getItem(leaseStorageKey()) === localLease) localStorage.removeItem(leaseStorageKey());
                setPreview(null);
            },
            "控制权已释放"
        );
    }

    function enter() {
        void act("进入采集", () => api("/v1/captures", { method: "POST" }, localLease), "已进入采集会话");
    }
    function exit() {
        void act(
            "退出采集",
            () => api(`/v1/captures?lease_id=${encodeURIComponent(localLease)}`, { method: "DELETE" }),
            "已退出采集会话"
        );
    }
    async function sync(selection: MetaSelection): Promise<boolean> {
        const names = [...new Set(selection.operators.map((name) => name.trim()).filter(Boolean))];
        const nextMeta = {
            operator: joinOperators(names),
            task_name: selection.taskName.trim(),
            ...Object.fromEntries(
                Object.entries(selection.extra)
                    .filter(([, value]) => value.trim())
                    .map(([key, value]) => [key, value.trim()])
            ),
        };
        return act(
            "同步信息",
            async () => {
                let currentOptions = (await api<{ meta: Record<string, string[]> }>("/v1/captures/meta")).meta;
                for (const name of names) {
                    if (currentOptions.operator?.includes(name)) continue;
                    currentOptions = (
                        await api<{ meta: Record<string, string[]> }>(
                            "/v1/captures/meta",
                            { method: "POST", body: JSON.stringify({ key: "operator", value: name }) },
                            localLease
                        )
                    ).meta;
                }
                if (selection.taskName.trim() && !currentOptions.task_name?.includes(selection.taskName.trim())) {
                    currentOptions = (
                        await api<{ meta: Record<string, string[]> }>(
                            "/v1/captures/meta",
                            {
                                method: "POST",
                                body: JSON.stringify({ key: "task_name", value: selection.taskName.trim() }),
                            },
                            localLease
                        )
                    ).meta;
                }
                setOptions(currentOptions);
                await api(
                    "/v1/captures/sync",
                    { method: "POST", body: JSON.stringify({ meta: nextMeta }) },
                    localLease
                );
            },
            "同步命令已发送，等待机器人状态更新"
        );
    }

    async function confirmMeta(selection: MetaSelection): Promise<boolean> {
        setOperators(selection.operators);
        setTaskName(selection.taskName);
        setExtra(selection.extra);
        if (ownsLease && inCapture) {
            pendingMeta.current = null;
            return sync(selection);
        }
        pendingMeta.current = selection;
        setMessage(
            ownsLease
                ? "采集信息已保存，进入采集会话后自动同步"
                : "采集信息已保存，请获取控制权并进入采集；之后自动同步"
        );
        return true;
    }

    useEffect(() => {
        if (!inCapture || !ownsLease || !pendingMeta.current || syncingMeta.current || busy) return;
        const selection = pendingMeta.current;
        pendingMeta.current = null;
        syncingMeta.current = true;
        void sync(selection).finally(() => {
            syncingMeta.current = false;
        });
    }, [inCapture, ownsLease, busy]);
    function episode(verb: "start" | "end" | "cancel") {
        if (verb === "cancel" && !window.confirm("取消本轮会丢弃当前录制的数据，确定继续吗？")) return;
        const label = { start: "开始录制", end: "结束并保存", cancel: "取消本轮" }[verb];
        setTransition(verb);
        void act(
            label,
            async () => verifyCommand(await command(`capture/episode/${verb}`, localLease)),
            verb === "start" ? "录制命令已完成，等待状态刷新" : verb === "end" ? "本轮录制已保存" : "本轮录制已取消"
        ).then((ok) => {
            if (!ok) setTransition(null);
        });
    }

    function robotCommand(label: string, capability: string, params: Record<string, unknown> = {}) {
        void act(label, async () => verifyCommand(await command(capability, localLease, params)), `${label}命令已发送`);
    }

    function resetNode() {
        void act(
            "Edge 节点复位",
            async () => {
                const result = await command("node/reset", localLease);
                if (result.status !== "accepted" && result.status !== "ok") {
                    throw new Error(result.error || `命令状态：${result.status}`);
                }
            },
            "节点复位已受理，等待重新连接机器人"
        );
    }

    function emergencyStop() {
        if (!ownsLease) return;
        void command("robot/estop", localLease)
            .then((result) => {
                if (result.status !== "accepted" && result.status !== "ok") {
                    throw new Error(result.error || `命令状态：${result.status}`);
                }
                setError("");
                setMessage("急停命令已发送");
                void refresh();
            })
            .catch((cause) => {
                setMessage("");
                setError(`急停失败：${cause instanceof Error ? cause.message : String(cause)}`);
            });
    }

    function connect() {
        if (ownsLease) return;
        try {
            setEdgeUrl(address);
            setCurrentAddress(getEdgeUrl());
            setAddress(getEdgeUrl());
            setLocalLease(
                localStorage.getItem(leaseStorageKey()) ??
                    sessionStorage.getItem(`assembly-console:lease:${getEdgeUrl()}`) ??
                    ""
            );
            setManifest(null);
            setStatus(null);
            setHealth(null);
            setLease(null);
            setOnline(false);
            setError("");
            setEdgeDialogOpen(false);
        } catch (cause) {
            setError(`连接失败：${String(cause)}`);
        }
    }

    function execute(component: string, operation: string, target: unknown) {
        void act(
            `${component}.${operation}`,
            async () => verifyCommand(await command("component/execute", localLease, { component, operation, target })),
            "目标已提交；请观察机器人状态确认执行"
        );
    }

    const writer = status?.capture_status?.recording ?? {};
    const free = status?.disk.free;
    const total = status?.disk.total;
    const diskPercent = total && free !== undefined ? Math.min(100, Math.max(0, ((total - free) / total) * 100)) : 0;

    return (
        <div className="app">
            <header className="topbar">
                <div className="brand">
                    <img src="/motphys-logo.svg" alt="Motphys" className="brand-logo" />
                    <span className="brand-divider" />
                    <strong>Motrix Loop</strong>
                    <small>Edge Console</small>
                </div>
                <div className="topbar-right">
                    <button
                        type="button"
                        className="edge-status-button"
                        onClick={() => {
                            setAddress(currentAddress);
                            setEdgeDialogOpen(true);
                        }}
                    >
                        <span className="edge-name">{health?.identity["X-Edge-Name"] ?? "Edge 未连接"}</span>
                        <Badge tone={online ? "good" : "bad"}>{online ? "Edge 在线" : "Edge 离线"}</Badge>
                    </button>
                </div>
            </header>
            <nav className="tabbar" aria-label="产品页面">
                <div className="tabbar-inner">
                    <button
                        type="button"
                        className={`tab ${page === "capture" ? "active" : ""}`}
                        aria-current={page === "capture" ? "page" : undefined}
                        disabled={manifest?.capture === false}
                        onClick={() => setPage("capture")}
                    >
                        采集
                    </button>
                    <button
                        type="button"
                        className={`tab ${page === "manual" ? "active" : ""}`}
                        aria-current={page === "manual" ? "page" : undefined}
                        onClick={() => setPage("manual")}
                    >
                        手动操作
                    </button>
                </div>
            </nav>
            <div className="lease-bar">
                <div className="lease-bar-inner">
                    <div className="lease-summary">
                        <span className="small-label">控制权 · 租约</span>
                        <strong>
                            {ownsLease
                                ? `${lease?.holder_subject_id} · 剩余 ${countdown(lease?.expires_at ?? null, now)}`
                                : lease?.state === "active"
                                  ? `由 ${lease.holder_subject_id} 持有`
                                  : "当前无人控制"}
                        </strong>
                    </div>
                    <div className="lease-actions">
                        <RatesMenu adapter={online ? (status?.adapter ?? null) : null} />
                        {status?.node_state === "error" && (
                            <button
                                className="button secondary"
                                type="button"
                                disabled={!ownsLease || Boolean(busy)}
                                onClick={resetNode}
                                title={!ownsLease ? "须先获取控制权" : "恢复 Edge 节点并重新探测机器人"}
                            >
                                节点复位
                            </button>
                        )}
                        {ownsLease ? (
                            <button
                                className="button subtle"
                                type="button"
                                disabled={Boolean(busy) || inCapture}
                                onClick={release}
                                title={inCapture ? "请先退出采集会话" : ""}
                            >
                                释放控制权
                            </button>
                        ) : (
                            <button
                                className="button secondary"
                                type="button"
                                disabled={Boolean(busy) || !online || (page === "capture" && !operators[0].trim())}
                                onClick={acquire}
                                title={
                                    page === "capture" && !operators[0].trim()
                                        ? "请先在采集信息弹窗中选择首位采集人"
                                        : ""
                                }
                            >
                                {lease?.state === "active" ? "抢占控制权" : "获取控制权"}
                            </button>
                        )}
                        {page === "capture" &&
                            (inCapture ? (
                                <button
                                    className="button subtle"
                                    type="button"
                                    disabled={Boolean(busy) || recording || !ownsLease || !status?.capture_status}
                                    onClick={exit}
                                >
                                    退出采集
                                </button>
                            ) : (
                                <button
                                    className="button secondary"
                                    type="button"
                                    disabled={
                                        Boolean(busy) || !ownsLease || status?.node_state !== "ready" || otherSession
                                    }
                                    onClick={enter}
                                    title={status?.node_state !== "ready" ? "等待机器人就绪" : ""}
                                >
                                    进入采集
                                </button>
                            ))}
                    </div>
                </div>
            </div>
            <main className="shell">
                <div className="workspace">
                    <div className="main-column">
                        {page === "manual" ? (
                            <ManualPage
                                manifest={manifest}
                                enabled={ownsLease && !Boolean(busy)}
                                execute={execute}
                                observations={componentObservations}
                            />
                        ) : (
                            <section className="panel workflow">
                                <details className="prepare-details" open>
                                    <summary className="section-heading">
                                        <div>
                                            <span className="eyebrow">01 / PREPARE</span>
                                            <h2>准备采集</h2>
                                        </div>
                                        <span className="collapse-hint" aria-hidden="true">
                                            ▾
                                        </span>
                                    </summary>
                                    <div className="meta-summary">
                                        <div className="meta-summary-heading">
                                            <strong>采集信息</strong>
                                            <button
                                                type="button"
                                                className="icon-button"
                                                disabled={Boolean(busy) || recording}
                                                onClick={() => setEditorOpen(true)}
                                            >
                                                ✎ 编辑
                                            </button>
                                        </div>
                                        <div className="details">
                                            <Detail label="采集人" value={meta.operator} />
                                            <Detail label="采集任务" value={meta.task_name} />
                                            {Object.keys(options)
                                                .filter((key) => key !== "operator" && key !== "task_name" && meta[key])
                                                .map((key) => (
                                                    <Detail key={key} label={key} value={meta[key]} />
                                                ))}
                                        </div>
                                        <p className="meta-state">
                                            {pendingMeta.current
                                                ? "新选择待同步；上方为机器人当前信息"
                                                : meta.operator && meta.task_name
                                                  ? "机器人当前已同步的信息"
                                                  : "尚未同步，请先编辑采集信息"}
                                        </p>
                                    </div>
                                </details>
                                <div className={`record-panel ${recording ? "recording" : ""}`}>
                                    <div className="section-heading">
                                        <div>
                                            <span className="eyebrow">02 / RECORD</span>
                                            <h2>录制控制</h2>
                                        </div>
                                        <Badge tone={recording ? "bad" : inCapture ? "good" : "neutral"}>
                                            {recording ? "● 正在录制" : inCapture ? "等待开始" : "未进入会话"}
                                        </Badge>
                                    </div>
                                    <div className="record-actions">
                                        {!recording ? (
                                            <button
                                                type="button"
                                                className="button primary record-button"
                                                disabled={Boolean(busy) || recording || !canRecord}
                                                onClick={() => episode("start")}
                                                title={
                                                    !canRecord ? "需要有效控制权、采集会话、机器人就绪与已同步信息" : ""
                                                }
                                            >
                                                <span className="record-glyph" />
                                                开始录制
                                            </button>
                                        ) : (
                                            <>
                                                <button
                                                    type="button"
                                                    className="button secondary"
                                                    disabled={
                                                        Boolean(busy) ||
                                                        Boolean(transition) ||
                                                        !recording ||
                                                        !ownsLease ||
                                                        !inCapture
                                                    }
                                                    onClick={() => episode("end")}
                                                >
                                                    结束并保存
                                                </button>
                                                <button
                                                    type="button"
                                                    className="button subtle danger-text"
                                                    disabled={
                                                        Boolean(busy) ||
                                                        Boolean(transition) ||
                                                        !recording ||
                                                        !ownsLease ||
                                                        !inCapture
                                                    }
                                                    onClick={() => episode("cancel")}
                                                >
                                                    取消本轮
                                                </button>
                                            </>
                                        )}
                                    </div>
                                    <div className="robot-controls">
                                        <div className="robot-control-heading">
                                            <strong>机器人控制</strong>
                                            <span>{status?.adapter.name ?? "未连接机器人"}</span>
                                        </div>
                                        <div className="robot-control-actions">
                                            <label
                                                className="teleop-control"
                                                title={!ownsLease ? "须先获取控制权" : "遥操作开关"}
                                            >
                                                <span>遥操作</span>
                                                <input
                                                    type="checkbox"
                                                    role="switch"
                                                    checked={Boolean(status?.adapter.teleop)}
                                                    disabled={!ownsLease || Boolean(busy) || !status?.adapter.running}
                                                    onChange={(event) =>
                                                        robotCommand(
                                                            event.target.checked ? "开启遥操作" : "关闭遥操作",
                                                            "robot/teleop",
                                                            { enabled: event.target.checked }
                                                        )
                                                    }
                                                />
                                                <span className="switch-track" aria-hidden="true" />
                                            </label>
                                            <button
                                                type="button"
                                                className="button subtle"
                                                disabled={
                                                    !ownsLease || Boolean(busy) || !status?.adapter.running || recording
                                                }
                                                onClick={() => robotCommand("机器人复位", "robot/reset")}
                                            >
                                                机器人复位
                                            </button>
                                            <button
                                                type="button"
                                                className="button danger"
                                                disabled={!ownsLease}
                                                onClick={emergencyStop}
                                            >
                                                ■ 急停
                                            </button>
                                        </div>
                                    </div>
                                </div>
                                <section className="status-panel">
                                    <div className="section-heading">
                                        <div>
                                            <span className="eyebrow">STATUS</span>
                                            <h2>采集状态</h2>
                                        </div>
                                        <Badge tone={status?.node_state === "ready" || inCapture ? "good" : "warn"}>
                                            {status?.node_state ?? "未知状态"}
                                        </Badge>
                                    </div>
                                    <div className="details status-list">
                                        <Detail label="机器人" value={status?.adapter.name ?? "未连接"} />
                                        <Detail
                                            label="会话"
                                            value={inCapture ? "采集中" : (status?.session_type ?? "无")}
                                        />
                                        <Detail
                                            label="运行状态"
                                            value={
                                                status?.adapter.running == null
                                                    ? null
                                                    : status?.adapter.running
                                                      ? "运行中"
                                                      : "已停止"
                                            }
                                        />
                                        <Detail
                                            label="频率 · 控制 / 实测"
                                            value={`${nice(status?.adapter.control_hz)} / ${nice(
                                                status?.adapter.measured_hz
                                            )} Hz`}
                                        />
                                        <Detail
                                            label="遥操作"
                                            value={
                                                status?.adapter.teleop ? (status.adapter.teleop_mode ?? "开启") : "关闭"
                                            }
                                        />
                                    </div>
                                    <div className="status-line">
                                        <span>录制预检</span>
                                        <Badge tone={precheck?.ok ? "good" : "warn"}>
                                            {precheck?.ok ? "可以录制" : "尚未就绪"}
                                        </Badge>
                                    </div>
                                    {!precheck?.ok && (
                                        <p className="status-note">
                                            {precheck?.ok
                                                ? "机器人、会话与磁盘状态正常"
                                                : !inCapture
                                                  ? "进入采集会话后检查机器人状态"
                                                  : precheck?.errors.join("；") ||
                                                    (precheck?.robot_ready ? "检查中" : "机器人尚未就绪")}
                                        </p>
                                    )}
                                    <div className="status-line status-divider">
                                        <span>磁盘可用 / 总计</span>
                                        <strong>
                                            {bytes(free)} / {bytes(total)}
                                        </strong>
                                    </div>
                                    <div
                                        className="progress"
                                        aria-label={`磁盘已使用 ${total ? diskPercent.toFixed(0) : "未知"}%`}
                                    >
                                        <span style={{ width: `${diskPercent}%` }} />
                                    </div>
                                    {status?.disk.error && <p className="inline-error">{status.disk.error}</p>}
                                    <details className="capture-detail-list">
                                        <summary>本轮详情</summary>
                                        <div className="details">
                                            <Detail label="采集人" value={meta.operator} />
                                            <Detail label="任务" value={meta.task_name} />
                                            <Detail label="数据目录" value={status?.capture_status?.data_dir} />
                                            <Detail label="写入阶段" value={writer.phase} />
                                            <Detail
                                                label="首段等待跳过"
                                                value={status?.capture_status?.head_skip?.skipped}
                                            />
                                            <Detail label="已接收" value={countSummary(writer.accepted)} />
                                            <Detail label="丢帧" value={countSummary(writer.dropped)} />
                                            <Detail label="最近完成" value={lastRoundSummary(writer.last_summary)} />
                                        </div>
                                        {Boolean(writer.error) && <p className="inline-error">{nice(writer.error)}</p>}
                                    </details>
                                </section>
                            </section>
                        )}
                    </div>
                    <div className="center-column">
                        <section className="panel observation-panel">
                            <div className="section-heading">
                                <div>
                                    <span className="eyebrow">03 / OBSERVE</span>
                                    <h2>实时观测</h2>
                                </div>
                                <Badge tone={manifest ? "good" : preview ? "good" : "neutral"}>
                                    {manifest ? "实时更新" : preview ? "实时更新" : ownsLease ? "等待观测" : "需控制权"}
                                </Badge>
                            </div>
                            {manifest ? (
                                <AssemblyObservations
                                    manifest={manifest}
                                    values={componentObservations}
                                    error={componentObservationError}
                                />
                            ) : (
                                <div className="observation-list">
                                    <ObservationRow
                                        label="关节位置 qpos"
                                        values={preview?.observation.qpos}
                                        arms={preview?.observation.arms ?? []}
                                    />
                                    <ObservationRow
                                        label="夹爪 gripper"
                                        values={preview?.observation.gripper}
                                        arms={preview?.observation.arms ?? []}
                                    />
                                    <ObservationRow
                                        label="实际动作 action"
                                        values={preview?.observation.action}
                                        arms={preview?.observation.arms ?? []}
                                    />
                                    <ObservationRow
                                        label="末端位姿 EEF 实测 · xyzrpy"
                                        values={preview?.observation.pose}
                                        arms={preview?.observation.arms ?? []}
                                    />
                                    <ObservationRow
                                        label="末端位姿 EEF 目标"
                                        values={preview?.observation.pose_target}
                                        arms={preview?.observation.arms ?? []}
                                        pose
                                    />
                                </div>
                            )}
                        </section>
                    </div>
                    <aside className="side-column">
                        <section className="panel side-panel camera-panel">
                            <div className="section-heading">
                                <div>
                                    <span className="eyebrow">CAMERA</span>
                                    <h2>实时相机</h2>
                                </div>
                                <span className="section-note">{cameraNames.length} 路</span>
                            </div>
                            <Camera
                                leaseId={localLease}
                                names={cameraNames}
                                enabled={ownsLease && cameraNames.length > 0}
                            />
                        </section>
                    </aside>
                </div>
                <footer>
                    Motrix Edge Console · 0.1 <span>状态每 2 秒更新</span>
                </footer>
            </main>
            {edgeDialogOpen && (
                <div
                    className="modal-backdrop"
                    onMouseDown={(event) => {
                        if (event.target === event.currentTarget) setEdgeDialogOpen(false);
                    }}
                >
                    <div className="modal" role="dialog" aria-modal="true" aria-label="连接 Edge">
                        <div className="modal-heading">
                            <h2>连接 Edge</h2>
                            <button type="button" className="icon-button" onClick={() => setEdgeDialogOpen(false)}>
                                ×
                            </button>
                        </div>
                        <p className="modal-hint">当前地址：{currentAddress || "尚未设置"}</p>
                        <label className="field">
                            <span>机器人 Edge 地址</span>
                            <input
                                aria-label="机器人 Edge 地址"
                                autoFocus
                                placeholder="http://192.168.1.20:8000"
                                value={address}
                                disabled={ownsLease}
                                onChange={(event) => setAddress(event.target.value)}
                                onKeyDown={(event) => {
                                    if (event.key === "Enter") connect();
                                }}
                            />
                        </label>
                        {ownsLease && <p className="modal-hint">切换 Edge 前请先释放当前控制权。</p>}
                        <div className="modal-footer">
                            <button type="button" className="button subtle" onClick={() => setEdgeDialogOpen(false)}>
                                取消
                            </button>
                            <button
                                type="button"
                                className="button primary"
                                disabled={ownsLease || !address.trim()}
                                onClick={connect}
                            >
                                连接
                            </button>
                        </div>
                    </div>
                </div>
            )}
            {(message || error) && (
                <div className={`toast ${error ? "toast-error" : "toast-success"}`} role={error ? "alert" : "status"}>
                    <span aria-hidden="true">{error ? "✕" : "✓"}</span>
                    <span>{error || message}</span>
                    <button
                        type="button"
                        aria-label="关闭提示"
                        onClick={() => {
                            setError("");
                            setMessage("");
                        }}
                    >
                        ×
                    </button>
                </div>
            )}
            {editorOpen && (
                <CaptureMetaDialog
                    initial={
                        pendingMeta.current ??
                        (taskName
                            ? { operators, taskName, extra }
                            : meta.operator && meta.task_name
                              ? {
                                    operators: String(meta.operator).split(",").slice(0, 4),
                                    taskName: String(meta.task_name),
                                    extra: Object.fromEntries(
                                        Object.keys(options)
                                            .filter((key) => key !== "operator" && key !== "task_name" && meta[key])
                                            .map((key) => [key, String(meta[key])])
                                    ),
                                }
                              : { operators, taskName, extra })
                    }
                    options={options}
                    leaseId={localLease}
                    canEditOptions={ownsLease}
                    canSync={ownsLease && inCapture}
                    onOptionsUpdated={setOptions}
                    onClose={() => setEditorOpen(false)}
                    onConfirm={confirmMeta}
                />
            )}
        </div>
    );
}
