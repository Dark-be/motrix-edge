export type CaptureStatus = {
    running: boolean;
    meta: Record<string, unknown>;
    data_dir: string | null;
    head_skip: { skipped: number } | null;
    recording: Record<string, unknown>;
};

export type CaptureSnapshot = {
    node_state: string;
    session_type: string | null;
    state: string;
    adapter: {
        name: string | null;
        type: string | null;
        running: boolean | null;
        control_hz: number | null;
        measured_hz: number | null;
        teleop: boolean;
        teleop_mode: string | null;
        streams?: {
            state_hz?: number | null;
            measured_state_hz?: number | null;
            state_last_sample_age_s?: number | null;
            leader_read_hz?: number | null;
            observation_hz?: number | null;
            measured_observation_hz?: number | null;
            observation_last_sample_age_s?: number | null;
            cameras?: Record<
                string,
                {
                    stream_hz?: number | null;
                    read_hz?: number | null;
                    measured_hz?: number | null;
                    last_sample_age_s?: number | null;
                    error?: string | null;
                }
            >;
        };
    };
    capture_status: CaptureStatus | null;
    disk: { total?: number; used?: number; free?: number; error?: string };
    lease_id: string | null;
};

export type LeaseStatus = {
    lease_id: string | null;
    edge_id: string | null;
    holder_subject_id: string | null;
    state: string | null;
    expires_at: string | null;
    lease_version: number | null;
    renew_interval: number;
    default_ttl: number;
    leasable: boolean;
};

export type Precheck = {
    ok: boolean;
    robot_ready: boolean;
    errors: string[];
};

export type Preview = {
    observation: {
        qpos: number[] | null;
        gripper: number[] | null;
        action: number[] | null;
        pose: number[] | null;
        pose_target: number[] | null;
        images: string[];
        arms: string[];
    };
};

export type Health = {
    identity: { "X-Edge-Id": string; "X-Edge-Name": string };
    version: string;
};

export type Component = {
    kind: string;
    operations: { name: string }[];
    observations: { name: string; frame_id?: string; transport?: string; channels?: string[] }[];
};
export type Manifest = {
    name: string;
    components: Record<string, Component>;
    compositions?: { name: string }[];
    capture?: boolean;
};
export type MapPose = { valid: boolean; pose: { x: number; y: number; theta: number } | null; current_floor?: number };
export type CurrentMap = { map_name: string; floor: number };

let edgeUrl = localStorage.getItem("motrix-console:edge-url") || "";

export function getEdgeUrl(): string {
    return edgeUrl;
}

export function setEdgeUrl(value: string): void {
    const url = new URL(value);
    if (!["http:", "https:"].includes(url.protocol)) throw new Error("Edge 地址必须使用 HTTP(S)");
    edgeUrl = url.origin;
    localStorage.setItem("motrix-console:edge-url", edgeUrl);
}

export function leaseStorageKey(): string {
    return `motrix-console:lease:${edgeUrl}`;
}

export function newId(): string {
    const bytes = crypto.getRandomValues(new Uint8Array(16));
    bytes[6] = (bytes[6] & 0x0f) | 0x40;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;
    const hex = Array.from(bytes, (byte) => byte.toString(16).padStart(2, "0")).join("");
    return `${hex.slice(0, 8)}-${hex.slice(8, 12)}-${hex.slice(12, 16)}-${hex.slice(16, 20)}-${hex.slice(20)}`;
}

export class ApiError extends Error {
    constructor(
        public status: number,
        message: string
    ) {
        super(message);
    }
}

export async function api<T>(path: string, init: RequestInit = {}, leaseId?: string): Promise<T> {
    if (!edgeUrl) throw new Error("请先填写 Edge 地址");
    const response = await fetch(`/api/edge${path}`, {
        ...init,
        headers: {
            ...(init.body ? { "Content-Type": "application/json" } : {}),
            ...(leaseId ? { "X-Lease-Id": leaseId } : {}),
            "X-Edge-Url": edgeUrl,
            ...init.headers,
        },
        signal: init.signal ?? AbortSignal.timeout(15000),
    });
    const body: unknown = await response.json().catch(() => null);
    if (!response.ok) {
        const detail = body && typeof body === "object" && "detail" in body ? String(body.detail) : response.statusText;
        throw new ApiError(response.status, detail);
    }
    return body as T;
}

export function command(capability: string, leaseId: string, params: Record<string, unknown> = {}) {
    return api<{ status: string; error: string | null; data: Record<string, unknown> | null }>("/v1/commands", {
        method: "POST",
        body: JSON.stringify({ command_id: newId(), lease_id: leaseId, capability, params }),
    });
}

export async function componentStream(
    component: string,
    name: string,
    channel: string,
    signal: AbortSignal
): Promise<Blob> {
    const query = new URLSearchParams({ component, name, channel });
    const response = await fetch(`/api/edge/v1/components/streams?${query}`, {
        headers: { "X-Edge-Url": edgeUrl },
        signal,
    });
    if (!response.ok) throw new Error(`相机流读取失败：${response.status}`);
    return response.blob();
}
