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

export class ApiError extends Error {
    constructor(public status: number, message: string) {
        super(message);
    }
}

export async function api<T>(path: string, init: RequestInit = {}, leaseId?: string): Promise<T> {
    const response = await fetch(path, {
        ...init,
        headers: {
            ...(init.body ? { "Content-Type": "application/json" } : {}),
            ...(leaseId ? { "X-Lease-Id": leaseId } : {}),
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
        body: JSON.stringify({ command_id: crypto.randomUUID(), lease_id: leaseId, capability, params }),
    });
}
