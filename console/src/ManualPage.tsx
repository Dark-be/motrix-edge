import { useCallback, useEffect, useState } from "react";
import { api, type Component, type CurrentMap, type Manifest, type MapPose } from "./api";

type Execute = (component: string, operation: string, target: unknown) => void;
type PanelProps = { name: string; component: Component; enabled: boolean; execute: Execute };

const round = (value: number) => Number(value.toFixed(4));
const angle = (value: number) => Math.atan2(Math.sin(value), Math.cos(value));

async function observe<T>(component: string, name: string): Promise<T> {
    const query = new URLSearchParams({ component, name });
    const result = await api<{ value: T }>(`/v1/components/observations?${query}`);
    return result.value;
}

function ArmPanel({ name, component, enabled, execute }: PanelProps) {
    const [joint, setJoint] = useState<number[]>([]);
    const [target, setTarget] = useState<number[]>([]);
    const [gripper, setGripper] = useState<number | null>(null);
    const [gripperTarget, setGripperTarget] = useState(0);
    const [error, setError] = useState("");
    const operations = new Set(component.operations.map(({ name }) => name));
    const hasGripper = component.observations.some(({ name }) => name === "gripper");

    const read = useCallback(
        async (initial = false) => {
            try {
                const nextJoint = await observe<number[]>(name, "joint");
                setJoint(nextJoint);
                if (initial) setTarget(nextJoint);
                if (hasGripper) {
                    const nextGripper = await observe<number>(name, "gripper");
                    setGripper(nextGripper);
                    if (initial) setGripperTarget(nextGripper);
                }
                setError("");
            } catch (cause) {
                setError(String(cause));
            }
        },
        [name, hasGripper]
    );

    useEffect(() => {
        void read(true);
        const timer = window.setInterval(() => void read(), 1000);
        return () => window.clearInterval(timer);
    }, [read]);

    return (
        <section className="panel manual-panel">
            <div className="section-heading">
                <div>
                    <span className="eyebrow">ARM</span>
                    <h2>{name}</h2>
                </div>
            </div>
            <p className="manual-state">
                当前关节（rad）：{joint.length ? joint.map((value) => value.toFixed(3)).join(" · ") : "等待观测"}
            </p>
            {error && <p className="inline-error">{error}</p>}
            {operations.has("joint_target") && (
                <>
                    <div className="manual-grid joints">
                        {target.map((value, index) => (
                            <label className="field" key={index}>
                                <span>J{index + 1}</span>
                                <input
                                    aria-label={`${name} J${index + 1}`}
                                    type="number"
                                    step="0.01"
                                    value={value}
                                    onChange={(event) =>
                                        setTarget(
                                            target.map((old, i) => (i === index ? Number(event.target.value) : old))
                                        )
                                    }
                                />
                            </label>
                        ))}
                    </div>
                    <div className="manual-actions">
                        <button
                            className="button primary"
                            disabled={!enabled || !target.length}
                            onClick={() => execute(name, "joint_target", target)}
                        >
                            发送关节目标
                        </button>
                        <button className="button subtle" disabled={!joint.length} onClick={() => setTarget(joint)}>
                            复制当前关节
                        </button>
                    </div>
                </>
            )}
            {operations.has("gripper_target") && (
                <div className="manual-gripper">
                    <label className="field">
                        <span>夹爪目标 (0–1)</span>
                        <input
                            type="number"
                            min="0"
                            max="1"
                            step="0.05"
                            value={gripperTarget}
                            onChange={(event) => setGripperTarget(Number(event.target.value))}
                        />
                    </label>
                    <button
                        className="button secondary"
                        disabled={!enabled}
                        onClick={() => execute(name, "gripper_target", gripperTarget)}
                    >
                        发送夹爪目标
                    </button>
                    {gripper !== null && <span className="manual-state">上次下发：{gripper.toFixed(3)}</span>}
                </div>
            )}
        </section>
    );
}

function BasePanel({ name, component, enabled, execute }: PanelProps) {
    const [pose, setPose] = useState<MapPose | null>(null);
    const [map, setMap] = useState<CurrentMap | null>(null);
    const [status, setStatus] = useState<unknown>(null);
    const [goal, setGoal] = useState({ x: 0, y: 0, yaw: 0 });
    const [distance, setDistance] = useState(0.3);
    const [turn, setTurn] = useState(15);
    const [timeout, setTimeout] = useState(60);
    const [error, setError] = useState("");
    const operations = new Set(component.operations.map(({ name }) => name));
    const read = useCallback(async () => {
        try {
            const [nextPose, nextMap, nextStatus] = await Promise.all([
                observe<MapPose>(name, "map_pose"),
                observe<CurrentMap>(name, "current_map"),
                observe<unknown>(name, "navigation_status"),
            ]);
            setPose(nextPose);
            setMap(nextMap);
            setStatus(nextStatus);
            setError("");
        } catch (cause) {
            setError(String(cause));
        }
    }, [name]);
    useEffect(() => {
        void read();
        const timer = window.setInterval(() => void read(), 1000);
        return () => window.clearInterval(timer);
    }, [read]);
    const ready = enabled && Boolean(pose?.valid && pose.pose && map?.map_name);
    const send = (x: number, y: number, yaw: number) => {
        if (!map) return;
        execute(name, "navigate_to_pose", {
            map_id: map.map_name,
            floor: map.floor,
            x: round(x),
            y: round(y),
            yaw: round(angle(yaw)),
            timeout_s: timeout,
        });
    };
    const move = (forward: number, rotation: number) => {
        if (!pose?.pose) return;
        const { x, y, theta } = pose.pose;
        send(x + forward * Math.cos(theta), y + forward * Math.sin(theta), theta + rotation);
    };

    return (
        <section className="panel manual-panel">
            <div className="section-heading">
                <div>
                    <span className="eyebrow">BASE</span>
                    <h2>{name}</h2>
                </div>
            </div>
            <p className="manual-state">
                地图：{map?.map_name ?? "—"} · 楼层：{map?.floor ?? "—"}
            </p>
            <p className="manual-state">
                位姿：
                {pose?.pose
                    ? `x ${round(pose.pose.x)} · y ${round(pose.pose.y)} · yaw ${round(pose.pose.theta)}`
                    : "定位不可用"}
            </p>
            <p className="manual-state">
                导航状态：<code>{JSON.stringify(status ?? { state: "unknown" })}</code>
            </p>
            {error && <p className="inline-error">{error}</p>}
            {operations.has("navigate_to_pose") && (
                <>
                    <h3>相对移动</h3>
                    <div className="manual-grid short">
                        <label className="field">
                            <span>距离 (m)</span>
                            <input
                                type="number"
                                min="0.01"
                                step="0.05"
                                value={distance}
                                onChange={(event) => setDistance(Number(event.target.value))}
                            />
                        </label>
                        <label className="field">
                            <span>转角 (°)</span>
                            <input
                                type="number"
                                min="1"
                                step="5"
                                value={turn}
                                onChange={(event) => setTurn(Number(event.target.value))}
                            />
                        </label>
                    </div>
                    <div className="manual-actions">
                        <button
                            className="button secondary"
                            disabled={!ready || distance <= 0}
                            onClick={() => move(distance, 0)}
                        >
                            前进
                        </button>
                        <button
                            className="button secondary"
                            disabled={!ready || distance <= 0}
                            onClick={() => move(-distance, 0)}
                        >
                            后退
                        </button>
                        <button
                            className="button secondary"
                            disabled={!ready || turn <= 0}
                            onClick={() => move(0, (turn * Math.PI) / 180)}
                        >
                            左转
                        </button>
                        <button
                            className="button secondary"
                            disabled={!ready || turn <= 0}
                            onClick={() => move(0, (-turn * Math.PI) / 180)}
                        >
                            右转
                        </button>
                    </div>
                    <h3>地图坐标导航</h3>
                    <div className="manual-grid short">
                        {(["x", "y", "yaw"] as const).map((key) => (
                            <label className="field" key={key}>
                                <span>
                                    {key} ({key === "yaw" ? "rad" : "m"})
                                </span>
                                <input
                                    type="number"
                                    step="0.05"
                                    value={goal[key]}
                                    onChange={(event) => setGoal({ ...goal, [key]: Number(event.target.value) })}
                                />
                            </label>
                        ))}
                    </div>
                    <div className="manual-actions">
                        <label className="field">
                            <span>超时 (s)</span>
                            <input
                                type="number"
                                min="1"
                                max="120"
                                value={timeout}
                                onChange={(event) => setTimeout(Number(event.target.value))}
                            />
                        </label>
                        <button
                            className="button subtle"
                            disabled={!pose?.pose}
                            onClick={() =>
                                pose?.pose &&
                                setGoal({ x: round(pose.pose.x), y: round(pose.pose.y), yaw: round(pose.pose.theta) })
                            }
                        >
                            填入当前位姿
                        </button>
                        <button
                            className="button primary"
                            disabled={!ready}
                            onClick={() => send(goal.x, goal.y, goal.yaw)}
                        >
                            导航到坐标
                        </button>
                    </div>
                </>
            )}
            {operations.has("stop") && (
                <div className="manual-actions">
                    <button className="button danger" disabled={!enabled} onClick={() => execute(name, "stop", null)}>
                        停止底盘
                    </button>
                </div>
            )}
        </section>
    );
}

export function ManualPage({
    manifest,
    enabled,
    execute,
}: {
    manifest: Manifest | null;
    enabled: boolean;
    execute: Execute;
}) {
    const entries = Object.entries(manifest?.components ?? {});
    return (
        <main className="shell">
            <div className="manual-heading">
                <h1>手动操作</h1>
                <p>按机器人实际装配的控制器下发目标；导航完成情况以状态观测为准。</p>
            </div>
            <div className="manual-layout">
                {entries.map(([name, component]) =>
                    component.kind === "arm" ? (
                        <ArmPanel key={name} name={name} component={component} enabled={enabled} execute={execute} />
                    ) : component.kind === "base" ? (
                        <BasePanel key={name} name={name} component={component} enabled={enabled} execute={execute} />
                    ) : null
                )}
                {!entries.some(([, component]) => ["arm", "base"].includes(component.kind)) && (
                    <p>当前没有可手动控制的执行器。</p>
                )}
            </div>
        </main>
    );
}
