import { useState } from "react";
import { type Component, type CurrentMap, type Manifest, type MapPose } from "./api";

type Execute = (component: string, operation: string, target: unknown) => void;
type PanelProps = {
    name: string;
    component: Component;
    enabled: boolean;
    execute: Execute;
    observations: Record<string, unknown>;
};

const round = (value: number) => Number(value.toFixed(4));
const angle = (value: number) => Math.atan2(Math.sin(value), Math.cos(value));

function ArmPanel({ name, component, enabled, execute, observations }: PanelProps) {
    const joint = Array.isArray(observations[`${name}.joint`]) ? (observations[`${name}.joint`] as number[]) : [];
    const pose = Array.isArray(observations[`${name}.pose`]) ? (observations[`${name}.pose`] as number[]) : [];
    const modes = (["joint_target", "pose_target", "joint_delta", "pose_delta"] as const).filter((operation) =>
        component.operations.some((item) => item.name === operation)
    );
    const [operation, setOperation] = useState<string>(modes[0] ?? "");
    const [targets, setTargets] = useState<Record<string, number[]>>({});
    const gripper =
        typeof observations[`${name}.gripper`] === "number" ? (observations[`${name}.gripper`] as number) : null;
    const [gripperTarget, setGripperTarget] = useState<number | null>(null);
    const operations = new Set(component.operations.map(({ name }) => name));

    const labels = operation.startsWith("pose")
        ? ["x", "y", "z", "rx", "ry", "rz"]
        : ["J1", "J2", "J3", "J4", "J5", "J6"];
    const initial = operation === "joint_target" ? joint : operation === "pose_target" ? pose : [];
    const target = targets[operation] ?? labels.map((_, index) => initial[index] ?? 0);
    const current = operation === "joint_target" ? joint : operation === "pose_target" ? pose : [];
    const setTarget = (next: number[]) => setTargets((previous) => ({ ...previous, [operation]: next }));
    const title: Record<string, string> = {
        joint_target: "关节目标",
        pose_target: "末端位姿目标",
        joint_delta: "关节增量",
        pose_delta: "末端位姿增量",
    };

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
            {pose.length > 0 && (
                <p className="manual-state">
                    当前末端位姿（xyzrpy）：{pose.map((value) => value.toFixed(3)).join(" · ")}
                </p>
            )}
            {modes.length > 0 && (
                <>
                    <label className="field">
                        <span>动作空间</span>
                        <select
                            aria-label={`${name} 动作空间`}
                            value={operation}
                            onChange={(event) => setOperation(event.target.value)}
                        >
                            {modes.map((mode) => (
                                <option value={mode} key={mode}>
                                    {title[mode]}
                                </option>
                            ))}
                        </select>
                    </label>
                    <div className="manual-grid joints">
                        {labels.map((label, index) => (
                            <label className="field" key={index}>
                                <span>
                                    {label}
                                    {operation.startsWith("pose") ? (index < 3 ? " (m)" : " (rad)") : " (rad)"}
                                </span>
                                <input
                                    aria-label={`${name} ${label}`}
                                    type="number"
                                    step="0.01"
                                    value={target[index] ?? 0}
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
                            disabled={!enabled}
                            onClick={() => execute(name, operation, target)}
                        >
                            发送{title[operation]}
                        </button>
                        <button
                            className="button subtle"
                            disabled={operation.endsWith("target") && !current.length}
                            onClick={() => setTarget(current.length ? current : Array(labels.length).fill(0))}
                        >
                            {operation.endsWith("delta") ? "清零增量" : "复制当前值"}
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
                            value={gripperTarget ?? gripper ?? 0}
                            onChange={(event) => setGripperTarget(Number(event.target.value))}
                        />
                    </label>
                    <button
                        className="button secondary"
                        disabled={!enabled}
                        onClick={() => execute(name, "gripper_target", gripperTarget ?? gripper ?? 0)}
                    >
                        发送夹爪目标
                    </button>
                    {gripper !== null && <span className="manual-state">当前值：{gripper.toFixed(3)}</span>}
                </div>
            )}
        </section>
    );
}

function BasePanel({ name, component, enabled, execute, observations }: PanelProps) {
    const pose = observations[`${name}.map_pose`] as MapPose | undefined;
    const map = observations[`${name}.current_map`] as CurrentMap | undefined;
    const status = observations[`${name}.navigation_status`];
    const [goal, setGoal] = useState({ x: 0, y: 0, yaw: 0 });
    const [distance, setDistance] = useState(0.3);
    const [turn, setTurn] = useState(15);
    const [timeout, setTimeout] = useState(60);
    const operations = new Set(component.operations.map(({ name }) => name));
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
    observations,
}: {
    manifest: Manifest | null;
    enabled: boolean;
    execute: Execute;
    observations: Record<string, unknown>;
}) {
    const entries = Object.entries(manifest?.components ?? {});
    return (
        <>
            <div className="manual-heading">
                <h1>手动操作</h1>
                <p>按机器人实际装配的控制器下发目标；导航完成情况以状态观测为准。</p>
            </div>
            <div className="manual-layout">
                {entries.map(([name, component]) =>
                    component.kind === "arm" ? (
                        <ArmPanel
                            key={name}
                            name={name}
                            component={component}
                            enabled={enabled}
                            execute={execute}
                            observations={observations}
                        />
                    ) : component.kind === "base" ? (
                        <BasePanel
                            key={name}
                            name={name}
                            component={component}
                            enabled={enabled}
                            execute={execute}
                            observations={observations}
                        />
                    ) : null
                )}
                {!entries.some(([, component]) => ["arm", "base"].includes(component.kind)) && (
                    <p>当前没有可手动控制的执行器。</p>
                )}
            </div>
        </>
    );
}
