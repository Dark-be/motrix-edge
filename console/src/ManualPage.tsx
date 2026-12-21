import { useState } from "react";
import { type Component, type CurrentMap, type Manifest, type MapPose } from "./api";
import { formatDecimal } from "./format";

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
    const modes = (["joint_target", "pose_target", "joint_delta", "pose_delta", "tcp_delta"] as const).filter(
        (operation) => component.operations.some((item) => item.name === operation)
    );
    const [operation, setOperation] = useState<string>(modes[0] ?? "");
    const [targets, setTargets] = useState<Record<string, string[]>>({});
    const gripper =
        typeof observations[`${name}.gripper`] === "number" ? (observations[`${name}.gripper`] as number) : null;
    const [gripperTarget, setGripperTarget] = useState<number | null>(null);
    const [trackPoint, setTrackPoint] = useState(["", "", ""]);
    const operations = new Set(component.operations.map(({ name }) => name));
    const tracking = observations[`${name}.tracking`] as
        | {
              enabled?: boolean;
              converged?: boolean;
              reason?: string | null;
              pointing_error_rad?: number | null;
              orientation_error_rad?: number | null;
              horizon_error_rad?: number | null;
              camera_distance_m?: number | null;
          }
        | undefined;

    const labels =
        operation.startsWith("pose") || operation === "tcp_delta"
            ? ["x", "y", "z", "rx", "ry", "rz"]
            : ["J1", "J2", "J3", "J4", "J5", "J6"];
    const initial = operation === "joint_target" ? joint : operation === "pose_target" ? pose : [];
    const target = targets[operation] ?? labels.map((_, index) => formatDecimal(initial[index] ?? 0));
    const current = operation === "joint_target" ? joint : operation === "pose_target" ? pose : [];
    const setTarget = (next: string[]) => setTargets((previous) => ({ ...previous, [operation]: next }));
    const title: Record<string, string> = {
        joint_target: "关节目标",
        pose_target: "末端位姿目标",
        joint_delta: "关节增量",
        pose_delta: "末端位姿增量",
        tcp_delta: "TCP 坐标系增量",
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
                当前关节（rad）：{joint.length ? joint.map(formatDecimal).join(" · ") : "等待观测"}
            </p>
            {pose.length > 0 && (
                <p className="manual-state">当前末端位姿（xyzrpy）：{pose.map(formatDecimal).join(" · ")}</p>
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
                                    {operation.startsWith("pose") || operation === "tcp_delta"
                                        ? index < 3
                                            ? " (m)"
                                            : " (rad)"
                                        : " (rad)"}
                                </span>
                                <input
                                    aria-label={`${name} ${label}`}
                                    type="number"
                                    step="0.001"
                                    value={target[index] ?? "0.000"}
                                    onChange={(event) =>
                                        setTarget(target.map((old, i) => (i === index ? event.target.value : old)))
                                    }
                                />
                            </label>
                        ))}
                    </div>
                    {operation === "tcp_delta" && <p className="manual-state">平移和旋转均相对当前 TCP 坐标系。</p>}
                    <div className="manual-actions">
                        <button
                            className="button primary"
                            disabled={!enabled}
                            onClick={() => execute(name, operation, target.map(Number))}
                        >
                            发送{title[operation]}
                        </button>
                        <button
                            className="button subtle"
                            disabled={operation.endsWith("target") && !current.length}
                            onClick={() =>
                                setTarget(current.length ? current.map(formatDecimal) : labels.map(() => "0.000"))
                            }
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
                    {gripper !== null && <span className="manual-state">当前值：{formatDecimal(gripper)}</span>}
                </div>
            )}
            {operations.has("track_target") && (
                <>
                    <h3>指向机械臂基座坐标点</h3>
                    <p className="manual-state">
                        手动输入 arm_base 坐标点，工具 +z
                        轴将朝向该点；若有腕部相机标定，画面会同时调平。若要继续指向原物理点，底盘移动后需更新坐标。
                    </p>
                    <p className="manual-state" role="status">
                        当前：
                        {!tracking
                            ? "等待状态"
                            : !tracking.enabled
                              ? "未指向"
                              : tracking.reason === "horizon_undefined"
                                ? "视线接近竖直，继续指向但无法定义水平线"
                                : tracking.reason
                                  ? `暂停 · ${tracking.reason}`
                                  : tracking.converged
                                    ? "已对准"
                                    : typeof tracking.pointing_error_rad === "number" &&
                                        tracking.pointing_error_rad <= 0.02
                                      ? typeof tracking.horizon_error_rad === "number"
                                          ? "工具轴已对准，画面调平中"
                                          : "工具轴已对准，姿态调整中"
                                      : "调整中"}
                        {tracking?.enabled && typeof tracking.pointing_error_rad === "number"
                            ? ` · 指向误差 ${formatDecimal((tracking.pointing_error_rad * 180) / Math.PI)}°`
                            : ""}
                        {tracking?.enabled && typeof tracking.horizon_error_rad === "number"
                            ? ` · 画面倾斜 ${formatDecimal((tracking.horizon_error_rad * 180) / Math.PI)}°`
                            : tracking?.enabled && typeof tracking.orientation_error_rad === "number"
                              ? ` · 姿态误差 ${formatDecimal((tracking.orientation_error_rad * 180) / Math.PI)}°`
                              : ""}
                        {tracking?.enabled && typeof tracking.camera_distance_m === "number"
                            ? ` · 相机距目标 ${formatDecimal(tracking.camera_distance_m)} m`
                            : ""}
                    </p>
                    <div className="manual-grid joints">
                        {trackPoint.map((value, index) => (
                            <label className="field" key={index}>
                                <span>{["x", "y", "z"][index]} (m)</span>
                                <input
                                    type="number"
                                    step="0.01"
                                    value={value}
                                    onChange={(event) =>
                                        setTrackPoint((current) =>
                                            current.map((item, i) => (i === index ? event.target.value : item))
                                        )
                                    }
                                />
                            </label>
                        ))}
                    </div>
                    <div className="manual-actions">
                        <button
                            className="button secondary"
                            disabled={
                                !enabled || trackPoint.some((value) => !value.trim() || !Number.isFinite(Number(value)))
                            }
                            onClick={() => execute(name, "track_target", trackPoint.map(Number))}
                        >
                            指向该点
                        </button>
                        <button
                            className="button subtle"
                            disabled={!enabled}
                            onClick={() => execute(name, "track_target", null)}
                        >
                            停止指向
                        </button>
                    </div>
                </>
            )}
        </section>
    );
}

function MapTrackingPanel({
    enabled,
    execute,
    observations,
}: Pick<PanelProps, "enabled" | "execute" | "observations">) {
    const [frame, setFrame] = useState<"arm_base" | "map">("arm_base");
    const [point, setPoint] = useState(["", "", ""]);
    const status = observations["map_tracking.status"] as { enabled?: boolean; reason?: string | null } | undefined;
    const mapPose = observations["base.map_pose"] as MapPose | undefined;
    const validPoint = point.every((value) => value.trim() && Number.isFinite(Number(value)));
    return (
        <section className="panel manual-panel">
            <div className="section-heading">
                <div>
                    <span className="eyebrow">TRACKING</span>
                    <h2>指向地图固定点</h2>
                </div>
            </div>
            <p className="manual-state">将目标固定在地图坐标中，底盘移动时工具 +z 轴持续朝向该点。</p>
            <p className="manual-state">
                当前：
                {status?.reason === "mount_transform_unconfigured"
                    ? "未配置底盘到机械臂的安装变换"
                    : status?.enabled
                      ? status.reason
                          ? `暂停 · ${status.reason}`
                          : "指向中"
                      : "未指向"}
            </p>
            <label className="field">
                <span>目标坐标系</span>
                <select value={frame} onChange={(event) => setFrame(event.target.value as "arm_base" | "map")}>
                    <option value="arm_base">机械臂基座 arm_base</option>
                    <option value="map">地图 map</option>
                </select>
            </label>
            <div className="manual-grid joints">
                {point.map((value, index) => (
                    <label className="field" key={index}>
                        <span>{["x", "y", "z"][index]} (m)</span>
                        <input
                            type="number"
                            step="0.01"
                            value={value}
                            onChange={(event) =>
                                setPoint((current) =>
                                    current.map((item, i) => (i === index ? event.target.value : item))
                                )
                            }
                        />
                    </label>
                ))}
            </div>
            <div className="manual-actions">
                <button
                    className="button secondary"
                    disabled={
                        !enabled || !mapPose?.valid || !validPoint || status?.reason === "mount_transform_unconfigured"
                    }
                    onClick={() => execute("robot", "track_map_target", { frame, point: point.map(Number) })}
                >
                    指向地图点
                </button>
                <button
                    className="button subtle"
                    disabled={!enabled}
                    onClick={() => execute("robot", "track_map_target", null)}
                >
                    停止指向
                </button>
            </div>
        </section>
    );
}

function BasePanel({ name, component, enabled, execute, observations }: PanelProps) {
    const pose = observations[`${name}.map_pose`] as MapPose | undefined;
    const map = observations[`${name}.current_map`] as CurrentMap | undefined;
    const status = observations[`${name}.navigation_status`] as { state?: string; reason?: string } | undefined;
    const deltaStatus = observations[`${name}.move_delta_status`] as
        { state?: string; phase?: string; reason?: string } | undefined;
    const [goal, setGoal] = useState({ x: 0, y: 0, yaw: 0 });
    const [distance, setDistance] = useState(0.1);
    const [turn, setTurn] = useState(15);
    const [deltaTimeout, setDeltaTimeout] = useState(20);
    const [timeout, setTimeout] = useState(60);
    const operations = new Set(component.operations.map(({ name }) => name));
    const ready = enabled && Boolean(pose?.valid && pose.pose && map?.map_name);
    const deltaReady = enabled && Boolean(pose?.valid && pose.pose);
    const validDeltaTimeout = Number.isFinite(deltaTimeout) && deltaTimeout > 0 && deltaTimeout <= 60;
    const validDistance = Number.isFinite(distance) && distance > 0 && distance <= 1;
    const validTurn = Number.isFinite(turn) && turn > 0 && turn <= 180;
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
    const move = (forward_m: number, left_m: number, turn_rad: number) =>
        execute(name, "move_delta", {
            forward_m: round(forward_m),
            left_m: round(left_m),
            turn_rad: round(turn_rad),
            timeout_s: deltaTimeout,
        });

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
                地图导航：{status?.state ?? "未知"}
                {status?.reason ? ` · ${status.reason}` : ""}
            </p>
            {operations.has("move_delta") && (
                <p className="manual-state">
                    相对移动：{deltaStatus?.state ?? "未知"}
                    {deltaStatus?.phase ? ` · ${deltaStatus.phase}` : ""}
                    {deltaStatus?.reason ? ` · ${deltaStatus.reason}` : ""}
                </p>
            )}
            {operations.has("move_delta") && (
                <>
                    <h3>短距离相对移动</h3>
                    <div className="manual-grid short">
                        <label className="field">
                            <span>距离 (m)</span>
                            <input
                                type="number"
                                min="0.01"
                                max="1"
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
                                max="180"
                                step="5"
                                value={turn}
                                onChange={(event) => setTurn(Number(event.target.value))}
                            />
                        </label>
                    </div>
                    <label className="field">
                        <span>相对移动超时 (s)</span>
                        <input
                            type="number"
                            min="1"
                            max="60"
                            value={deltaTimeout}
                            onChange={(event) => setDeltaTimeout(Number(event.target.value))}
                        />
                    </label>
                    <div className="manual-actions">
                        <button
                            className="button secondary"
                            disabled={!deltaReady || !validDistance || !validDeltaTimeout}
                            onClick={() => move(distance, 0, 0)}
                        >
                            前进
                        </button>
                        <button
                            className="button secondary"
                            disabled={!deltaReady || !validDistance || !validDeltaTimeout}
                            onClick={() => move(-distance, 0, 0)}
                        >
                            后退
                        </button>
                        <button
                            className="button secondary"
                            disabled={!deltaReady || !validDistance || !validDeltaTimeout}
                            onClick={() => move(0, distance, 0)}
                        >
                            左移
                        </button>
                        <button
                            className="button secondary"
                            disabled={!deltaReady || !validDistance || !validDeltaTimeout}
                            onClick={() => move(0, -distance, 0)}
                        >
                            右移
                        </button>
                        <button
                            className="button secondary"
                            disabled={!deltaReady || !validTurn || !validDeltaTimeout}
                            onClick={() => move(0, 0, (turn * Math.PI) / 180)}
                        >
                            左转
                        </button>
                        <button
                            className="button secondary"
                            disabled={!deltaReady || !validTurn || !validDeltaTimeout}
                            onClick={() => move(0, 0, (-turn * Math.PI) / 180)}
                        >
                            右转
                        </button>
                    </div>
                    <p className="manual-state">短距离动作由底盘闭环执行；进度见 move_delta_status。</p>
                </>
            )}
            {operations.has("navigate_to_pose") && (
                <>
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
                {manifest?.compositions?.some(({ name }) => name === "track_map_target") && (
                    <MapTrackingPanel enabled={enabled} execute={execute} observations={observations} />
                )}
                {!entries.some(([, component]) => ["arm", "base"].includes(component.kind)) && (
                    <p>当前没有可手动控制的执行器。</p>
                )}
            </div>
        </>
    );
}
