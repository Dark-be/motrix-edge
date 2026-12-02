import { useEffect, useRef, useState } from "react";
import { useEdge } from "../edge";
import { useAdapterInfo } from "../hooks/useAdapterInfo";
import { BaseHold, type Twist } from "../baseHold";
import { Card } from "../components/ui";
import { commandOk, errMsg } from "../types";

const DIRECTIONS: { label: string; twist: Twist }[] = [
    { label: "前进", twist: [0.05, 0, 0] },
    { label: "后退", twist: [-0.05, 0, 0] },
    { label: "左转", twist: [0, 0, 0.1] },
    { label: "右转", twist: [0, 0, -0.1] },
];

export function BaseControl() {
    const { api, connected, hasLease, nodeState, adapter } = useEdge();
    const { current } = useAdapterInfo();
    const [error, setError] = useState<string | null>(null);
    const hold = useRef<BaseHold | null>(null);
    const supported =
        current?.executor_layouts?.base?.twist === 3 &&
        current?.adapter.type === adapter?.type &&
        current?.adapter.name === adapter?.name;
    const enabled = supported && connected && hasLease && nodeState === "ready" && !adapter?.teleop;
    const leaseId = api?.leaseId;

    useEffect(() => {
        if (!api || !enabled) return;
        const controller = new BaseHold(
            async (values) => {
                if (api.leaseId !== leaseId) throw new Error("租约已变化，停止下发");
                const result = await api.robotExecuteActions(
                    [{ executor: "base", layout: "twist", values }],
                    Date.now() / 1000 + 0.25
                );
                if (!commandOk(result)) throw new Error(result.error || "底盘命令被拒绝");
            },
            (e) => setError(errMsg(e))
        );
        hold.current = controller;
        const stop = () => controller.stop();
        const hidden = () => {
            if (document.hidden) stop();
        };
        window.addEventListener("blur", stop);
        window.addEventListener("pagehide", stop);
        document.addEventListener("visibilitychange", hidden);
        return () => {
            hold.current = null;
            controller.close();
            window.removeEventListener("blur", stop);
            window.removeEventListener("pagehide", stop);
            document.removeEventListener("visibilitychange", hidden);
        };
    }, [api, enabled, leaseId, current?.adapter.name, current?.adapter.type]);

    if (!supported) return null;
    return (
        <Card title="底盘 · 按住移动">
            <p className="text-xs text-faint">0.05 m/s · 0.1 rad/s；松手停止。仅 READY 可用；需硬件急停可达。</p>
            <div className="grid grid-cols-2 gap-2">
                {DIRECTIONS.map(({ label, twist }) => (
                    <button
                        key={label}
                        type="button"
                        className="touch-none select-none rounded border border-slate-600 p-2 disabled:opacity-40"
                        disabled={!enabled}
                        onPointerDown={(e) => {
                            if (!e.isPrimary || e.button !== 0) return;
                            e.preventDefault();
                            e.currentTarget.setPointerCapture(e.pointerId);
                            setError(null);
                            hold.current?.start(twist);
                        }}
                        onPointerUp={() => hold.current?.stop()}
                        onPointerCancel={() => hold.current?.stop()}
                        onLostPointerCapture={() => hold.current?.stop()}
                        onPointerLeave={() => hold.current?.stop()}
                        onBlur={() => hold.current?.stop()}
                        onKeyDown={(e) => {
                            if ((e.key === " " || e.key === "Enter") && !e.repeat) {
                                e.preventDefault();
                                setError(null);
                                hold.current?.start(twist);
                            }
                        }}
                        onKeyUp={(e) => {
                            if (e.key === " " || e.key === "Enter") {
                                e.preventDefault();
                                hold.current?.stop();
                            }
                        }}
                    >
                        {label}
                    </button>
                ))}
            </div>
            <button
                type="button"
                className="mt-2 w-full rounded border p-2"
                disabled={!enabled}
                onClick={() => hold.current?.stop(true)}
            >
                停止刷新 / 发零
            </button>
            {error && (
                <p role="alert" className="text-xs text-red-400">
                    {error}；未确认物理停止，请核实硬件状态。
                </p>
            )}
        </Card>
    );
}
