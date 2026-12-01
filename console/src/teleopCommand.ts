export type TeleopMode = "absolute" | "delta";

/** Console 的示教 / 接管别名统一映射到 Edge 唯一的规范 teleop 能力。 */
export function teleopCommand(
    enabled: boolean,
    mode: TeleopMode,
    followAxes?: string[],
    followSpace?: string
): { capability: "robot/teleop"; params: Record<string, unknown> } {
    return {
        capability: "robot/teleop",
        params: {
            enabled,
            mode,
            ...(enabled && followSpace ? { follow_space: followSpace } : {}),
            ...(enabled && followAxes ? { follow_axes: followAxes } : {}),
        },
    };
}
