import { formatDecimal } from "./format.ts";

export function armTargetFields(operation: string, joint: number[], pose: number[], draft?: string[]) {
    const isJoint = operation.startsWith("joint_");
    const labels = isJoint ? joint.map((_, index) => `J${index + 1}`) : ["x", "y", "z", "rx", "ry", "rz"];
    const current = operation === "joint_target" ? joint : operation === "pose_target" ? pose : [];
    const values =
        draft?.length === labels.length ? draft : labels.map((_, index) => formatDecimal(current[index] ?? 0));
    const canSend =
        labels.length > 0 &&
        (!isJoint || joint.every(Number.isFinite)) &&
        values.every((value) => value.trim() !== "" && Number.isFinite(Number(value)));
    return { labels, values, current, canSend };
}
