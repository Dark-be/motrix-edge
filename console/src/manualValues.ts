import { profileFor } from "./viewport/kinematics.ts";

/** Online per-arm limits win. Only known models may use a model-specific fallback. */
export function manualJointLimit(
    type: string | null | undefined,
    rows: number[][] | undefined,
    index: number
): [number, number] | null {
    const row = rows?.[index];
    if (row?.length === 2 && row.every(Number.isFinite) && row[0] < row[1]) return [row[0], row[1]];
    if (rows !== undefined) return null;
    const known = ["single_rm_mobile", "single_piper", "dual_piper", "dual_alicia_piper", "simulation_piper"];
    if (!known.includes(type ?? "")) return null;
    const fallback = profileFor(type).jointLimits[index];
    return fallback ? [fallback[0], fallback[1]] : null;
}

export function parseManualValue(text: string, min: number, max: number): number | null {
    if (!text.trim()) return null;
    const value = Number(text);
    return Number.isFinite(value) ? Math.min(max, Math.max(min, Math.round(value * 1000) / 1000)) : null;
}

export function manualExecuteParams(action: number[], layout?: string) {
    return layout ? { action, layout } : { action };
}

export function armActions(flat: number[], arms: string[], layout: string) {
    if (
        !arms.length ||
        arms.some((a) => !a) ||
        new Set(arms).size !== arms.length ||
        flat.length % arms.length ||
        !flat.length
    ) {
        throw new Error("Cannot resolve arm action groups");
    }
    const width = flat.length / arms.length;
    return arms.map((arm, i) => ({ executor: `arm/${arm}`, layout, values: flat.slice(i * width, (i + 1) * width) }));
}
