/** 开始一轮人工采集前必须已同步到机器人进程的元信息。 */
export const REQUIRED_CAPTURE_META = [
    { key: "operator", label: "采集人" },
    { key: "task_name", label: "采集任务" },
] as const;

/** 返回缺失的必填项；空白字符串与非字符串都视为未填写。 */
export function missingCaptureMeta(meta: Record<string, unknown>): string[] {
    return REQUIRED_CAPTURE_META.filter(({ key }) => {
        const value = meta[key];
        return typeof value !== "string" || value.trim() === "";
    }).map(({ label }) => label);
}

/**
 * 组装多采集人署名：登录人固定为第一位，追加人员裁剪空白、去空值并按首次出现去重。
 * wire 格式保持单个字符串，人员之间只使用 ASCII 逗号。
 */
export function joinOperators(primary: string, additional: string[]): string {
    const seen = new Set<string>();
    const names: string[] = [];
    for (const raw of [primary, ...additional]) {
        const name = raw.trim();
        if (name === "" || seen.has(name)) continue;
        seen.add(name);
        names.push(name);
    }
    return names.join(",");
}

/** 组装同步请求的 meta：包含 UI 组装的 operator，并统一裁剪空白值。 */
export function captureSyncMeta(selection: Record<string, string>): Record<string, string> {
    const meta: Record<string, string> = {};
    for (const [key, value] of Object.entries(selection)) {
        const trimmed = value.trim();
        if (trimmed !== "") meta[key] = trimmed;
    }
    return meta;
}
