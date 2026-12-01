import assert from "node:assert/strict";
import test from "node:test";

import { captureSyncMeta, joinOperators, missingCaptureMeta } from "./captureMeta.ts";

test("multiple operators are trimmed, de-duplicated and joined with ASCII commas", () => {
    assert.equal(joinOperators(" 张三 ", ["李四", "", " 张三", "王五 "]), "张三,李四,王五");
});

test("capture sync includes the authenticated operator used by required-field validation", () => {
    const effectiveSelection = {
        operator: " 张三 ",
        task_name: " 桌面整理 ",
        optional: "   ",
    };

    assert.deepEqual(missingCaptureMeta(effectiveSelection), []);
    assert.deepEqual(captureSyncMeta(effectiveSelection), {
        operator: "张三",
        task_name: "桌面整理",
    });
});
