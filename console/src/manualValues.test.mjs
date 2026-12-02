import assert from "node:assert/strict";
import test from "node:test";
import { armActions, manualJointLimit, parseManualValue, manualExecuteParams } from "./manualValues.ts";

test("manual arm groups preserve per-arm layout blocks", () => {
    assert.deepEqual(armActions([1, 2, 3, 4], ["left", "right"], "joint+gripper"), [
        { executor: "arm/left", layout: "joint+gripper", values: [1, 2] },
        { executor: "arm/right", layout: "joint+gripper", values: [3, 4] },
    ]);
    assert.throws(() => armActions([1], [], "joint"));
});

test("online joint limits override the model and stay arm-scoped", () => {
    assert.deepEqual(manualJointLimit("single_rm_mobile", [[-0.5, 0.5]], 0), [-0.5, 0.5]);
    assert.deepEqual(manualJointLimit("single_rm_mobile", undefined, 1), [-2.2689, 2.2689]);
    assert.equal(manualJointLimit("unknown", undefined, 0), null);
    assert.equal(manualJointLimit("single_rm_mobile", [[NaN, 1]], 0), null);
    assert.equal(manualJointLimit("single_rm_mobile", [], 0), null);
});
test("precise input rejects blank/non-finite text and clamps to the active range", () => {
    for (const text of ["", " ", "NaN", "Infinity", "abc"]) assert.equal(parseManualValue(text, -1, 1), null);
    assert.equal(parseManualValue("2", -1, 1), 1);
    assert.equal(parseManualValue("-0.12345", -1, 1), -0.123);
});
test("manual execute uses the current action contract, not legacy qpos", () => {
    assert.deepEqual(manualExecuteParams([1, 2], "joint"), { action: [1, 2], layout: "joint" });
});
