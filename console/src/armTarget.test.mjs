import assert from "node:assert/strict";
import { test } from "node:test";
import { armTargetFields } from "./armTarget.ts";

for (const count of [6, 7]) {
    test(`${count}-axis absolute and delta commands preserve all joints`, () => {
        const joint = Array.from({ length: count }, (_, i) => i / 10);
        const absolute = armTargetFields("joint_target", joint, []);
        assert.equal(absolute.labels.at(-1), `J${count}`);
        assert.deepEqual(absolute.values.map(Number), joint);
        assert.equal(absolute.canSend, true);
        const delta = armTargetFields("joint_delta", joint, []);
        assert.deepEqual(delta.values.map(Number), Array(count).fill(0));
        assert.equal(delta.canSend, true);
    });
}
test("seven-axis arm still has six Cartesian pose components", () => {
    const result = armTargetFields("pose_target", Array(7).fill(0), [1, 2, 3, 0, 0, 0]);
    assert.equal(result.labels.length, 6);
    assert.deepEqual(result.values.map(Number), [1, 2, 3, 0, 0, 0]);
});
test("a stale six-axis draft cannot truncate a seven-axis command", () => {
    const result = armTargetFields("joint_target", [1, 2, 3, 4, 5, 6, 7], [], Array(6).fill("9"));
    assert.deepEqual(result.values.map(Number), [1, 2, 3, 4, 5, 6, 7]);
});
test("a seven-axis draft includes the edited seventh joint", () => {
    const draft = ["1", "2", "3", "4", "5", "6", "8"];
    const result = armTargetFields("joint_target", [1, 2, 3, 4, 5, 6, 7], [], draft);
    assert.equal(result.canSend, true);
    assert.deepEqual(result.values.map(Number), [1, 2, 3, 4, 5, 6, 8]);
});
test("unknown joints and invalid input cannot be sent", () => {
    assert.equal(armTargetFields("joint_target", [], []).canSend, false);
    assert.equal(armTargetFields("joint_delta", [], []).canSend, false);
    assert.equal(armTargetFields("joint_target", [NaN], []).canSend, false);
    assert.equal(armTargetFields("joint_target", [1], [], [""]).canSend, false);
});
