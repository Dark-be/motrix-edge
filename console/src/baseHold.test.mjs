import assert from "node:assert/strict";
import test from "node:test";
import { BaseHold } from "./baseHold.ts";
const flush = () => new Promise((resolve) => setImmediate(resolve));

test("release during a pending write sends zero next and never overlaps writes", async () => {
    let finish;
    const calls = [];
    const hold = new BaseHold(async (value) => {
        calls.push(value);
        if (calls.length === 1)
            await new Promise((resolve) => {
                finish = resolve;
            });
    }, assert.fail);
    assert.equal(hold.start([0.05, 0, 0]), true);
    assert.equal(hold.start([0, 0, 0.1]), false);
    hold.stop();
    assert.equal(calls.length, 1);
    finish();
    await flush();
    assert.deepEqual(calls, [
        [0.05, 0, 0],
        [0, 0, 0],
    ]);
    hold.close();
});

test("failure stops refresh, attempts zero, and reports failure", async () => {
    const calls = [],
        errors = [];
    const hold = new BaseHold(
        async (value) => {
            calls.push(value);
            throw new Error("offline");
        },
        (e) => errors.push(e)
    );
    hold.start([0.05, 0, 0]);
    await flush();
    assert.deepEqual(calls, [
        [0.05, 0, 0],
        [0, 0, 0],
    ]);
    assert.equal(errors.length, 2);
    hold.close();
});

test("closing cancels the next refresh and sends zero", async () => {
    const calls = [];
    let tick,
        cancelled = false;
    const hold = new BaseHold(
        async (v) => {
            calls.push(v);
        },
        assert.fail,
        (cb) => {
            tick = cb;
            return 1;
        },
        () => {
            cancelled = true;
        }
    );
    hold.start([0, 0, 0.1]);
    await flush();
    hold.close();
    await flush();
    tick();
    await flush();
    assert.equal(cancelled, true);
    assert.deepEqual(calls, [
        [0, 0, 0.1],
        [0, 0, 0],
    ]);
    assert.equal(hold.start([0.05, 0, 0]), false);
});
