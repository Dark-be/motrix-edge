import assert from "node:assert/strict";
import test from "node:test";
import { profileFor, fkChain, fkEEF, ARM_PROFILES } from "./viewport/kinematics.ts";

test("single RM mobile selects its own kinematics rather than Piper", () => {
    const rm = profileFor("single_rm_mobile");
    assert.equal(rm.id, "single_rm_mobile");
    assert.equal(profileFor("dual_piper").id, "piper");
    assert.notDeepEqual(fkEEF([0, 0, 0, 0, 0, 0], rm).xyz, fkEEF([0, 0, 0, 0, 0, 0]).xyz);
    assert.equal(rm.jointLimits[1][0], -2.27);
});

test("RM mounting rotation changes orientation, not link lengths", () => {
    const rm = profileFor("single_rm_mobile");
    const q = [0.2, -1.57, 0.1, 0.3, -0.2, 0.7];
    const mounted = fkChain(q, rm);
    const straight = fkChain(q, { ...rm, baseRpy: undefined });
    assert.equal(mounted.length, 7);
    for (let i = 1; i < mounted.length; i++) {
        const distance = (chain) => Math.hypot(...chain[i].p.map((v, j) => v - chain[i - 1].p[j]));
        assert.ok(Math.abs(distance(mounted) - distance(straight)) < 1e-12);
    }
});

test("every profile yields finite poses at home and joint limits", () => {
    for (const profile of ARM_PROFILES) {
        for (const q of [
            Array(6).fill(0),
            profile.jointLimits.map((x) => x[0]),
            profile.jointLimits.map((x) => x[1]),
        ]) {
            const pose = fkEEF(q, profile);
            assert.ok([...pose.xyz, ...pose.rpy].every(Number.isFinite));
        }
    }
});
