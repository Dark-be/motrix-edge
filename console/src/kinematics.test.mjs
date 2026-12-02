import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import { Matrix4, Euler } from "three";
import { profileFor, fkChain, fkEEF, ARM_PROFILES } from "./viewport/kinematics.ts";

test("single RM mobile selects its own kinematics rather than Piper", () => {
    const rm = profileFor("single_rm_mobile");
    assert.equal(rm.id, "single_rm_mobile");
    assert.equal(profileFor("dual_piper").id, "piper");
    assert.notDeepEqual(fkEEF([0, 0, 0, 0, 0, 0], rm).xyz, fkEEF([0, 0, 0, 0, 0, 0]).xyz);
    assert.equal(rm.jointLimits[1][0], -2.2689);
});

test("RM mounting rotation changes orientation, not link lengths", () => {
    const rm = profileFor("single_rm_mobile");
    const q = [0.2, -1.57, 0.1, 0.3, -0.2, 0.7];
    const mounted = fkChain(q, { ...rm, baseRpy: [Math.PI / 2, Math.PI / 2, 0] });
    const straight = fkChain(q, { ...rm, baseRpy: undefined });
    assert.equal(mounted.length, 7);
    for (let i = 1; i < mounted.length; i++) {
        const distance = (chain) => Math.hypot(...chain[i].p.map((v, j) => v - chain[i - 1].p[j]));
        assert.ok(Math.abs(distance(mounted) - distance(straight)) < 1e-12);
    }
});

test("RM viewport agrees with the pinned standard URDF in the arm base frame", () => {
    const urdf = readFileSync(new URL("../../robot-pipeline/assets/robots/rm65/rm_65.urdf", import.meta.url), "utf8");
    const profile = profileFor("single_rm_mobile");
    assert.equal(profile.baseRpy, undefined);
    const origins = Array.from({ length: 6 }, (_, i) => {
        const joint = urdf.match(new RegExp(`<joint\\s+name="joint${i + 1}"[\\s\\S]*?</joint>`))[0];
        const origin = joint.match(/<origin[\s\S]*?\/>/)[0];
        const xyz = origin
            .match(/xyz="([^"]+)"/)[1]
            .trim()
            .split(/\s+/)
            .map(Number);
        const rpy = origin
            .match(/rpy="([^"]+)"/)[1]
            .trim()
            .split(/\s+/)
            .map(Number);
        return new Matrix4().makeRotationFromEuler(new Euler(...rpy, "ZYX")).setPosition(...xyz);
    });
    for (const q of [
        Array(6).fill(0),
        [0, -1.5708, 0, 0, 0, 0],
        [0.2, -0.8, 0.5, -0.3, 0.7, 1.1],
        profile.jointLimits.map((x) => x[0]),
        profile.jointLimits.map((x) => x[1]),
    ]) {
        const chain = fkChain(q, profile);
        const acc = new Matrix4();
        origins.forEach((origin, i) => {
            acc.multiply(origin).multiply(new Matrix4().makeRotationZ(q[i]));
            const e = acc.elements;
            assert.ok(Math.hypot(...chain[i + 1].p.map((v, j) => v - e[12 + j])) < 1e-5);
            const rotation = [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]];
            assert.ok(chain[i + 1].R.every((v, j) => Math.abs(v - rotation[j]) < 2e-5));
        });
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
