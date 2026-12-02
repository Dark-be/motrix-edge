import assert from "node:assert/strict";
import { readdirSync, readFileSync } from "node:fs";
import test from "node:test";
import { parse } from "yaml";

import { parsePolicyImport } from "./configImport.ts";

const policies = [
    {
        type: "lerobot-act",
        class: "Client",
        module: "client",
        config_items: [
            { key: "host", label: "Host", type: "text", required: true },
            { key: "output_arms", label: "Arms", type: "string_list" },
            { key: "output_offsets", label: "Offsets", type: "output_offsets" },
            { key: "jpeg_quality", label: "JPEG", type: "int", min: 1, max: 100 },
            { key: "encoding", label: "Encoding", type: "text", options: ["raw", "jpeg"] },
            { key: "rtc", label: "RTC", type: "rtc", required: true },
        ],
    },
];

test("output offsets import preserves arm and segment structure", () => {
    const result = parsePolicyImport(
        "policy:\n  type: lerobot-act\n  output_offsets:\n    right:\n      gripper: [0.5]\n",
        policies
    );
    assert.deepEqual(JSON.parse(result.draft.output_offsets), { right: { gripper: [0.5] } });
    for (const value of ["{right: {gripper: [true]}}", "{right: {pose_local: [1]}}", "{right: {pose_delta: [1]}}"]) {
        assert.throws(() => parsePolicyImport(`type: lerobot-act\noutput_offsets: ${value}`, policies), /偏置向量/);
    }
});

test("policy import includes RTC in the same policy draft", () => {
    assert.deepEqual(
        parsePolicyImport(
            `policy:\n  type: lerobot-act\n  host: host\n  output_arms: [right]\n  encoding: jpeg\n  jpeg_quality: 95\n  rtc:\n    enabled: true\n    action_horizon: 7\n    prefix_len: 0\n    execution_horizon: 7\n    suffix_len: 0\n    aggregate_fn: weighted_average\n`,
            policies
        ),
        {
            policyType: "lerobot-act",
            draft: {
                host: "host",
                output_arms: '["right"]',
                encoding: "jpeg",
                jpeg_quality: "95",
                rtc: JSON.stringify({
                    enabled: true,
                    action_horizon: 7,
                    prefix_len: 0,
                    execution_horizon: 7,
                    suffix_len: 0,
                    aggregate_fn: "weighted_average",
                }),
            },
        }
    );
});

test("policy import rejects unknown keys instead of silently dropping them", () => {
    assert.throws(() => parsePolicyImport("type: lerobot-act\nunknown: value", policies), /不支持配置项.*unknown/);
});

test("every checked-in preset has metadata and is accepted as one policy config", () => {
    const presetDir = new URL("../../src/motrix_edge/config/policy/", import.meta.url);
    const common = [
        { key: "infer_freq", label: "Frequency", type: "float" },
        { key: "warmup_required", label: "Warmup", type: "bool" },
        { key: "output_layout", label: "Action", type: "text" },
        { key: "output_arms", label: "Arms", type: "string_list" },
        { key: "rtc", label: "RTC", type: "rtc", required: true },
    ];
    const configItems = {
        "lerobot-remote": [
            ...common,
            ...["endpoint", "deployment", "semantics", "observation_layout", "mode", "chunk_merge", "encoding"].map(
                (key) => ({ key, label: key, type: "text" })
            ),
            { key: "jpeg_quality", label: "Quality", type: "int" },
        ],
        openpi: [
            { key: "host", label: "Host", type: "text" },
            { key: "port", label: "Port", type: "int" },
            ...common,
            { key: "prompt", label: "Prompt", type: "text" },
            { key: "image_size", label: "Image size", type: "int" },
        ],
        "lerobot-act": [
            { key: "host", label: "Host", type: "text" },
            { key: "port", label: "Port", type: "int" },
            ...common,
            { key: "pretrained_name_or_path", label: "Model", type: "text" },
            { key: "device", label: "Device", type: "text" },
            { key: "actions_per_chunk", label: "Chunk", type: "int" },
            { key: "image_size", label: "Image size", type: "int" },
        ],
    };
    const policyRefs = Object.entries(configItems).map(([type, items]) => ({
        type,
        class: "Client",
        module: "client",
        config_items: items,
    }));
    const ids = new Set();
    const files = readdirSync(presetDir).filter((name) => name.endsWith(".yml"));
    assert.equal(files.length, 3);

    for (const file of files) {
        const source = readFileSync(new URL(file, presetDir), "utf8");
        const document = parse(source);
        assert.equal(typeof document.preset.id, "string");
        assert.equal(typeof document.preset.label, "string");
        assert.ok(!ids.has(document.preset.id), `duplicate preset id ${document.preset.id}`);
        ids.add(document.preset.id);

        const parsed = parsePolicyImport(source, policyRefs);
        assert.equal(parsed.policyType, document.policy.type);
        assert.equal(typeof parsed.draft.output_layout, "string");
        if (parsed.policyType === "lerobot-remote") {
            assert.equal(document.policy.endpoint, "tcp/127.0.0.1:7447");
            assert.equal(document.policy.deployment, undefined);
            assert.equal(document.policy.semantics, undefined);
            continue;
        }
        assert.deepEqual(JSON.parse(parsed.draft.output_arms), document.policy.output_arms);
        const rtc = JSON.parse(parsed.draft.rtc);
        assert.equal(rtc.enabled, true);
        assert.equal(rtc.prefix_len + rtc.execution_horizon + rtc.suffix_len, rtc.action_horizon);
    }
});

test("default three-button preset uses current ACT pose dispatch", () => {
    const preset = parse(
        readFileSync(new URL("../../src/motrix_edge/config/policy/lerobot-act-default.yml", import.meta.url), "utf8")
    ).policy;
    assert.equal(preset.infer_freq, 0.4);
    assert.equal(preset.host, "172.29.17.45");
    assert.equal(preset.port, 7448);
    assert.equal(preset.pretrained_name_or_path, "akt-press-three-buttons-v4-first-frame-openloop10-30k");
    assert.equal(preset.output_layout, "pose+gripper");
    assert.deepEqual(preset.output_arms, ["right"]);
    assert.deepEqual(preset.rtc, {
        enabled: true,
        action_horizon: 10,
        prefix_len: 0,
        execution_horizon: 10,
        suffix_len: 0,
        aggregate_fn: "weighted_average",
    });
});

test("OpenPI preset has the concise display name", () => {
    const root = parse(
        readFileSync(new URL("../../src/motrix_edge/config/policy/openpi-default.yml", import.meta.url), "utf8")
    );
    assert.equal(root.preset.label, "openpi default");
});
