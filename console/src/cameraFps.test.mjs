import assert from "node:assert/strict";
import test from "node:test";

import { cameraFpsSummary } from "./cameraFps.ts";

test("camera FPS summary uses measured reads and exposes configured targets as details", () => {
    assert.deepEqual(
        cameraFpsSummary({
            cameras: {
                head: { stream_hz: 30, read_hz: 30, measured_hz: 29.54 },
                wrist: { stream_hz: 30, read_hz: 20, measured_hz: 19.96 },
            },
        }),
        {
            value: "20.0–29.5Hz",
            title: "head: stream 30.0Hz / read 30.0Hz / measured 29.5Hz\nwrist: stream 30.0Hz / read 20.0Hz / measured 20.0Hz",
        }
    );
});

test("camera FPS summary does not replace a missing measurement with a target rate", () => {
    assert.deepEqual(cameraFpsSummary({ cameras: { head: { stream_hz: 30, read_hz: 30 } } }), {
        value: "—",
        title: "head: stream 30.0Hz / read 30.0Hz / measured —",
    });
});
