import assert from "node:assert/strict";
import test from "node:test";

import { teleopCommand } from "./teleopCommand.ts";

test("teach and takeover use the canonical robot teleop capability", () => {
    assert.deepEqual(
        [teleopCommand(true, "absolute", ["x", "yaw"], "pose"), teleopCommand(false, "delta", ["x"], "pose")],
        [
            {
                capability: "robot/teleop",
                params: { enabled: true, mode: "absolute", follow_space: "pose", follow_axes: ["x", "yaw"] },
            },
            { capability: "robot/teleop", params: { enabled: false, mode: "delta" } },
        ]
    );
});
