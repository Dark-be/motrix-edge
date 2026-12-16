"""Robot-owned recording selects explicit component observations without arm assumptions."""

import json
import time
from pathlib import Path

from robot.assembly import Component, Observation
from robot.assembly_config import build_assembly


class Base(Component):
    OBSERVATIONS = (Observation("map_pose", frame_id="map"),)

    def __init__(self, name, config):
        pass

    def read(self, observation):
        return {"frame_id": "map", "x": 1.0, "y": 2.0, "yaw": 0.0}


def make_robot(path):
    return build_assembly(
        {
            "name": "base-only",
            "controllers": {"base": {"driver": "fake"}},
            "recording": {
                "save_dir": str(path),
                "streams": [{"component": "base", "observation": "map_pose", "hz": 50}],
            },
        },
        factories={"fake": Base},
    )


def test_explicit_base_observation_recording(tmp_path):
    robot = make_robot(tmp_path)
    assert robot.manifest()["recording"] is True
    robot.connect()
    robot.recording_start({"operator": "demo"})
    time.sleep(0.06)
    result = robot.recording_end()
    path = Path(result["path"])
    assert result["samples"][0] >= 1
    assert result["errors"] == []
    assert json.loads((path / "meta.json").read_text())["meta"] == {"operator": "demo"}
    events = [json.loads(line) for line in (path / "stream-0.jsonl").read_text().splitlines()]
    assert events[0]["value"]["frame_id"] == "map"
    robot.disconnect()


def test_cancel_removes_partial_episode(tmp_path):
    robot = make_robot(tmp_path)
    robot.connect()
    robot.recording_start({})
    robot.recording_cancel()
    assert list(tmp_path.glob("episode-*")) == []
    robot.disconnect()
