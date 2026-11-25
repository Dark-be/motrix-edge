# Confidential Information of Motphys. Not for disclosure or distribution without Motphys's prior
# written consent.
#
# This software contains code, techniques and know-how which is confidential and proprietary to
# Motphys.
#
# Product and Trade Secret source code contains trade secrets of Motphys.
#
# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# This software belongs to the Intellectual Property of Motphys. Use of this software is subject to
# the terms and conditions in the license file accompanying. You may not use this software except
# in compliance with the license file.

"""Asynchronous multi-stream admission, draining, cancellation and failure isolation."""

import json
import threading
import time
from collections import deque
from pathlib import Path

import collector.mcap_collector as collector_module
import cv2
import mcap_ros2.writer as mcap_writer
import numpy as np
import pytest
import streams.recording as recording_module
from collector.mcap_collector import ActMcapCollector
from mcap_ros2.reader import read_ros2_messages
from streams.recording import MultiStreamRecorder
from utils.recording_contract import recording_real_array


class Collector:
    def __init__(self, directory: Path):
        self.save_dir = directory
        self.meta = {}
        self.calls = []
        self.block_state = None
        self.block_images = None
        self.state_started = threading.Event()
        self.image_started = threading.Event()
        self.cancel_started = threading.Event()
        self.fail_images = False
        self.block_cancel = None

    def start(self):
        self.calls.append("start")

    def collect_state(self, payload):
        self.calls.append(("state", payload))
        self.state_started.set()
        if self.block_state is not None:
            self.block_state.wait(2)

    def collect_images(self, payload):
        if self.fail_images:
            raise OSError("disk failed")
        self.calls.append(("image", payload))
        self.image_started.set()
        if self.block_images is not None:
            self.block_images.wait(2)

    def set_meta(self, payload):
        self.meta.update(payload)
        self.calls.append(("meta", payload))

    def finish(self):
        self.calls.append("finish")

    def cancel(self):
        self.calls.append("cancel")
        self.cancel_started.set()
        if self.block_cancel is not None:
            self.block_cancel.wait(2)


class LegacyCollector:
    """Old collector contract: one complete observation per collect() call."""

    def __init__(self, directory: Path):
        self.save_dir = directory
        self.meta = {}
        self.calls = []

    def start(self):
        self.calls.append("start")

    def collect(self, payload):
        self.calls.append(("collect", payload))

    def set_meta(self, payload):
        self.meta.update(payload)

    def finish(self):
        self.calls.append("finish")

    def cancel(self):
        self.calls.append("cancel")


class ProgressCollector(Collector):
    def __init__(self, directory: Path):
        self._metadata = {"frames": 0}
        super().__init__(directory)
        self.meta = {"frames": 0}

    @property
    def meta(self):
        return dict(self._metadata)

    @meta.setter
    def meta(self, value):
        self._metadata = dict(value)

    def collect_state(self, payload):
        super().collect_state(payload)
        self._metadata["frames"] += 1

    def set_meta(self, payload):
        self._metadata.update(payload)
        self.calls.append(("meta", payload))


def _wait_until(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


def _capture_exception(operation, target):
    try:
        operation()
    except Exception as exc:  # noqa: BLE001 test helper captures background-thread failures
        target.append(exc)


def test_finish_drains_independent_streams_and_records_summary(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 4, "image:head": 4})

    recorder.start()
    assert recorder.publish_state({"seq": 1}, admission=recorder.admission())
    assert recorder.publish_image({"camera": "head"}, name="head", admission=recorder.admission())
    recorder.set_meta({"operator": "tester"})
    summary = recorder.finish()

    assert ("state", {"seq": 1}) in collector.calls
    assert ("image", {"camera": "head"}) in collector.calls
    assert collector.calls[-1] == "finish"
    assert collector.meta["operator"] == "tester"
    assert collector.meta["recording"]["accepted"] == {
        "state": 1,
        "image:head": 1,
        "meta": 1,
    }
    assert summary["accepted"] == {"state": 1, "image:head": 1, "meta": 1}
    assert summary["dropped"] == {}
    assert collector.meta["recording"] == summary
    assert recorder.status()["phase"] == "completed"


def test_empty_metadata_update_is_a_noop(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    recorder.start()
    recorder.set_meta({})
    recorder.set_meta(None)
    summary = recorder.finish()

    assert summary["accepted"] == {}
    assert ("meta", {}) not in collector.calls


def test_named_image_stream_drains_image_observation(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1, "image:head": 1})
    observation = {"observations/images/head": b"head"}

    recorder.start()
    assert recorder.publish_image(observation, name="head", admission=recorder.admission())
    summary = recorder.finish()

    assert ("image", observation) in collector.calls
    assert summary["accepted"] == {"image:head": 1}


def test_full_stream_queue_drops_without_blocking_producer(tmp_path):
    collector = Collector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 2, "image:head": 2})
    recorder.start()

    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)
    assert recorder.publish_state({"seq": 1}, admission=recorder.admission())
    assert recorder.publish_state({"seq": 2}, admission=recorder.admission())
    assert not recorder.publish_state({"seq": 3}, admission=recorder.admission())

    collector.block_state.set()
    summary = recorder.finish()

    assert summary["accepted"]["state"] == 3
    assert summary["dropped"]["state"] == 1
    assert summary["data_loss"] is True


def test_active_and_source_drop_diagnostics_follow_episode_admission(tmp_path):
    recorder = MultiStreamRecorder(Collector(tmp_path), capacities={"state": 2})

    assert recorder.active is False
    assert recorder.record_source_drop("state", admission=recorder.admission()) is False

    recorder.start()
    assert recorder.active is True
    assert recorder.record_source_drop("state", admission=recorder.admission()) is True
    with pytest.raises(KeyError, match="unknown recording stream"):
        recorder.record_source_drop("image:head", admission=recorder.admission())
    summary = recorder.finish()

    assert recorder.active is False
    assert summary["dropped"] == {"state_source_error": 1}
    assert summary["data_loss"] is True


def test_publish_started_in_previous_episode_cannot_enter_next_episode(tmp_path, monkeypatch):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    copy_started = threading.Event()
    release_copy = threading.Event()
    real_deepcopy = recording_module.copy.deepcopy

    def blocking_deepcopy(value):
        if value == {"seq": "previous"}:
            copy_started.set()
            release_copy.wait(2)
        return real_deepcopy(value)

    recorder.start()
    monkeypatch.setattr(recording_module.copy, "deepcopy", blocking_deepcopy)
    accepted = []
    publish_thread = threading.Thread(
        target=lambda: accepted.append(recorder.publish_state({"seq": "previous"}, admission=recorder.admission()))
    )
    publish_thread.start()
    assert copy_started.wait(1)

    recorder.finish()
    recorder.start()
    release_copy.set()
    publish_thread.join(1)
    summary = recorder.finish()

    assert accepted == [False]
    assert summary["accepted"] == {}
    assert ("state", {"seq": "previous"}) not in collector.calls


def test_old_attempt_cannot_publish_or_report_source_loss_in_next_episode(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 2, "image:head": 2})

    recorder.start()
    old = recorder.admission()
    recorder.finish()
    recorder.start()
    current = recorder.admission()

    assert old is not current
    assert recorder.publish_state({"seq": "idle"}, admission=None) is False
    assert recorder.record_source_drop("state", admission=None) is False
    assert recorder.publish_state({"seq": "old"}, admission=old) is False
    assert recorder.publish_image({"camera": "head"}, name="head", admission=old) is False
    assert recorder.record_source_drop("state", admission=old) is False
    assert recorder.record_source_drop("image:head", admission=old) is False
    assert recorder.publish_state({"seq": "new"}, admission=current) is True
    assert recorder.record_source_drop("image:head", admission=current) is True
    summary = recorder.finish()

    assert summary["accepted"] == {"state": 1}
    assert summary["dropped"] == {"image:head_source_error": 1}
    assert ("state", {"seq": "old"}) not in collector.calls


def test_old_copy_failure_does_not_count_against_next_episode(tmp_path):
    class BlockingBadCopy:
        def __deepcopy__(self, _memo):
            copy_started.set()
            assert release_copy.wait(2)
            raise OSError("copy failed")

    copy_started = threading.Event()
    release_copy = threading.Event()
    recorder = MultiStreamRecorder(Collector(tmp_path), capacities={"state": 2})
    recorder.start()
    old = recorder.admission()
    errors = []
    thread = threading.Thread(
        target=lambda: _capture_exception(
            lambda: recorder.publish_state({"bad": BlockingBadCopy()}, admission=old), errors
        )
    )
    thread.start()
    assert copy_started.wait(1)
    recorder.finish()
    recorder.start()
    release_copy.set()
    thread.join(1)
    summary = recorder.finish()

    assert len(errors) == 1 and isinstance(errors[0], OSError)
    assert summary["dropped"] == {}
    assert summary["accepted"] == {}


@pytest.mark.parametrize("key", sorted(ActMcapCollector.SYSTEM_META_KEYS))
def test_capture_sync_rejects_every_collector_owned_field(tmp_path, key):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    for phase in ("idle", "active", "restarted"):
        if phase in ("active", "restarted"):
            recorder.start()
        with pytest.raises(ValueError, match="capture sync cannot set system metadata"):
            recorder.try_set_meta({key: "spoofed"})
        if phase in ("active", "restarted"):
            recorder.cancel()

    assert key not in collector._pending
    with pytest.raises(ValueError, match="capture sync cannot set system metadata"):
        collector.set_meta({key: "spoofed"})


def test_capture_sync_preserves_business_and_custom_fields_in_status_and_json(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    payload = {"operator": " tester， second ", "task_name": "pick", "description": "trial", "custom": {"site": "lab"}}

    recorder.set_meta(payload)
    assert recorder.meta["operator"] == "tester,second"
    recorder.start()
    assert recorder.try_set_meta({"task_name": "place"}) is True
    assert recorder.publish_state(
        {"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0},
        admission=recorder.admission(),
    )
    summary = recorder.finish()
    metadata = json.loads(next(tmp_path.glob("*.json")).read_text(encoding="utf-8"))

    assert recorder.meta["operator"] == metadata["task"]["operator"] == "tester,second"
    assert recorder.meta["task_name"] == metadata["task"]["task_name"] == "place"
    assert recorder.meta["description"] == metadata["task"]["description"] == "trial"
    assert recorder.meta["custom"] == metadata["task"]["custom"] == {"site": "lab"}
    assert recorder.meta["recording"] == summary


def test_capture_sync_rejects_nan_during_recording_without_losing_episode(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    recorder.set_meta({"operator": "tester", "task_name": "pick"})
    recorder.start()

    with pytest.raises(ValueError, match="Out of range float values"):
        recorder.set_meta({"description": float("nan")})
    assert recorder.publish_state(
        {"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0},
        admission=recorder.admission(),
    )
    recorder.finish()

    assert len(list(tmp_path.glob("*.mcap"))) == 1
    assert json.loads(next(tmp_path.glob("*.json")).read_text(encoding="utf-8"))["task"] == {
        "operator": "tester",
        "task_name": "pick",
    }


def test_capture_sync_conflict_is_rejected_while_writer_seals(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    entered = threading.Event()
    release = threading.Event()
    real_finish = collector.finish

    def blocked_finish():
        entered.set()
        assert release.wait(2)
        return real_finish()

    monkeypatch.setattr(collector, "finish", blocked_finish)
    recorder.start()
    recorder.finish(wait=False)
    try:
        assert entered.wait(1)
        with pytest.raises(ValueError, match="recording"):
            recorder.try_set_meta({"recording": {"data_loss": False}})
        assert recorder.try_set_meta({"task_name": "next"}) is False
    finally:
        release.set()
    assert _wait_until(lambda: not recorder.settling)
    recorder.set_meta({"task_name": "next"})
    assert recorder.meta["task_name"] == "next"


def test_cancel_discards_queued_events_and_calls_backend_cancel(tmp_path):
    collector = Collector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 4, "image:head": 4})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)
    assert recorder.publish_image({"camera": "head"}, name="head", admission=recorder.admission())

    result = []
    stop_thread = threading.Thread(target=lambda: result.append(recorder.cancel()))
    stop_thread.start()
    assert _wait_until(lambda: recorder.status()["phase"] == "cancelling")
    collector.block_state.set()
    stop_thread.join(2)
    summary = result[0]

    assert "cancel" in collector.calls
    assert "finish" not in collector.calls
    assert ("image", {"camera": "head"}) not in collector.calls
    assert summary["cancelled"] is True
    assert summary["dropped"]["image:head_cancelled"] == 1
    assert recorder.status()["phase"] == "cancelled"


def test_first_seal_intent_wins_when_cancel_and_finish_race(tmp_path):
    collector = Collector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)

    cancel_thread = threading.Thread(target=recorder.cancel)
    cancel_thread.start()
    assert _wait_until(lambda: recorder.status()["phase"] == "cancelling")
    finish_thread = threading.Thread(target=recorder.finish)
    finish_thread.start()
    collector.block_state.set()
    cancel_thread.join(2)
    finish_thread.join(2)

    assert "cancel" in collector.calls
    assert "finish" not in collector.calls
    assert recorder.status()["last_summary"]["cancelled"] is True


def test_writer_failure_is_contained_and_reported(tmp_path):
    collector = Collector(tmp_path)
    collector.fail_images = True
    recorder = MultiStreamRecorder(collector, capacities={"state": 4, "image:head": 4})
    recorder.start()
    assert recorder.publish_image({"camera": "head"}, name="head", admission=recorder.admission())

    summary = recorder.finish()

    assert summary["errors"] == ["OSError: disk failed"]
    assert summary["data_loss"] is True
    assert summary["dropped"] == {"image:head_writer_error": 1}
    assert recorder.status()["phase"] == "failed"
    assert "cancel" in collector.calls


def test_writer_failure_closes_admission_before_slow_cleanup(tmp_path):
    collector = Collector(tmp_path)
    collector.fail_images = True
    collector.block_cancel = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 2, "image:head": 2})
    recorder.start()
    assert recorder.publish_image({"camera": "head"}, name="head", admission=recorder.admission())
    assert collector.cancel_started.wait(1)

    assert recorder.publish_state({"seq": 1}, admission=recorder.admission()) is False
    status = recorder.status()
    assert status["phase"] == "failed"
    assert status["error"] == "OSError: disk failed"
    assert status["queue_depth"] == {"state": 0, "image:head": 0}

    collector.block_cancel.set()
    assert _wait_until(lambda: recorder.status()["phase"] == "failed")


def test_writer_failure_persists_queued_capture_metadata(tmp_path):
    collector = Collector(tmp_path)
    collector.fail_images = True
    recorder = MultiStreamRecorder(collector, capacities={"state": 2, "image:head": 2})
    recorder.start()
    recorder.set_meta({"operator": "next-episode"})
    assert recorder.publish_image({"camera": "head"}, name="head", admission=recorder.admission())

    assert _wait_until(lambda: recorder.status()["phase"] == "failed")

    assert collector.meta["operator"] == "next-episode"
    assert recorder.status()["last_summary"]["data_loss"] is True


def test_metadata_after_seal_waits_for_writer_and_applies_to_next_episode(tmp_path):
    collector = Collector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)

    finish_thread = threading.Thread(target=recorder.finish)
    finish_thread.start()
    assert _wait_until(lambda: recorder.status()["phase"] == "finalizing")
    meta_thread = threading.Thread(target=lambda: recorder.set_meta({"operator": "next"}))
    meta_thread.start()

    assert meta_thread.is_alive()
    collector.block_state.set()
    finish_thread.join(2)
    meta_thread.join(2)

    assert collector.calls[-2:] == ["finish", ("meta", {"operator": "next"})]


def test_try_set_meta_does_not_wait_for_sealed_writer(tmp_path):
    collector = Collector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)
    recorder.finish(wait=False)
    assert _wait_until(lambda: recorder.settling)

    started = time.monotonic()
    accepted = recorder.try_set_meta({"operator": "next"})

    assert accepted is False
    assert time.monotonic() - started < 0.1
    collector.block_state.set()
    assert _wait_until(lambda: not recorder.settling)
    recorder.set_meta({"operator": "next"})
    assert collector.meta["operator"] == "next"


def test_cancel_persists_queued_capture_metadata(tmp_path):
    collector = Collector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)
    recorder.set_meta({"task_name": "keep-for-next"})

    cancel_thread = threading.Thread(target=recorder.cancel)
    cancel_thread.start()
    collector.block_state.set()
    cancel_thread.join(2)

    assert collector.meta["task_name"] == "keep-for-next"
    assert recorder.status()["last_summary"]["dropped"].get("meta_cancelled") is None


def test_metadata_rechecks_episode_after_waiting_for_previous_writer(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    join_entered = threading.Event()
    release_join = threading.Event()
    join_timeouts = []

    class CompletedWriter:
        def join(self, _timeout=None):
            join_timeouts.append(_timeout)
            join_entered.set()
            release_join.wait(1)

        @staticmethod
        def is_alive():
            return False

    # Model set_meta() observing a just-sealed writer. While it waits for that writer, the next
    # episode is allowed to start; metadata must then enter the new episode's writer queue.
    recorder._thread = CompletedWriter()
    meta_thread = threading.Thread(target=lambda: recorder.set_meta({"operator": "next"}))
    meta_thread.start()
    assert join_entered.wait(1)

    recorder.start()
    release_join.set()
    meta_thread.join(1)
    assert not meta_thread.is_alive()
    summary = recorder.finish()

    assert summary["accepted"] == {"meta": 1}
    assert join_timeouts == [None]
    assert ("meta", {"operator": "next"}) in collector.calls
    assert collector.calls.index(("meta", {"operator": "next"})) < collector.calls.index("finish")


def test_startup_snapshot_discards_older_queued_metadata_versions(tmp_path, monkeypatch):
    class FailNinthMetadataWriteCollector(Collector):
        def __init__(self, directory):
            super().__init__(directory)
            self.meta_calls = 0

        def set_meta(self, payload):
            self.meta_calls += 1
            super().set_meta(payload)
            if self.meta_calls == 9:
                raise OSError("stale metadata write")

    collector = FailNinthMetadataWriteCollector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    run_started = threading.Event()
    release_run = threading.Event()
    original_run = recorder._run

    def gated_run(*args):
        run_started.set()
        release_run.wait(1)
        original_run(*args)

    monkeypatch.setattr(recorder, "_run", gated_run)
    start_errors = []
    start_thread = threading.Thread(target=lambda: _capture_exception(recorder.start, start_errors))
    start_thread.start()
    assert run_started.wait(1)
    for _ in range(8):
        recorder.set_meta({"task_name": "A"})
    recorder.set_meta({"task_name": "B"})

    release_run.set()
    start_thread.join(1)
    assert not start_thread.is_alive()
    summary = recorder.finish()

    assert start_errors == []
    assert collector.meta["task_name"] == "B"
    assert collector.meta_calls == 2  # startup snapshot + final recording summary
    assert summary["errors"] == []


def test_writer_failure_replays_latest_same_value_metadata_update(tmp_path):
    class BlockingMetadataCollector(Collector):
        def __init__(self, directory):
            super().__init__(directory)
            self.eighth_meta_started = threading.Event()
            self.release_eighth_meta = threading.Event()
            self.meta_calls = 0

        def set_meta(self, payload):
            super().set_meta(payload)
            self.meta_calls += 1
            if self.meta_calls == 8:
                self.eighth_meta_started.set()
                self.release_eighth_meta.wait(1)

    collector = BlockingMetadataCollector(tmp_path)
    collector.block_state = threading.Event()
    collector.fail_images = True
    recorder = MultiStreamRecorder(collector, capacities={"state": 1, "image:head": 1})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)
    recorder.set_meta({"task_name": "A"})
    for _ in range(7):
        recorder.set_meta({"task_name": "B"})
    recorder.set_meta({"task_name": "A"})

    collector.block_state.set()
    assert collector.eighth_meta_started.wait(1)
    assert recorder.publish_image({"camera": "head"}, name="head", admission=recorder.admission())
    collector.release_eighth_meta.set()
    assert _wait_until(lambda: recorder.status()["phase"] == "failed")

    assert collector.meta["task_name"] == "A"


def test_idle_metadata_supersedes_stale_retry_value_for_same_field(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    recorder._pending_meta = {"task_name": "stale", "operator": "retry-later"}

    recorder.set_meta({"task_name": "current"})
    recorder.start()
    recorder.finish()

    assert collector.meta["task_name"] == "current"
    assert collector.meta["operator"] == "retry-later"


def test_backend_snapshot_keeps_newer_pending_metadata(tmp_path):
    recorder = MultiStreamRecorder(Collector(tmp_path), capacities={"state": 1})
    with recorder._lock:
        recorder._pending_meta = {"task_name": "new"}
        recorder._merge_meta_snapshot_locked({"task_name": "old", "frames": 1})

    assert recorder.meta == {"task_name": "new", "frames": 1}


def test_persisted_metadata_does_not_hide_newer_pending_value(tmp_path):
    class BlockingSecondMetadataCollector(Collector):
        def __init__(self, directory):
            super().__init__(directory)
            self.meta_writes = 0
            self.second_meta_started = threading.Event()
            self.release_second_meta = threading.Event()

        def set_meta(self, payload):
            self.meta_writes += 1
            if self.meta_writes == 2:
                self.second_meta_started.set()
                self.release_second_meta.wait(1)
            super().set_meta(payload)

    collector = BlockingSecondMetadataCollector(tmp_path)
    collector.block_state = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    recorder.start()
    assert recorder.publish_state({"seq": 0}, admission=recorder.admission())
    assert collector.state_started.wait(1)
    recorder.set_meta({"task_name": "old"})
    recorder.set_meta({"task_name": "new"})

    collector.block_state.set()
    assert collector.second_meta_started.wait(1)

    assert recorder.meta["task_name"] == "new"

    collector.release_second_meta.set()
    recorder.finish()
    assert collector.meta["task_name"] == "new"


def test_each_camera_has_its_own_admission_capacity(tmp_path):
    collector = Collector(tmp_path)
    collector.block_images = threading.Event()
    recorder = MultiStreamRecorder(
        collector,
        capacities={"state": 2, "image:head": 2, "image:wrist": 1},
    )
    recorder.start()

    assert recorder.publish_image({"camera": "head", "seq": 0}, name="head", admission=recorder.admission())
    assert collector.image_started.wait(1)
    assert recorder.publish_image({"camera": "head", "seq": 1}, name="head", admission=recorder.admission())
    assert recorder.publish_image({"camera": "head", "seq": 2}, name="head", admission=recorder.admission())
    assert not recorder.publish_image({"camera": "head", "seq": 3}, name="head", admission=recorder.admission())
    assert recorder.publish_image({"camera": "wrist", "seq": 0}, name="wrist", admission=recorder.admission())

    collector.block_images.set()
    summary = recorder.finish()

    assert summary["accepted"]["image:head"] == 3
    assert summary["accepted"]["image:wrist"] == 1
    assert summary["dropped"] == {"image:head": 1}


def test_status_queue_capacity_and_depth_cover_only_sensor_streams(tmp_path):
    recorder = MultiStreamRecorder(Collector(tmp_path), capacities={"state": 2, "image:head": 3})

    status = recorder.status()

    assert status["queue_capacity"] == {"state": 2, "image:head": 3}
    assert status["queue_depth"] == {"state": 0, "image:head": 0}


def test_qpos_and_action_are_admitted_as_one_state_event(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})
    payload = {"observations/qpos": [1.0], "action": [2.0]}

    recorder.start()
    assert recorder.publish_state(payload, admission=recorder.admission())
    summary = recorder.finish()

    assert ("state", payload) in collector.calls
    assert summary["accepted"] == {"state": 1}


def test_recorder_rejects_legacy_collect_only_backend(tmp_path):
    with pytest.raises(ValueError, match="both collect_state.*collect_images"):
        MultiStreamRecorder(LegacyCollector(tmp_path), capacities={"state": 2})


@pytest.mark.parametrize("kind", ["meta", "image", "image:", "images", "other"])
def test_recorder_rejects_unknown_capacity_streams(tmp_path, kind):
    with pytest.raises(ValueError, match="unknown recording stream"):
        MultiStreamRecorder(Collector(tmp_path), capacities={"state": 2, kind: 1})


@pytest.mark.parametrize("capacities", [{}, {"state": 0}, {"state": -1}, {"state": True}])
def test_recorder_rejects_missing_or_invalid_state_capacity(tmp_path, capacities):
    with pytest.raises(ValueError, match="state queue|positive integer"):
        MultiStreamRecorder(Collector(tmp_path), capacities=capacities)


def test_recorder_rejects_partial_split_collector_contract(tmp_path):
    collector = Collector(tmp_path)
    collector.collect_images = None

    with pytest.raises(ValueError, match="both collect_state.*collect_images"):
        MultiStreamRecorder(collector, capacities={"state": 1})


def test_publish_rejects_unconfigured_image_stream(tmp_path):
    recorder = MultiStreamRecorder(Collector(tmp_path), capacities={"state": 1, "image:head": 1})
    recorder.start()

    with pytest.raises(KeyError, match="image:wrist"):
        recorder.publish_image({"camera": "wrist"}, name="wrist", admission=recorder.admission())

    recorder.cancel()


def test_recorder_uses_the_production_mcap_backend_contract(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path), "jpeg_quality": 90})
    control = {
        "left": {
            "mode": "mit+gravity",
            "ctrl_mode": "mit",
            "role": "follower",
            "gravity": {
                "active": True,
                "alpha": 1.0,
                "limit_nm": 16.0,
                "params": "gravity/piper_6dof.json",
                "placeholder": False,
            },
            "mit_profile": "default",
            "mit_params": [
                {"vel_ref": 0.0, "kp": 6.0, "kd": 0.8, "t_ref": 0.0},
                {"vel_ref": 0.0, "kp": 4.0, "kd": 1.0, "t_ref": 0.0},
                {"vel_ref": 0.0, "kp": 6.0, "kd": 0.9, "t_ref": 0.0},
                {"vel_ref": 0.0, "kp": 3.0, "kd": 0.5, "t_ref": 0.0},
                {"vel_ref": 0.0, "kp": 3.0, "kd": 0.5, "t_ref": 0.0},
                {"vel_ref": 0.0, "kp": 2.0, "kd": 0.4, "t_ref": 0.0},
            ],
        }
    }
    collector.set_control_layout({"arms": control})
    camera_names = ("cam_head", "cam_left_wrist", "cam_right_wrist")
    recorder = MultiStreamRecorder(
        collector,
        capacities={"state": 2, **{f"image:{name}": 2 for name in camera_names}},
    )
    state = {
        "observations/qpos": np.asarray([1.0]),
        "action": np.asarray([2.0]),
        "timestamp": 1.0,
    }

    recorder.start()
    assert recorder.publish_state(state, admission=recorder.admission())
    for name in camera_names:
        assert recorder.publish_image(
            {f"observations/images/{name}": np.zeros((480, 640, 3), dtype=np.uint8), "timestamp": 1.0},
            name=name,
            admission=recorder.admission(),
        )
    summary = recorder.finish()

    mcap_files = list(tmp_path.glob("*.mcap"))
    json_files = list(tmp_path.glob("*.json"))
    assert len(mcap_files) == 1
    assert len(json_files) == 1
    assert summary["accepted"] == {"state": 1, **{f"image:{name}": 1 for name in camera_names}}
    metadata = json.loads(json_files[0].read_text(encoding="utf-8"))
    assert metadata["schema_version"] == 1
    assert metadata["dropped"] == {}
    assert metadata["control"] == control
    messages = list(read_ros2_messages(mcap_files[0]))
    state_messages = {
        message.channel.topic: message
        for message in messages
        if message.channel.topic in {"observations/qpos", "action"}
    }
    assert set(state_messages) == {"observations/qpos", "action"}
    assert state_messages["observations/qpos"].sequence_count == state_messages["action"].sequence_count
    assert state_messages["observations/qpos"].log_time_ns == state_messages["action"].log_time_ns
    assert {message.channel.topic for message in messages} == {
        "observations/qpos",
        "action",
        *(f"observations/images/{name}" for name in camera_names),
    }
    image_messages = [message for message in messages if message.channel.topic.startswith("observations/images/")]
    assert len(image_messages) == 3
    for message in image_messages:
        decoded = cv2.imdecode(np.frombuffer(message.ros_msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        assert decoded.shape == (480, 640, 3)


def test_mcap_records_motor_telemetry_with_state_time_and_layout(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    signal_layouts = {
        topic: {"space": space, "unit": unit, "dims": [{"index": 0, "arm": "left", "kind": space, "name": "j1"}]}
        for topic, space, unit in (
            ("observations/joint_velocity", "joint_velocity", "rad/s"),
            ("observations/torque", "joint_torque", "N·m"),
            ("observations/tau_ff", "joint_torque_feedforward", "N·m"),
        )
    }
    collector.set_state_layout(
        {
            "state_layout": "joint+gripper",
            "state_dims": [{"index": 0}],
            "action_layout": "joint+gripper",
            "action_dims": [{"index": 0}],
            "signal_layouts": signal_layouts,
        }
    )
    collector.start()
    stamp_ns = time.time_ns()
    collector.collect_state(
        {
            "observations/qpos": np.asarray([1.0]),
            "action": np.asarray([2.0]),
            "observations/joint_velocity": np.asarray([3.0]),
            "observations/torque": np.asarray([4.0]),
            "observations/tau_ff": np.asarray([5.0]),
            "timestamps_ns": {"observations/qpos": stamp_ns, "action": stamp_ns},
            "timestamp_metadata": {topic: {"capture_start_ns": stamp_ns} for topic in ("observations/qpos", "action")},
        }
    )
    path = collector.finish()

    messages = list(read_ros2_messages(path))
    assert {message.channel.topic for message in messages} == {
        "observations/qpos",
        "action",
        *signal_layouts,
    }
    assert {message.log_time_ns for message in messages} == {stamp_ns}
    assert {message.publish_time_ns for message in messages} == {stamp_ns}
    assert {message.sequence_count for message in messages} == {0}
    assert {message.channel.topic: list(message.ros_msg.data) for message in messages} == {
        "observations/qpos": [1.0],
        "action": [2.0],
        "observations/joint_velocity": [3.0],
        "observations/torque": [4.0],
        "observations/tau_ff": [5.0],
    }
    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["signal_layouts"] == signal_layouts


@pytest.mark.parametrize("layouts", [{}, {"signal_layouts": {}}])
def test_mcap_rejects_empty_telemetry_without_layout_before_writing(tmp_path, monkeypatch, layouts):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.set_state_layout(layouts)
    collector.start()
    writes = []
    monkeypatch.setattr(collector._writer, "write_message", lambda **kwargs: writes.append(kwargs))
    with pytest.raises(ValueError, match="non-empty declared layout"):
        collector.collect_state(
            {
                "observations/qpos": [1.0],
                "action": [2.0],
                "observations/joint_velocity": [],
                "observations/torque": [],
                "observations/tau_ff": [],
            }
        )
    assert writes == []
    collector.cancel()


def test_declared_telemetry_layout_does_not_imply_messages(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    layouts = {
        key: {"dims": [{"index": 0}]}
        for key in ("observations/joint_velocity", "observations/torque", "observations/tau_ff")
    }
    collector.set_state_layout({"signal_layouts": layouts})
    collector.start()
    collector.collect_state({"observations/qpos": [1.0], "action": [2.0]})
    path = collector.finish()
    assert {message.channel.topic for message in read_ros2_messages(path)} == {"observations/qpos", "action"}
    assert json.loads(path.with_suffix(".json").read_text())["signal_layouts"] == layouts


@pytest.mark.parametrize(
    "present_keys",
    [
        ("observations/joint_velocity",),
        ("observations/torque",),
        ("observations/tau_ff",),
        ("observations/joint_velocity", "observations/torque"),
        ("observations/joint_velocity", "observations/tau_ff"),
        ("observations/torque", "observations/tau_ff"),
    ],
)
def test_mcap_rejects_every_partial_motor_telemetry_group_before_writing(tmp_path, monkeypatch, present_keys):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    write_calls = []
    monkeypatch.setattr(collector._writer, "write_message", lambda **kwargs: write_calls.append(kwargs))
    observation = {
        "observations/qpos": np.asarray([1.0]),
        "action": np.asarray([2.0]),
        **{key: np.asarray([3.0]) for key in present_keys},
    }

    with pytest.raises(ValueError, match="motor telemetry must provide all three signals"):
        collector.collect_state(observation)

    assert write_calls == []
    assert collector.meta["frames"] == 0
    collector.cancel()


@pytest.mark.parametrize(
    ("signal", "message"),
    [
        (np.asarray([3.0]), "dim 1 != declared 2"),
        (np.asarray([3.0, np.nan]), "contains non-finite values"),
        (np.asarray([[3.0, 4.0]]), "must be a one-dimensional vector"),
        (np.asarray([complex(3, float("nan")), 4]), "must contain real values"),
        (np.asarray([3 + 2j, 4]), "must contain real values"),
        (np.asarray([True, False]), "must contain real values"),
        (np.asarray(["3", "4"]), "must contain real values"),
        (np.asarray([3, 4], dtype=object), "must contain real values"),
        ([True, 2.5], "must contain real values"),
        ((2.5, np.bool_(False)), "must contain real values"),
        (np.ma.array([3.0, 4.0], mask=[False, True]), "must contain real values"),
        ([3.0, np.ma.masked], "must contain real values"),
        (deque([True, 2.5]), "must contain real values"),
        (deque([3.0, 4.0]), "must contain real values"),
    ],
)
@pytest.mark.parametrize("key", ["observations/joint_velocity", "observations/torque", "observations/tau_ff"])
def test_mcap_rejects_invalid_motor_telemetry_before_writing(tmp_path, monkeypatch, signal, message, key):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.set_state_layout(
        {
            "signal_layouts": {
                key: {"dims": [{"index": 0}, {"index": 1}]}
                for key in (
                    "observations/joint_velocity",
                    "observations/torque",
                    "observations/tau_ff",
                )
            }
        }
    )
    collector.start()
    write_calls = []
    monkeypatch.setattr(collector._writer, "write_message", lambda **kwargs: write_calls.append(kwargs))

    with pytest.raises(ValueError, match=message):
        collector.collect_state(
            {
                "observations/qpos": np.asarray([1.0]),
                "action": np.asarray([2.0]),
                "observations/joint_velocity": np.asarray([3.0, 4.0]),
                "observations/torque": np.asarray([4.0, 5.0]),
                "observations/tau_ff": np.asarray([6.0, 7.0]),
                key: signal,
            }
        )

    assert write_calls == []
    assert collector.meta["frames"] == 0
    collector.cancel()


@pytest.mark.parametrize(
    "dims",
    ["ab", {"0": {}, "1": {}}, ["a", "b"], [{"index": False}, {"index": 1}], [{"index": 1}, {"index": 0}], [{}, {}]],
)
def test_mcap_rejects_malformed_motor_dimensions_before_any_write(tmp_path, monkeypatch, dims):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    keys = ("observations/joint_velocity", "observations/torque", "observations/tau_ff")
    collector.set_state_layout({"signal_layouts": {key: {"dims": dims} for key in keys}})
    collector.start()
    writes = []
    monkeypatch.setattr(collector._writer, "write_message", lambda **kwargs: writes.append(kwargs))
    try:
        with pytest.raises(ValueError, match="ordered list of indexed dimension objects"):
            collector.collect_state({"observations/qpos": [1.0], "action": [2.0], **{key: [3.0, 4.0] for key in keys}})
        assert writes == []
        assert collector.meta["frames"] == 0
    finally:
        collector.cancel()


def test_mcap_rejects_inconsistent_motor_joint_counts_before_writing(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    signals = {
        "observations/joint_velocity": [1.0],
        "observations/torque": [2.0, 3.0],
        "observations/tau_ff": [4.0, 5.0],
    }
    collector.set_state_layout(
        {"signal_layouts": {key: {"dims": [{"index": i} for i in range(len(value))]} for key, value in signals.items()}}
    )
    collector.start()
    writes = []
    monkeypatch.setattr(collector._writer, "write_message", lambda **kwargs: writes.append(kwargs))
    try:
        with pytest.raises(ValueError, match="same joint count"):
            collector.collect_state({"observations/qpos": [0.0], "action": [0.0], **signals})
        assert writes == []
    finally:
        collector.cancel()


def test_motor_telemetry_write_failure_invalidates_and_discards_episode(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.set_state_layout(
        {
            "signal_layouts": {
                key: {"dims": [{"index": 0}]}
                for key in (
                    "observations/joint_velocity",
                    "observations/torque",
                    "observations/tau_ff",
                )
            }
        }
    )
    collector.start()
    writer = collector._writer
    original_write = writer.write_message

    def fail_torque_write(**kwargs):
        if kwargs["topic"] == "observations/torque":
            raise OSError("torque write failed")
        return original_write(**kwargs)

    monkeypatch.setattr(writer, "write_message", fail_torque_write)
    with pytest.raises(OSError, match="torque write failed"):
        collector.collect_state(
            {
                "observations/qpos": np.asarray([1.0]),
                "action": np.asarray([2.0]),
                "observations/joint_velocity": np.asarray([3.0]),
                "observations/torque": np.asarray([4.0]),
                "observations/tau_ff": np.asarray([5.0]),
            }
        )

    monkeypatch.setattr(writer, "write_message", original_write)
    with pytest.raises(RuntimeError, match="episode is unusable after a state write failure"):
        collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0])})
    assert collector.finish() is None
    assert list(tmp_path.iterdir()) == []


def test_raw_rgb_encoding_uses_configured_jpeg_quality(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path), "jpeg_quality": 37})
    encoded = np.asarray([1, 2, 3], dtype=np.uint8)
    calls = []

    def fake_imencode(extension, image, params):
        calls.append((extension, image.shape, params))
        return True, encoded

    monkeypatch.setattr(cv2, "imencode", fake_imencode)

    assert collector._image_to_jpeg(np.zeros((8, 8, 3), dtype=np.uint8)) == encoded.tobytes()
    assert calls == [(".jpg", (8, 8, 3), [cv2.IMWRITE_JPEG_QUALITY, 37])]


def test_raw_rgb_encoding_keeps_opencv_default_quality_when_unconfigured(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    encoded = np.asarray([1, 2, 3], dtype=np.uint8)
    calls = []

    def fake_imencode(extension, image, params):
        calls.append((extension, image.shape, params))
        return True, encoded

    monkeypatch.setattr(cv2, "imencode", fake_imencode)

    assert collector._image_to_jpeg(np.zeros((8, 8, 3), dtype=np.uint8)) == encoded.tobytes()
    assert calls == [(".jpg", (8, 8, 3), [cv2.IMWRITE_JPEG_QUALITY, 95])]


@pytest.mark.parametrize("quality", [0, 101, True, 37.5, "90", None])
def test_jpeg_quality_rejects_non_integer_or_out_of_range_values(tmp_path, quality):
    with pytest.raises(ValueError, match="collector.jpeg_quality must be an integer from 1 to 100"):
        ActMcapCollector({"save_dir": str(tmp_path), "jpeg_quality": quality})


def test_failed_first_state_write_discards_episode_and_next_episode_recovers(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    writer = collector._writer
    original_write = writer.write_message

    def fail_write(**_kwargs):
        raise OSError("message write failed")

    monkeypatch.setattr(writer, "write_message", fail_write)
    with pytest.raises(OSError, match="message write failed"):
        collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0})

    assert collector.meta["frames"] == 0
    assert collector._message_seq == 0

    monkeypatch.setattr(writer, "write_message", original_write)
    with pytest.raises(RuntimeError, match="episode is unusable after a state write failure"):
        collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 2.0})

    def fail_finish():
        raise OSError("footer close failed")

    monkeypatch.setattr(writer, "finish", fail_finish)
    assert collector.finish() is None
    assert list(tmp_path.iterdir()) == []

    collector.start()
    collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 2.0})
    path = collector.finish()
    messages = list(read_ros2_messages(path))

    assert collector.meta["frames"] == 1
    assert {message.sequence_count for message in messages} == {0}


def test_failed_second_state_write_rejects_later_streams_and_discards_episode(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    writer = collector._writer
    original_write = writer.write_message
    calls = 0

    def fail_second_write(**kwargs):
        nonlocal calls
        calls += 1
        if calls == 2:
            raise OSError("action write failed")
        return original_write(**kwargs)

    monkeypatch.setattr(writer, "write_message", fail_second_write)
    with pytest.raises(OSError, match="action write failed"):
        collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0})

    monkeypatch.setattr(writer, "write_message", original_write)
    with pytest.raises(RuntimeError, match="episode is unusable after a state write failure"):
        collector.collect_images({"observations/images/head": np.zeros((8, 8, 3), dtype=np.uint8), "timestamp": 2.0})
    assert collector.finish() is None
    assert list(tmp_path.iterdir()) == []


def test_collect_compatibility_entry_uses_one_sequence_for_the_complete_frame(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    collector.collect(
        {
            "observations/qpos": np.asarray([1.0]),
            "action": np.asarray([2.0]),
            "observations/images/head": np.zeros((8, 8, 3), dtype=np.uint8),
            "timestamp": 3.0,
        }
    )
    path = collector.finish()

    messages = list(read_ros2_messages(path))
    assert len(messages) == 3
    assert {message.sequence_count for message in messages} == {0}


def test_collect_compatibility_entry_uses_one_fallback_time_for_complete_frame(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    sampled_times = iter([3.0, 4.0])
    monkeypatch.setattr(collector_module.time, "time", lambda: next(sampled_times))

    collector.collect(
        {
            "observations/qpos": np.asarray([1.0]),
            "action": np.asarray([2.0]),
            "observations/images/head": np.zeros((8, 8, 3), dtype=np.uint8),
        }
    )
    path = collector.finish()

    messages = list(read_ros2_messages(path))
    assert {message.log_time_ns for message in messages} == {3_000_000_000}
    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["duration_s"] == 0.0


def test_invalid_payload_does_not_extend_episode_time_range(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()

    with pytest.raises(KeyError, match="action"):
        collector.collect_state({"observations/qpos": np.asarray([1.0]), "timestamp": 1.0})
    collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 3.0})
    path = collector.finish()

    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["duration_s"] == 0.0


@pytest.mark.parametrize(
    "value", [[1, 2.5], (np.int32(1), np.float32(2.5)), np.array([1.0, 2.5]), np.ma.array([1.0, 2.5], mask=False)]
)
def test_recording_real_array_preserves_valid_numeric_vectors(value):
    result = recording_real_array(value)
    np.testing.assert_array_equal(result, [1.0, 2.5])
    assert result.shape == (2,)
    if np.ma.isMaskedArray(value):
        assert not np.ma.is_masked(result)


def test_episode_duration_uses_timestamp_range_instead_of_write_order(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0})
    collector.collect_state({"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 3.0})
    collector.collect_images({"observations/images/head": np.zeros((8, 8, 3), dtype=np.uint8), "timestamp": 2.0})
    path = collector.finish()

    metadata = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert metadata["duration_s"] == 2.0


def test_status_meta_does_not_wait_for_backend_finish(tmp_path):
    collector = Collector(tmp_path)
    finish_entered = threading.Event()
    release_finish = threading.Event()

    def blocking_finish():
        finish_entered.set()
        release_finish.wait(2)
        collector.calls.append("finish")

    collector.finish = blocking_finish
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    recorder.start()
    finish_thread = threading.Thread(target=recorder.finish)
    finish_thread.start()
    assert finish_entered.wait(1)

    started = time.monotonic()
    assert recorder.meta == {}
    assert recorder.save_dir == tmp_path
    assert time.monotonic() - started < 0.1

    release_finish.set()
    finish_thread.join(2)


def test_meta_snapshot_tracks_writer_progress_and_completed_episode(tmp_path):
    collector = ProgressCollector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 2})

    recorder.start()
    assert recorder.publish_state({"seq": 1}, admission=recorder.admission())
    assert _wait_until(lambda: recorder.meta["frames"] == 1)
    recorder.finish()

    assert recorder.meta["frames"] == 1
    assert recorder.meta["recording"]["accepted"] == {"state": 1}


def test_seal_returns_its_episode_summary_if_next_episode_starts(tmp_path):
    collector = Collector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    recorder.start()
    old_thread = recorder._thread
    original_join = old_thread.join
    joined = threading.Event()
    release_return = threading.Event()
    join_timeouts = []

    def join_then_pause(timeout=None):
        join_timeouts.append(timeout)
        original_join(timeout)
        joined.set()
        release_return.wait(1)

    old_thread.join = join_then_pause
    results = []
    finish_thread = threading.Thread(target=lambda: results.append(recorder.finish()))
    finish_thread.start()
    assert joined.wait(1)

    recorder.start()
    release_return.set()
    finish_thread.join(1)

    assert results[0]["cancelled"] is False
    assert join_timeouts == [None]
    assert recorder.last_summary is None
    recorder.cancel()


def test_recording_summary_does_not_leak_into_next_episode_status(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    recorder.start()
    recorder.finish()
    assert "recording" in collector.meta

    recorder.start()
    assert "recording" not in recorder.meta
    recorder.cancel()


def test_cancel_removes_files_from_the_production_mcap_backend(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    recorder.start()
    summary = recorder.cancel()

    assert summary["cancelled"] is True
    assert recorder.meta["relative_path"] is None
    assert list(tmp_path.iterdir()) == []


def test_cancel_clears_discarded_episode_metadata(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    recorder.start()
    assert recorder.publish_state(
        {"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0},
        admission=recorder.admission(),
    )
    assert _wait_until(lambda: recorder.meta["frames"] == 1)

    recorder.cancel()

    assert recorder.meta["frames"] == 0
    assert recorder.meta["duration"] == 0.0
    assert recorder.meta["created_at"] is None


def test_cancel_cleanup_failure_keeps_path_for_retry(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    path = collector._path
    real_discard = collector._discard_episode_files
    calls = 0

    def fail_once(target):
        nonlocal calls
        calls += 1
        if calls == 1:
            raise OSError("transient unlink failure")
        real_discard(target)

    monkeypatch.setattr(collector, "_discard_episode_files", fail_once)

    with pytest.raises(OSError, match="transient unlink failure"):
        collector.cancel()
    assert collector._path == path

    assert collector.cancel() == path
    assert collector._path is None
    assert list(tmp_path.iterdir()) == []


def test_recorder_cancel_retries_pending_backend_cleanup(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    recorder.start()
    real_discard = collector._discard_episode_files
    calls = 0

    def fail_twice(target):
        nonlocal calls
        calls += 1
        if calls <= 2:
            raise OSError("transient unlink failure")
        real_discard(target)

    monkeypatch.setattr(collector, "_discard_episode_files", fail_twice)
    summary = recorder.cancel()

    assert summary["errors"] == [
        "OSError: transient unlink failure",
        "cancel: OSError: transient unlink failure",
    ]
    assert list(tmp_path.glob("*.mcap"))

    assert recorder.cancel() == summary
    assert recorder.meta["recording"] == summary
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize("operation", ["finish", "cancel"])
def test_writer_close_failure_discards_partial_episode(tmp_path, monkeypatch, operation):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()

    def fail_finish():
        raise OSError("footer failed")

    monkeypatch.setattr(collector._writer, "finish", fail_finish)

    with pytest.raises(OSError, match="footer failed"):
        getattr(collector, operation)()

    assert collector._path is None
    assert collector.meta["relative_path"] is None
    assert list(tmp_path.iterdir()) == []


def test_writer_and_file_close_failures_preserve_both_diagnostics(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    underlying_file = collector._fp

    class FailingCloseFile:
        def close(self):
            underlying_file.close()
            raise OSError("file close failed")

    def fail_finish():
        raise OSError("footer failed")

    collector._fp = FailingCloseFile()
    monkeypatch.setattr(collector._writer, "finish", fail_finish)

    with pytest.raises(RuntimeError, match="OSError: footer failed; file close failed: OSError: file close failed"):
        collector.finish()

    assert collector._path is None
    assert list(tmp_path.iterdir()) == []


def test_recorder_cleanup_discards_partial_episode_when_footer_also_fails(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1, "image:head": 1})
    recorder.start()

    def fail_encode(_value):
        raise OSError("encode failed")

    def fail_finish():
        raise OSError("footer failed")

    monkeypatch.setattr(collector, "_image_to_jpeg", fail_encode)
    monkeypatch.setattr(collector._writer, "finish", fail_finish)
    assert recorder.publish_image(
        {"observations/images/head": np.zeros((8, 8, 3), dtype=np.uint8)}, name="head", admission=recorder.admission()
    )

    summary = recorder.finish()

    assert summary["errors"] == ["OSError: encode failed", "cancel: OSError: footer failed"]
    assert collector.meta["relative_path"] is None
    assert recorder.meta["relative_path"] is None
    assert recorder.meta["recording"] == summary
    assert list(tmp_path.iterdir()) == []


def test_metadata_write_failure_rolls_back_production_episode_files(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    def fail_replace(_source, _target):
        raise OSError("json disk failed")

    monkeypatch.setattr(collector_module.os, "replace", fail_replace)
    recorder.start()
    assert recorder.publish_state(
        {"observations/qpos": np.asarray([1.0]), "action": np.asarray([2.0]), "timestamp": 1.0},
        admission=recorder.admission(),
    )
    summary = recorder.finish()

    assert summary["errors"] == ["OSError: json disk failed"]
    assert recorder.status()["phase"] == "failed"
    assert recorder.meta["relative_path"] is None
    assert recorder.meta["frames"] == 0
    assert recorder.meta["duration"] == 0.0
    assert recorder.meta["created_at"] is None
    assert recorder.meta["recording"] == summary
    assert list(tmp_path.iterdir()) == []


def test_metadata_write_and_temp_cleanup_failure_preserve_both_diagnostics(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    mcap_path = tmp_path / "episode.mcap"
    mcap_path.write_bytes(b"mcap")
    real_unlink = Path.unlink

    def fail_replace(_source, _target):
        raise OSError("json disk failed")

    def fail_temp_unlink(path, *args, **kwargs):
        if path.name.endswith(".json.tmp"):
            raise OSError("temp cleanup failed")
        return real_unlink(path, *args, **kwargs)

    monkeypatch.setattr(collector_module.os, "replace", fail_replace)
    monkeypatch.setattr(Path, "unlink", fail_temp_unlink)

    with pytest.raises(RuntimeError, match="OSError: json disk failed; cleanup failed: OSError: temp cleanup failed"):
        collector._write_meta_json(mcap_path)


def test_partial_writer_start_failure_rolls_back_open_file(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})

    def fail_writer(_file):
        raise OSError("writer init failed")

    monkeypatch.setattr(mcap_writer, "Writer", fail_writer)

    with pytest.raises(RuntimeError, match="writer init failed"):
        recorder.start()

    assert recorder.status()["phase"] == "failed"
    assert list(tmp_path.iterdir()) == []


def test_thread_start_failure_rolls_back_recorder_state_and_allows_retry(tmp_path, monkeypatch):
    recorder = MultiStreamRecorder(Collector(tmp_path), capacities={"state": 1})
    real_start = threading.Thread.start
    starts = 0

    def fail_first_start(thread):
        nonlocal starts
        starts += 1
        if starts == 1:
            raise RuntimeError("cannot start writer thread")
        return real_start(thread)

    monkeypatch.setattr(recording_module.threading.Thread, "start", fail_first_start)

    with pytest.raises(RuntimeError, match="cannot start writer thread"):
        recorder.start()

    assert recorder.active is False
    status = recorder.status()
    assert status["phase"] == "failed"
    assert status["error"] == "RuntimeError: cannot start writer thread"
    assert recorder._thread is None
    assert recorder.finish() is None
    assert recorder.cancel() is None

    recorder.start()
    summary = recorder.finish()
    assert summary["errors"] == []
    assert recorder.status()["phase"] == "completed"


def test_start_timeout_returns_without_waiting_for_blocked_backend(tmp_path, monkeypatch):
    class BlockingStartCollector(Collector):
        def __init__(self, directory):
            super().__init__(directory)
            self.start_entered = threading.Event()
            self.release_start = threading.Event()

        def start(self):
            self.calls.append("start")
            self.start_entered.set()
            self.release_start.wait(1)

    collector = BlockingStartCollector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    monkeypatch.setattr(recording_module, "START_TIMEOUT_SECONDS", 0.02)

    started = time.monotonic()
    with pytest.raises(TimeoutError, match="did not start"):
        recorder.start()
    elapsed = time.monotonic() - started

    assert collector.start_entered.is_set()
    assert elapsed < 0.2
    assert recorder.active is False
    with pytest.raises(RuntimeError, match="already active"):
        recorder.start()

    collector.release_start.set()
    assert _wait_until(lambda: recorder.status()["phase"] == "cancelled")
    assert _wait_until(lambda: recorder._thread is None)
    assert "cancel" in collector.calls


def test_failed_start_does_not_cancel_episode_started_by_another_caller(tmp_path, monkeypatch):
    class FailFirstStartCollector(Collector):
        def __init__(self, directory):
            super().__init__(directory)
            self.starts = 0

        def start(self):
            self.starts += 1
            self.calls.append("start")
            if self.starts == 1:
                raise OSError("first start failed")

    collector = FailFirstStartCollector(tmp_path)
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    first_wait_returned = threading.Event()
    release_first_caller = threading.Event()

    def paused_wait(ready):
        result = ready.wait(1)
        first_wait_returned.set()
        release_first_caller.wait(1)
        return result

    monkeypatch.setattr(recorder, "_wait_until_ready", paused_wait)
    first_errors = []
    first_start = threading.Thread(target=lambda: _capture_exception(recorder.start, first_errors))
    first_start.start()
    assert first_wait_returned.wait(1)

    monkeypatch.setattr(recorder, "_wait_until_ready", lambda ready: ready.wait(1))
    recorder.start()
    assert recorder.active is True
    release_first_caller.set()
    first_start.join(1)

    assert not first_start.is_alive()
    assert len(first_errors) == 1
    assert isinstance(first_errors[0], RuntimeError)
    assert "first start failed" in str(first_errors[0])
    assert recorder.active is True
    assert collector.calls.count("cancel") == 1
    recorder.cancel()


def test_seal_during_backend_start_keeps_finalizing_phase(tmp_path):
    class BlockingStartCollector(Collector):
        def __init__(self, directory):
            super().__init__(directory)
            self.start_entered = threading.Event()
            self.release_start = threading.Event()

        def start(self):
            self.calls.append("start")
            self.start_entered.set()
            self.release_start.wait(1)

    collector = BlockingStartCollector(tmp_path)
    collector.block_cancel = threading.Event()
    recorder = MultiStreamRecorder(collector, capacities={"state": 1})
    start_thread = threading.Thread(target=recorder.start)
    start_thread.start()
    assert collector.start_entered.wait(1)

    cancel_thread = threading.Thread(target=recorder.cancel)
    cancel_thread.start()
    assert _wait_until(lambda: recorder.status()["phase"] == "cancelling")
    collector.release_start.set()
    assert collector.cancel_started.wait(1)

    assert recorder.status()["phase"] == "cancelling"
    collector.block_cancel.set()
    start_thread.join(1)
    cancel_thread.join(1)

    assert not start_thread.is_alive()
    assert not cancel_thread.is_alive()


def test_collector_start_close_failure_discards_previous_episode(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()

    def fail_finish():
        raise OSError("footer failed")

    monkeypatch.setattr(collector._writer, "finish", fail_finish)

    with pytest.raises(OSError, match="footer failed"):
        collector.start()

    assert collector._path is None
    assert list(tmp_path.iterdir()) == []


def test_direct_finish_discards_partially_initialized_writer(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})

    def fail_writer(_file):
        raise OSError("writer init failed")

    monkeypatch.setattr(mcap_writer, "Writer", fail_writer)
    with pytest.raises(OSError, match="writer init failed"):
        collector.start()

    assert collector.finish() is None
    assert list(tmp_path.iterdir()) == []


def test_collector_start_discards_previous_unfinished_episode(tmp_path):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})

    collector.start()
    unfinished_path = collector._path
    collector.start()

    assert unfinished_path is not None
    assert not unfinished_path.exists()
    assert len(list(tmp_path.glob("*.mcap"))) == 1
    collector.cancel()
    assert list(tmp_path.iterdir()) == []


def test_collector_start_cleanup_failure_keeps_path_for_retry(tmp_path, monkeypatch):
    collector = ActMcapCollector({"save_dir": str(tmp_path)})
    collector.start()
    unfinished_path = collector._path
    real_discard = collector._discard_episode_files

    def fail_discard(_target):
        raise OSError("persistent unlink failure")

    monkeypatch.setattr(collector, "_discard_episode_files", fail_discard)

    with pytest.raises(OSError, match="persistent unlink failure"):
        collector.cancel()
    with pytest.raises(OSError, match="persistent unlink failure"):
        collector.start()

    assert collector._path == unfinished_path
    monkeypatch.setattr(collector, "_discard_episode_files", real_discard)
    assert collector.cancel() == unfinished_path
    assert list(tmp_path.iterdir()) == []
