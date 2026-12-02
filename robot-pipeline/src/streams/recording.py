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

"""Bounded non-blocking recording streams with one MCAP backend owner."""

from __future__ import annotations

import collections
import copy
import queue
import threading
import time

START_TIMEOUT_SECONDS = 5.0
_CURRENT_ADMISSION = object()


class MultiStreamRecorder:
    """Own one collector behind a writer thread and backend lock; admit sensor events independently.

    Producers never call the collector and never wait for disk writes. Split recording opens one
    bounded state queue and independently bounded image queues; atomic compatibility recording uses
    one state queue carrying complete observations. Both reject new events when sealed, drain
    accepted events on normal finish, and discard them on cancel. Episode data stays on the writer;
    metadata and cleanup without a live writer use the same backend lock. The wrapped collector
    remains the schema/metadata single source. Multirate producers must pass an episode admission
    token; omitting it uses the current episode and is reserved for the same-tick compatibility path.
    """

    def __init__(self, collector, capacities: dict[str, int], *, split_events: bool | None = None):
        values = {str(kind): capacity for kind, capacity in capacities.items()}
        if "state" not in values:
            raise ValueError("recording capacities must define a state queue")
        for kind, capacity in values.items():
            if kind not in {"state", "image"} and not (kind.startswith("image:") and kind.removeprefix("image:")):
                raise ValueError(f"unknown recording stream {kind!r}")
            if not isinstance(capacity, int) or isinstance(capacity, bool) or capacity <= 0:
                raise ValueError(f"recording capacity for {kind} must be a positive integer")
        self.collector = collector
        self.capacities = values
        split_methods = (
            callable(getattr(self.collector, "collect_state", None)),
            callable(getattr(self.collector, "collect_images", None)),
        )
        if any(split_methods) and not all(split_methods):
            raise ValueError("collector must implement both collect_state() and collect_images()")
        if split_events is not None and not isinstance(split_events, bool):
            raise TypeError("split_events must be a bool or None")
        self._split_collector = all(split_methods) if split_events is None else split_events
        if self._split_collector and not all(split_methods):
            raise ValueError("split recording requires collect_state() and collect_images()")
        if not self._split_collector:
            if not callable(getattr(self.collector, "collect", None)):
                raise ValueError("atomic recording requires collect()")
            if set(values) != {"state"}:
                raise ValueError("collect()-only collectors require one state queue carrying complete observations")
        self._lock = threading.Lock()
        # The collector is not thread-safe. Episode writes stay on the writer thread; this lock
        # also serializes status reads and metadata updates made outside an active episode.
        self._backend_lock = threading.Lock()
        self._save_dir = self.collector.save_dir
        self._meta_snapshot = copy.deepcopy(self.collector.meta)
        self._queues = self._new_queues()
        self._accepted = collections.Counter()
        self._dropped = collections.Counter()
        # Latest control-plane metadata not yet persisted by the collector. Unlike sensor events,
        # these values survive cancel and writer failure so the next episode keeps capture sync.
        self._pending_meta: dict = {}
        self._pending_meta_versions: dict[str, int] = {}
        self._meta_version = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._admitting = False
        self._admission = None
        self._cancelled = False
        self._cleanup_pending = False
        self.phase = "idle"
        self.error: str | None = None
        self.last_summary: dict | None = None
        self._result_holder: dict = {}

    @property
    def save_dir(self):
        return self._save_dir

    @property
    def meta(self):
        with self._lock:
            return copy.deepcopy(self._meta_snapshot)

    @property
    def active(self) -> bool:
        """Boolean lifecycle view; producers must bind attempts with admission()."""
        with self._lock:
            return self._admitting

    def admission(self):
        """Bind one producer attempt to the current episode before hardware access."""
        with self._lock:
            return self._admission if self._admitting else None

    def _admits_locked(self, admission) -> bool:
        return self._admitting and (admission is _CURRENT_ADMISSION or admission is self._admission)

    def validate_meta(self, meta: dict) -> None:
        """Delegate capture-sync field ownership to the collector's schema authority."""
        validator = getattr(self.collector, "validate_sync_meta", None)
        if callable(validator):
            validator(meta or {})

    @property
    def settling(self) -> bool:
        """Whether a sealed episode still has a writer draining or closing its backend."""
        with self._lock:
            return self._thread is not None and not self._admitting

    def _new_queues(self):
        queues = {kind: queue.Queue(capacity) for kind, capacity in self.capacities.items()}
        # Capture metadata is control-plane state, not a lossy sensor stream.
        queues["meta"] = queue.Queue()
        return queues

    def _set_meta_locked(self, payload: dict) -> bool:
        """Apply or enqueue metadata if no sealed writer owns the backend."""
        if self._admitting:
            versions = {}
            for key in payload:
                self._meta_version += 1
                versions[key] = self._meta_version
            self._put_locked("meta", (payload, versions))
            self._pending_meta.update(payload)
            self._pending_meta_versions.update(versions)
            self._meta_snapshot.update(payload)
            return True
        if self._thread is not None:
            return False
        # Keep start() behind the same lock until the persistent next-episode metadata is updated.
        # Otherwise a new writer could open and finish between this check and the backend call.
        with self._backend_lock:
            self.collector.set_meta(payload)
        for key in payload:
            self._pending_meta.pop(key, None)
            self._pending_meta_versions.pop(key, None)
        self._meta_snapshot.update(payload)
        return True

    def try_set_meta(self, meta: dict) -> bool:
        """Set metadata without waiting for a sealed writer; return whether it was accepted."""
        payload = copy.deepcopy(dict(meta or {}))
        self.validate_meta(payload)
        if not payload:
            return True
        with self._lock:
            return self._set_meta_locked(payload)

    def set_meta(self, meta: dict) -> None:
        payload = copy.deepcopy(dict(meta or {}))
        self.validate_meta(payload)
        if not payload:
            return
        while True:
            with self._lock:
                if self._set_meta_locked(payload):
                    return
                thread = self._thread
                assert thread is not None
            # Once sealing starts, metadata belongs to the next episode. Wait for the current
            # writer to close, then re-check whether that next episode has started meanwhile.
            thread.join()

    def set_control_layout(self, layout: dict | None) -> None:
        """Update backend control metadata and the status snapshot while no writer is active."""
        setter = getattr(self.collector, "set_control_layout", None)
        if not callable(setter):
            return
        payload = copy.deepcopy(dict(layout or {}))
        with self._lock:
            if self._thread is not None:
                raise RuntimeError("cannot update control layout while a recording writer exists")
            with self._backend_lock:
                setter(payload)
                meta_snapshot = copy.deepcopy(self.collector.meta)
            self._merge_meta_snapshot_locked(meta_snapshot)

    def start(self) -> None:
        with self._lock:
            if self._admitting or (self._thread is not None and self._thread.is_alive()):
                raise RuntimeError("Recording already active")
            self._queues = self._new_queues()
            self._accepted.clear()
            self._dropped.clear()
            stop = threading.Event()
            ready = threading.Event()
            self._stop = stop
            self._cancelled = False
            self.error = None
            self.last_summary = None
            result_holder = {}
            self._result_holder = result_holder
            self.phase = "preparing"
            self._admitting = True
            self._admission = object()
            try:
                thread = threading.Thread(
                    target=self._run,
                    args=(result_holder, ready, stop),
                    daemon=True,
                    name="multistream-mcap-writer",
                )
                self._thread = thread
                thread.start()
            except Exception as exc:  # noqa: BLE001 thread startup may surface runtime resource failures
                self._admitting = False
                self._admission = None
                self._thread = None
                self.phase = "failed"
                self.error = f"{type(exc).__name__}: {exc}"
                raise
        if not self._wait_until_ready(ready):
            self._seal(cancel=True, expected_thread=thread, wait=False)
            raise TimeoutError("Recorder did not start")
        error = result_holder.get("error")
        if error is not None:
            thread.join()
            raise RuntimeError(error)

    @staticmethod
    def _wait_until_ready(ready: threading.Event) -> bool:
        return ready.wait(START_TIMEOUT_SECONDS)

    def publish_state(self, observation: dict, *, admission=_CURRENT_ADMISSION) -> bool:
        return self._publish("state", observation, admission)

    def publish_image(self, observation: dict, name: str | None = None, *, admission=_CURRENT_ADMISSION) -> bool:
        """Publish one image event; ``name`` selects its queue, not fields from the payload."""
        kind = "image" if name is None else f"image:{name}"
        return self._publish(kind, observation, admission)

    def record_source_drop(self, kind: str, *, admission=_CURRENT_ADMISSION) -> bool:
        """Record one source-sampling loss while an episode is admitting events."""
        with self._lock:
            if not self._admits_locked(admission):
                return False
            if kind not in self.capacities:
                raise KeyError(f"unknown recording stream {kind!r}")
            self._dropped[f"{kind}_source_error"] += 1
            return True

    def _publish(self, kind: str, observation: dict, admission) -> bool:
        with self._lock:
            if not self._admits_locked(admission):
                return False
            try:
                target = self._queues[kind]
            except KeyError:
                raise KeyError(f"unknown recording stream {kind!r}") from None
        try:
            payload = copy.deepcopy(observation)
        except Exception:
            with self._lock:
                if self._admits_locked(admission) and self._queues.get(kind) is target:
                    self._dropped[f"{kind}_publish_error"] += 1
            raise
        with self._lock:
            # Copying a frame may overlap finish() and a subsequent start(). Only admit it if
            # the queue captured before the copy still belongs to the active episode.
            if not self._admits_locked(admission) or self._queues.get(kind) is not target:
                return False
            return self._put_locked(kind, payload)

    def _put_locked(self, kind: str, payload) -> bool:
        target = self._queues[kind]
        try:
            target.put_nowait(payload)
        except queue.Full:
            self._dropped[kind] += 1
            return False
        self._accepted[kind] += 1
        return True

    def finish(self, *, wait: bool = True, timeout: float | None = None) -> dict | None:
        return self._seal(cancel=False, wait=wait, timeout=timeout)

    def cancel(self, *, wait: bool = True, timeout: float | None = None) -> dict | None:
        return self._seal(cancel=True, wait=wait, timeout=timeout)

    def _seal(
        self,
        cancel: bool,
        *,
        expected_thread: threading.Thread | None = None,
        wait: bool = True,
        timeout: float | None = None,
    ) -> dict | None:
        with self._lock:
            thread = self._thread
            if expected_thread is not None and thread is not expected_thread:
                return None
            if thread is None:
                if cancel and self._cleanup_pending:
                    with self._backend_lock:
                        self.collector.cancel()
                        self._cleanup_pending = False
                        meta_snapshot = copy.deepcopy(self.collector.meta)
                    self._merge_meta_snapshot_locked(meta_snapshot)
                    if self.last_summary is not None:
                        self._meta_snapshot["recording"] = copy.deepcopy(self.last_summary)
                return copy.deepcopy(self.last_summary)
            result_holder = self._result_holder
            # The first caller seals the episode. A concurrent stop/finish must not overwrite an
            # already accepted cancel intent and accidentally preserve a cancelled artifact.
            if self._admitting:
                self._admitting = False
                self._admission = None
                self._cancelled = cancel
                self.phase = "cancelling" if cancel else "finalizing"
                if cancel:
                    self._discard_queued_locked()
                self._stop.set()
        if not wait:
            return None
        thread.join(timeout=timeout)
        if thread.is_alive():
            raise TimeoutError("Recorder did not finish before the shutdown timeout")
        return copy.deepcopy(result_holder.get("summary"))

    def _discard_queued_locked(self) -> None:
        # Capture metadata is persistent control-plane state. Leave it for the writer to forward
        # before cancelling the episode artifact; only lossy sensor streams are discarded.
        self._discard_queued_for_reason_locked("cancelled", include_meta=False)

    def _discard_queued_for_reason_locked(self, reason: str, *, include_meta: bool = True) -> None:
        for kind, events in self._queues.items():
            if kind == "meta" and not include_meta:
                continue
            while True:
                try:
                    events.get_nowait()
                except queue.Empty:
                    break
                self._dropped[f"{kind}_{reason}"] += 1

    def status(self) -> dict:
        with self._lock:
            depths = {kind: self._queues[kind].qsize() for kind in self.capacities}
            return {
                "phase": self.phase,
                "queue_capacity": dict(self.capacities),
                "accepted": dict(self._accepted),
                "dropped": dict(self._dropped),
                "queue_depth": depths,
                "error": self.error,
                "last_summary": copy.deepcopy(self.last_summary),
            }

    def _run(self, result_holder: dict, ready: threading.Event, stop: threading.Event) -> None:
        started_ns = time.time_ns()
        errors: list[str] = []
        summary: dict | None = None
        try:
            with self._lock:
                pending_meta = copy.deepcopy(self._pending_meta)
                pending_meta_versions = dict(self._pending_meta_versions)
            with self._backend_lock:
                if pending_meta:
                    self.collector.set_meta(pending_meta)
                self.collector.start()
                meta_snapshot = copy.deepcopy(self.collector.meta)
            with self._lock:
                self._clear_persisted_meta_locked(pending_meta, pending_meta_versions)
                self._discard_persisted_meta_queue_locked(pending_meta_versions)
                self._cleanup_pending = False
                self._merge_meta_snapshot_locked(meta_snapshot)
                if self._admitting:
                    self.phase = "recording"
            ready.set()
            while not stop.is_set() or self._has_events():
                if not self._drain_once():
                    stop.wait(0.002)
            summary = self._summary(started_ns, errors)
            with self._backend_lock:
                if self._cancelled:
                    self.collector.cancel()
                    meta_snapshot = copy.deepcopy(self.collector.meta)
                else:
                    set_summary = getattr(self.collector, "set_recording_summary", None)
                    if callable(set_summary):
                        set_summary(summary)
                    else:
                        self.collector.set_meta({"recording": summary})
                    self.collector.finish()
                    meta_snapshot = copy.deepcopy(self.collector.meta)
            with self._lock:
                self._merge_meta_snapshot_locked(meta_snapshot)
        except Exception as exc:  # noqa: BLE001 writer boundary records and contains backend failures
            error = f"{type(exc).__name__}: {exc}"
            result_holder["error"] = error
            errors.append(error)
            with self._lock:
                # Seal admission before inspecting or discarding queues. No producer may enqueue
                # an event after the final loss accounting snapshot.
                self.error = error
                self.phase = "failed"
                self._admitting = False
                self._admission = None
                pending_meta = copy.deepcopy(self._pending_meta)
                pending_meta_versions = dict(self._pending_meta_versions)
                self._discard_queued_for_reason_locked("writer_error", include_meta=False)
                self._clear_queue_locked("meta")
            meta_persisted = False
            with self._backend_lock:
                if pending_meta:
                    try:
                        self.collector.set_meta(pending_meta)
                    except Exception as meta_exc:  # noqa: BLE001 preserve primary writer failure
                        errors.append(f"meta: {type(meta_exc).__name__}: {meta_exc}")
                    else:
                        meta_persisted = True
                cleanup_succeeded = False
                try:
                    self.collector.cancel()
                except Exception as cancel_exc:  # noqa: BLE001 best-effort cleanup after the primary failure
                    errors.append(f"cancel: {type(cancel_exc).__name__}: {cancel_exc}")
                else:
                    cleanup_succeeded = True
                try:
                    meta_snapshot = copy.deepcopy(self.collector.meta)
                except Exception as snapshot_exc:  # noqa: BLE001 preserve writer and cleanup failures
                    meta_snapshot = None
                    errors.append(f"snapshot: {type(snapshot_exc).__name__}: {snapshot_exc}")
            if meta_persisted:
                with self._lock:
                    self._clear_persisted_meta_locked(pending_meta, pending_meta_versions)
            with self._lock:
                self._cleanup_pending = not cleanup_succeeded
                if meta_snapshot is not None:
                    self._merge_meta_snapshot_locked(meta_snapshot)
        finally:
            # A successful episode must expose exactly the summary persisted in its JSON sidecar.
            # Failure paths need a fresh snapshot that includes the error raised after that summary.
            final_summary = summary if summary is not None and not errors else self._summary(started_ns, errors)
            with self._lock:
                self._admitting = False
                self._admission = None
                self._meta_snapshot["recording"] = copy.deepcopy(final_summary)
                self.last_summary = final_summary
                result_holder["summary"] = final_summary
                self.phase = "cancelled" if self._cancelled and not errors else "failed" if errors else "completed"
                if self._thread is threading.current_thread():
                    self._thread = None
            ready.set()

    def _has_events(self) -> bool:
        return any(not events.empty() for events in self._queues.values())

    def _drain_once(self) -> bool:
        worked = False
        order = ("state", *[kind for kind in self.capacities if kind.startswith("image")], "meta")
        for kind in order:
            events = self._queues.get(kind)
            if events is None:
                continue
            for _ in range(8):
                try:
                    payload = events.get_nowait()
                except queue.Empty:
                    break
                try:
                    if kind == "state":
                        if self._split_collector:
                            with self._backend_lock:
                                self.collector.collect_state(payload)
                        else:
                            with self._backend_lock:
                                self.collector.collect(payload)
                    elif kind == "image" or kind.startswith("image:"):
                        with self._backend_lock:
                            self.collector.collect_images(payload)
                    else:
                        payload, versions = payload
                        with self._backend_lock:
                            self.collector.set_meta(payload)
                        with self._lock:
                            self._clear_persisted_meta_locked(payload, versions)
                            self._meta_snapshot.update(payload)
                            self._meta_snapshot.update(self._pending_meta)
                except Exception:
                    with self._lock:
                        self._dropped[f"{kind}_writer_error"] += 1
                    raise
                worked = True
        if worked:
            with self._backend_lock:
                meta_snapshot = copy.deepcopy(self.collector.meta)
            with self._lock:
                self._merge_meta_snapshot_locked(meta_snapshot)
        return worked

    def _clear_queue_locked(self, kind: str) -> None:
        events = self._queues[kind]
        while True:
            try:
                events.get_nowait()
            except queue.Empty:
                return

    def _discard_persisted_meta_queue_locked(self, persisted_versions: dict[str, int]) -> None:
        """Drop queued fields already covered by the startup metadata snapshot."""
        retained = []
        events = self._queues["meta"]
        while True:
            try:
                payload, versions = events.get_nowait()
            except queue.Empty:
                break
            remaining_versions = {
                key: version for key, version in versions.items() if version > persisted_versions.get(key, -1)
            }
            if remaining_versions:
                retained.append(
                    (
                        {key: payload[key] for key in remaining_versions},
                        remaining_versions,
                    )
                )
        for item in retained:
            events.put_nowait(item)

    def _clear_persisted_meta_locked(self, payload: dict, versions: dict[str, int]) -> None:
        for key, value in payload.items():
            persisted_version = versions.get(key)
            current_version = self._pending_meta_versions.get(key)
            if persisted_version is not None and current_version == persisted_version:
                self._pending_meta.pop(key, None)
                self._pending_meta_versions.pop(key, None)
            elif persisted_version is None and current_version is None and self._pending_meta.get(key) == value:
                # Pending metadata created before version tracking (or injected by a compatibility
                # test) has no identity token; value comparison is safe only for that legacy state.
                self._pending_meta.pop(key, None)

    def _merge_meta_snapshot_locked(self, meta_snapshot: dict) -> None:
        """Refresh backend state without hiding newer control-plane metadata."""
        meta_snapshot.update(self._pending_meta)
        self._meta_snapshot = meta_snapshot

    def _summary(self, started_ns: int, errors: list[str]) -> dict:
        with self._lock:
            accepted = dict(self._accepted)
            dropped = dict(self._dropped)
        return {
            "started_ns": started_ns,
            "stopped_ns": time.time_ns(),
            "accepted": accepted,
            "dropped": dropped,
            "data_loss": bool(dropped) or bool(errors),
            "errors": list(errors),
            "cancelled": self._cancelled,
        }
