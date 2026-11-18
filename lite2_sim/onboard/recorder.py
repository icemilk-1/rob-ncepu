"""Bounded diagnostic recording outside the onboard control thread."""
from __future__ import annotations

from collections import deque
import copy
import hashlib
import json
from pathlib import Path
import threading
import time
import zipfile


class AsyncRecorder:
    """Keep the Recorder API while one worker owns every filesystem operation.

    Task authorization remains in MissionLedger. This queue contains diagnostic
    telemetry, navigation rows, events and map snapshots. Overflow discards the
    oldest pending diagnostic entry and records the loss in status. Lifecycle
    barriers are retained and stop drains every entry still accepted by the queue.
    """

    def __init__(self, recorder, max_pending=256):
        if int(max_pending) < 1:
            raise ValueError("Recorder queue capacity must be positive")
        self._recorder = recorder
        self.root = recorder.root
        self.max_pending = int(max_pending)
        self._condition = threading.Condition()
        self._lifecycle = threading.RLock()
        self._queue = deque()
        self._active = recorder.active
        self._directory = recorder.directory
        self._draining = False
        self._closed = False
        self._generation = 0
        self._started_at = time.monotonic() if self._active else 0.
        self._counts = dict(rows=0, navigation_rows=0, events=0)
        self._dropped = dict(row=0, navigation=0, event=0, map=0)
        self._errors = 0
        self._last_error = ""
        self._map_pending = set()
        self._map_references = {}
        self._thread = threading.Thread(target=self._work, name="onboard-recorder", daemon=True)
        self._thread.start()

    @property
    def active(self):
        with self._condition:
            return self._active

    @property
    def directory(self):
        with self._condition:
            return self._directory

    def _command(self, kind, *arguments):
        completed = threading.Event()
        result = {}
        with self._condition:
            if self._closed:
                raise RuntimeError("Onboard recorder is closed")
            self._queue.append((kind, arguments, completed, result))
            self._condition.notify()
        completed.wait()
        if "error" in result:
            raise result["error"]
        return result.get("value")

    def start(self, metadata=None, prefix="session"):
        with self._lifecycle:
            with self._condition:
                if self._active:
                    return self._directory
            result = self._command("start", copy.deepcopy(metadata), prefix)
            with self._condition:
                self._directory = result
                self._active = True
                self._generation += 1
                self._started_at = time.monotonic()
                self._counts = dict(rows=0, navigation_rows=0, events=0)
                self._dropped = dict(row=0, navigation=0, event=0, map=0)
                self._errors = 0
                self._last_error = ""
                self._map_pending.clear()
                self._map_references.clear()
            return result

    def stop(self):
        with self._lifecycle:
            with self._condition:
                if not self._active:
                    return None
                self._active = False
                self._generation += 1
                self._draining = True
            try:
                return self._command("stop")
            finally:
                with self._condition:
                    self._draining = False
                    self._directory = None

    def shutdown(self):
        with self._lifecycle:
            self.stop()
            with self._condition:
                if self._closed:
                    return
            self._command("close")
            self._thread.join(timeout=3)

    def _enqueue(self, kind, value, generation):
        with self._condition:
            if not self._active or self._closed or generation != self._generation:
                return False
            if len(self._queue) >= self.max_pending:
                for index, (old_kind, old_arguments, event, _) in enumerate(self._queue):
                    if event is None:
                        del self._queue[index]
                        self._dropped[old_kind] += 1
                        if old_kind == "map":
                            self._map_pending.discard(old_arguments[0][0])
                        break
            self._queue.append((kind, (value,), None, None))
            self._condition.notify()
            return True

    def write_row(self, row):
        self._copy_entry("row", row)

    def write_navigation_row(self, row):
        self._copy_entry("navigation", row)

    def write_event(self, event):
        self._copy_entry("event", event)

    def _copy_entry(self, kind, value):
        with self._condition:
            if not self._active:
                return
            generation = self._generation
        self._enqueue(kind, copy.deepcopy(value), generation)

    def write_map_snapshot(self, grid):
        if grid is None:
            return None
        with self._condition:
            if not self._active:
                return None
            generation = self._generation
        header = (f"{grid.width}:{grid.height}:{grid.resolution:.12g}:" +
                  ",".join(f"{value:.12g}" for value in grid.origin) + ":").encode("ascii")
        raw = bytes(grid.data)
        digest = hashlib.sha256(header + raw).hexdigest()
        with self._condition:
            if not self._active or generation != self._generation:
                return None
            reference = self._map_references.get(digest)
            if reference is not None:
                return dict(reference)
            if digest in self._map_pending:
                return None
            frozen = copy.copy(grid)
            frozen.data = raw
            self._map_pending.add(digest)
            if not self._enqueue("map", (digest, frozen), generation):
                self._map_pending.discard(digest)
        # A row may reference a map only after the worker has persisted it.
        return None

    def flush(self):
        with self._lifecycle:
            self._command("flush")

    def latest_directory(self):
        with self._lifecycle:
            return self._command("latest")

    def archive_latest(self):
        with self._lifecycle:
            return self._command("archive")

    def status(self):
        with self._condition:
            dropped = dict(self._dropped)
            return dict(active=self._active, path=str(self._directory) if self._directory else "",
                        elapsed_s=round(time.monotonic() - self._started_at, 1) if self._active else 0.,
                        **self._counts, async_writer=True, draining=self._draining,
                        queued=len(self._queue), queue_capacity=self.max_pending,
                        dropped=dropped, write_errors=self._errors, last_error=self._last_error,
                        recording_healthy=self._errors == 0 and not any(dropped.values()),
                        control_thread_filesystem_io=False)

    def _record_error(self, error):
        with self._condition:
            self._errors += 1
            self._last_error = str(error)

    def _flush(self):
        for handle in (self._recorder._telemetry, self._recorder._navigation, self._recorder._events):
            if handle is not None:
                handle.flush()

    def _archive(self):
        self._flush()
        session = self._recorder.latest_directory()
        if session is None:
            return None
        target = self.root / f"{session.name}.zip"
        with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as archive:
            for path in sorted(session.rglob("*")):
                if path.is_file():
                    archive.write(path, arcname=path.relative_to(session.parent).as_posix())
        return target

    def _write(self, kind, value):
        method, counter, attribute = {
            "row": (self._recorder.write_row, "rows", "_rows"),
            "navigation": (self._recorder.write_navigation_row, "navigation_rows", "_navigation_rows"),
            "event": (self._recorder.write_event, "events", "_events_count"),
        }[kind]
        before = getattr(self._recorder, attribute)
        method(value)
        after = getattr(self._recorder, attribute)
        if after != before + 1:
            raise OSError("Recorder did not persist accepted " + kind + " entry")
        with self._condition:
            self._counts[counter] = after
        if kind == "event" or after % (25 if kind == "navigation" else 50) == 0:
            self._flush()

    def _perform(self, kind, arguments):
        if kind in ("row", "navigation", "event"):
            self._write(kind, arguments[0])
        elif kind == "map":
            digest, grid = arguments[0]
            try:
                reference = self._recorder.write_map_snapshot(grid)
                if reference is None:
                    raise OSError("Recorder did not persist accepted map")
                with self._condition:
                    if len(self._map_references) >= 64:
                        self._map_references.pop(next(iter(self._map_references)))
                    self._map_references[digest] = reference
            finally:
                with self._condition:
                    self._map_pending.discard(digest)
        elif kind == "start":
            try:
                return self._recorder.start(*arguments)
            except Exception:
                self._recorder.stop()
                raise
        elif kind == "stop":
            flush_error = None
            try:
                self._flush()
            except Exception as error:
                flush_error = error
            directory = self._recorder.stop()
            if directory is not None:
                metadata = json.loads((directory / "meta.json").read_text(encoding="utf-8"))
                if "stopped_at" not in metadata:
                    raise OSError("Recorder stop metadata was not persisted")
                metadata["async_recording"] = dict(self.status(), draining=False)
                (directory / "meta.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2),
                                                     encoding="utf-8")
            if flush_error is not None:
                raise flush_error
            return directory
        elif kind == "flush":
            self._flush()
        elif kind == "latest":
            return self._recorder.latest_directory()
        elif kind == "archive":
            return self._archive()
        elif kind == "close":
            with self._condition:
                self._closed = True

    def _work(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._queue)
                kind, arguments, completed, result = self._queue.popleft()
            try:
                value = self._perform(kind, arguments)
                if result is not None:
                    result["value"] = value
            except Exception as error:
                self._record_error(error)
                if result is not None:
                    result["error"] = error
            finally:
                if completed is not None:
                    completed.set()
            if kind == "close":
                return
