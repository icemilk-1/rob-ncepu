import json
import threading
import time
import zipfile

from host_ui.app.recorder import Recorder
from host_ui.app.types import GridMap
from lite2_sim.onboard.recorder import AsyncRecorder


def test_stop_drains_rows_and_archives_maps_in_original_subdirectory(tmp_path):
    recorder = AsyncRecorder(Recorder(tmp_path))
    first = recorder.start({"test": True})
    grid = GridMap(2, 2, .1, data=bytes([0, 0, 0, 0]))
    assert recorder.write_map_snapshot(grid) is None
    recorder.flush()
    reference = recorder.write_map_snapshot(grid)
    assert reference is not None
    recorder.write_row({"map_reference": reference, "value": 1})
    recorder.write_navigation_row({"value": 2})
    recorder.write_event({"value": 3})
    assert recorder.stop() == first
    recorder.write_row({"value": "after_stop"})
    rows = (first / "telemetry.jsonl").read_text().splitlines()
    assert len(rows) == 1 and json.loads(rows[0])["value"] == 1
    assert (first / reference["path"]).exists()
    metadata = json.loads((first / "meta.json").read_text())
    assert metadata["async_recording"]["recording_healthy"] is True
    archive = recorder.archive_latest()
    with zipfile.ZipFile(archive) as output:
        assert first.name + "/" + reference["path"] in output.namelist()
    second = recorder.start()
    assert second != first
    recorder.write_row({"value": 4})
    recorder.shutdown()
    assert len((second / "telemetry.jsonl").read_text().splitlines()) == 1


def test_blocked_storage_does_not_block_producers_or_status_and_reports_overflow(tmp_path):
    entered = threading.Event()
    release = threading.Event()

    class SlowRecorder(Recorder):
        def write_event(self, event):
            with self._lock:
                entered.set()
                assert release.wait(5)
                return super().write_event(event)

    recorder = AsyncRecorder(SlowRecorder(tmp_path), max_pending=2)
    directory = recorder.start()
    recorder.write_event({"first": True})
    assert entered.wait(2)
    started = time.monotonic()
    for value in range(6):
        recorder.write_row({"value": value})
    status = recorder.status()
    assert time.monotonic() - started < .2
    assert status["dropped"]["row"] == 4
    assert status["recording_healthy"] is False
    finished = threading.Event()
    thread = threading.Thread(target=lambda: (recorder.stop(), finished.set()))
    thread.start()
    assert not finished.wait(.05)
    release.set()
    assert finished.wait(2)
    thread.join()
    assert [json.loads(row)["value"] for row in (directory / "telemetry.jsonl").read_text().splitlines()] == [4, 5]
    recorder.shutdown()


def test_suppressed_recorder_write_failure_becomes_visible(tmp_path):
    class FailedRecorder(Recorder):
        def write_row(self, row):
            # The original Recorder catches filesystem errors internally.
            return None

    recorder = AsyncRecorder(FailedRecorder(tmp_path))
    recorder.start()
    recorder.write_row({"value": 1})
    recorder.flush()
    status = recorder.status()
    assert status["write_errors"] == 1
    assert status["recording_healthy"] is False
    assert "persist" in status["last_error"]
    recorder.shutdown()


def test_producer_copy_crossing_stop_cannot_write_into_next_session(tmp_path):
    entered = threading.Event()
    release = threading.Event()

    class DelayedCopy:
        def __deepcopy__(self, memo):
            entered.set()
            assert release.wait(5)
            return "copied"

    recorder = AsyncRecorder(Recorder(tmp_path))
    recorder.start()
    producer = threading.Thread(target=lambda: recorder.write_row({"value": DelayedCopy()}))
    producer.start()
    assert entered.wait(2)
    recorder.stop()
    second = recorder.start()
    release.set()
    producer.join(timeout=2)
    recorder.write_row({"value": "new_session"})
    recorder.shutdown()
    rows = (second / "telemetry.jsonl").read_text().splitlines()
    assert len(rows) == 1 and json.loads(rows[0])["value"] == "new_session"
