"""离线单测：同帧证据落盘、report.jsonl schema、外发失败不丢本地证据。"""
from __future__ import annotations

import json
import threading
import time

import pytest

from navigation_core.rescue import RescueTargetTracker
from lite2_sim.onboard.target_reporting import (
    EVENT_TARGET_DETECTED, EVENT_TASK_STARTED, EVIDENCE_SCHEMA,
    LanEventReporter, RoundEvidenceWriter, _is_public_destination,
)


def _write_frame(path, payload=b"\xff\xd8\xff\xe0fake-jpeg"):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(payload)
    return str(path)


def _ball(stamp, bbox, confidence=.9, reference=None, track_id=None):
    item = dict(label="sports_ball", confidence=confidence, bbox_xyxy=list(bbox),
                pixel=[(bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2])
    if reference is not None:
        item["image_reference"] = reference
    if track_id is not None:
        item["track_id"] = track_id
    return dict(timestamp_s=stamp, source_camera="front", image_valid=True,
                localization_valid=True, map_frame="map", detections=[item])


# ---------------------------------------------------------------- 同帧对应关系


def test_evidence_pairs_bbox_with_the_frame_the_image_came_from():
    """图来自第 1 帧，确认发生在第 3 帧：证据必须还是第 1 帧的框，不能是第 3 帧的。"""
    tracker = RescueTargetTracker(min_frames=3)
    # 框逐帧小幅平移（保证 track_id+像素距离能关联到同一条 track），
    # 但只有第 1 帧带 image_reference，证明绑定的是"有图那一帧"的框。
    first = _ball(1.0, [10., 10., 30., 30.], confidence=.7, reference="/tmp/frame1.jpg",
                  track_id="t1")
    tracker.update(first)
    tracker.update(_ball(1.1, [14., 14., 34., 34.], confidence=.8, track_id="t1"))
    events = tracker.update(_ball(1.2, [18., 18., 38., 38.], confidence=.95, track_id="t1"))
    confirmed = [event for event in events if event["type"] == "TargetConfirmed"]
    assert len(confirmed) == 1

    evidence = tracker.evidence_for(confirmed[0]["target_id"])
    assert evidence["image_reference"] == "/tmp/frame1.jpg"
    assert evidence["image_timestamp_s"] == 1.0
    # 第 3 帧（确认帧）的框绝不等于证据框：证明是"同帧"而非"最近一帧"。
    assert evidence["bbox_xyxy"] == [10., 10., 30., 30.]
    assert evidence["confidence"] == pytest.approx(.7)
    assert evidence["label"] == "sports_ball"


def test_later_frame_without_reference_does_not_overwrite_earlier_evidence():
    tracker = RescueTargetTracker(min_frames=3)
    tracker.update(_ball(1.0, [1., 1., 5., 5.], reference="/tmp/a.jpg", track_id="t"))
    tracker.update(_ball(1.1, [9., 9., 20., 20.], track_id="t"))
    for _ in range(1):
        events = tracker.update(_ball(1.2, [30., 30., 40., 40.], track_id="t"))
    evidence = tracker.evidence_for("target-001")
    assert evidence["bbox_xyxy"] == [1., 1., 5., 5.]
    assert [event["type"] for event in events].count("TargetConfirmed") == 1


def test_target_with_never_captured_frame_reports_no_evidence(tmp_path):
    tracker = RescueTargetTracker(min_frames=3)
    for index in range(3):
        tracker.update(_ball(1.0 + index * .1, [5., 5., 15., 15.], track_id="t"))
    assert tracker.evidence_for("target-001")["image_reference"] is None
    assert tracker.evidence_for("nonexistent-target") is None


# ---------------------------------------------------------------- 落盘 schema


def test_record_confirmation_writes_one_json_line_per_confirmation(tmp_path):
    writer = RoundEvidenceWriter(tmp_path / "rounds")
    source = tmp_path / "captured" / "frame.jpg"
    _write_frame(source)
    evidence = dict(image_reference=str(source), image_timestamp_s=2.0, source_camera="front",
                    bbox_xyxy=[3., 4., 30., 40.], confidence=.82, label="sports_ball")

    row = writer.record_confirmation(task_id="round-a", target_id="target-001",
                                      timestamp_s=2.0, evidence=evidence)
    assert row["evidence_missing"] is False
    assert row["schema"] == EVIDENCE_SCHEMA
    assert row["round_id"] == "round-a" and row["round_no"] == 1
    assert row["target_id"] == "target-001"
    assert row["bbox_xyxy"] == [3., 4., 30., 40.]
    assert row["evidence_sha256"]

    report = tmp_path / "rounds" / "round-a" / "report.jsonl"
    lines = report.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 1
    parsed = json.loads(lines[0])
    assert parsed == row

    image_target = tmp_path / "rounds" / "round-a" / "evidence" / parsed["evidence_path"].split("/")[-1]
    assert image_target.is_file()
    assert image_target.read_bytes() == source.read_bytes()


def test_missing_source_file_is_recorded_as_evidence_missing_not_fabricated(tmp_path):
    writer = RoundEvidenceWriter(tmp_path / "rounds")
    row = writer.record_confirmation(
        task_id="round-b", target_id="target-002", timestamp_s=5.0,
        evidence=dict(image_reference=str(tmp_path / "gone.jpg"), image_timestamp_s=5.0,
                      source_camera="front", bbox_xyxy=[1., 1., 2., 2.], confidence=.5,
                      label="sports_ball"))
    assert row["evidence_missing"] is True
    assert row["evidence_path"] is None
    assert row["evidence_reason"] == "source_file_not_found"

    row2 = writer.record_confirmation(task_id="round-b", target_id="target-003", timestamp_s=6.0,
                                      evidence=None)
    assert row2["evidence_missing"] is True
    assert row2["evidence_reason"] == "no_image_reference"

    lines = (tmp_path / "rounds" / "round-b" / "report.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 2
    for line in lines:
        assert json.loads(line)["evidence_missing"] is True


def test_disabled_writer_records_missing_without_touching_disk(tmp_path):
    writer = RoundEvidenceWriter(tmp_path / "rounds", enabled=False)
    row = writer.record_confirmation(task_id="round-c", target_id="target-004", timestamp_s=1.,
                                     evidence=None)
    assert row["evidence_missing"] is True
    assert not (tmp_path / "rounds").exists()


def test_round_metadata_tracks_open_and_close(tmp_path):
    writer = RoundEvidenceWriter(tmp_path / "rounds")
    writer.open_round("round-d", metadata={"request": {"goal": [1., 2.]}})
    directory = writer.directory
    round_meta = json.loads((directory / "round.json").read_text(encoding="utf-8"))
    assert round_meta["kind"] == "round_start" and round_meta["round_no"] == 1
    summary = writer.close_round("succeeded", reason="finish_region_reached")
    assert summary["status"] == "succeeded"
    round_meta = json.loads((directory / "round.json").read_text(encoding="utf-8"))
    assert round_meta["kind"] == "round_finish" and round_meta["finished_at"] > 0
    assert writer.directory is None


# ---------------------------------------------------------------- 外发适配器


class _NoNetwork:
    """替掉真实 urlopen，只记录调用，永不触网（测试也不该触网）。"""

    def __init__(self, monkeypatch, fail_times=None):
        self.calls = []
        self.fail_times = fail_times or 0
        self.monkeypatch = monkeypatch

    def __call__(self, request, timeout=None):
        self.calls.append((request, timeout))
        if len(self.calls) <= self.fail_times:
            raise OSError("simulated network down")

        class _Response:
            status = 200

            def __enter__(self):
                return self

            def __exit__(self, *exc):
                return False

        return _Response()


def _drain(reporter, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if reporter.status()["queued"] == 0:
            break
        time.sleep(.01)


def test_reporter_maps_event_and_field_names_from_config(tmp_path, monkeypatch):
    probe = _NoNetwork(monkeypatch)
    monkeypatch.setattr("urllib.request.urlopen", probe)
    reporter = LanEventReporter(dict(
        enabled=True, url="http://192.168.1.50:9000/report",
        events={EVENT_TARGET_DETECTED: "targetDetected"},
        field_map={"target_id": "ballId", "bbox_xyxy": "box"},
        retries=0), on_failure_path=tmp_path)
    reporter.submit(EVENT_TARGET_DETECTED, dict(
        task_id="round-a", target_id="target-001", timestamp_s=1., confidence=.5,
        label="sports_ball", bbox_xyxy=[1., 2., 3., 4.], round_id="round-a", round_no=1,
        evidence_path="internal-only-should-not-forward",
        evidence_sha256="abc123-internal-only-should-not-forward"))
    _drain(reporter)
    reporter.shutdown()

    assert len(probe.calls) == 1
    request, _ = probe.calls[0]
    body = json.loads(request.data.decode("utf-8"))
    assert body["event"] == "targetDetected"
    assert body["ballId"] == "target-001"
    assert body["box"] == [1., 2., 3., 4.]
    # 只转发 FORWARDABLE_FIELDS 白名单内的内部键（改名前判定），
    # sha256/evidence_path 等本地实现细节一律不外发。
    assert "evidence_path" not in body and "evidence_sha256" not in body
    assert set(body.keys()) == {"event", "task_id", "ballId", "timestamp_s", "confidence",
                                 "label", "box", "round_id", "round_no"}


def test_public_destination_is_blocked_and_recorded_locally(tmp_path, monkeypatch):
    probe = _NoNetwork(monkeypatch)
    monkeypatch.setattr("urllib.request.urlopen", probe)
    assert _is_public_destination("8.8.8.8") is True
    assert _is_public_destination("192.168.1.5") is False

    events = []
    reporter = LanEventReporter(dict(enabled=True, url="http://8.8.8.8/report", retries=0),
                                  on_failure_path=lambda: tmp_path,
                                  event_sink=lambda level, code, message, **detail: events.append((level, code)))
    reporter.submit(EVENT_TASK_STARTED, dict(task_id="round-a", round_id="round-a", round_no=1))
    _drain(reporter)
    reporter.shutdown()

    assert probe.calls == []  # 公网目标根本没发出任何请求
    failure_log = tmp_path / "outbox_failures.jsonl"
    assert failure_log.is_file()
    row = json.loads(failure_log.read_text(encoding="utf-8").splitlines()[0])
    assert row["error"] == "blocked_public_destination"
    assert ("warn", "report_blocked") in events
    assert reporter.status()["blocked"] == 1


def test_network_failure_never_touches_local_evidence_and_falls_back_to_outbox(tmp_path, monkeypatch):
    """核心约束：外发失败不得丢本地证据，且失败必须落盘可追查。"""
    evidence_root = tmp_path / "rounds"
    writer = RoundEvidenceWriter(evidence_root)
    source = tmp_path / "frame.jpg"
    _write_frame(source)
    evidence = dict(image_reference=str(source), image_timestamp_s=3.0, source_camera="front",
                    bbox_xyxy=[5., 5., 10., 10.], confidence=.9, label="sports_ball")
    row = writer.record_confirmation(task_id="round-x", target_id="target-001",
                                      timestamp_s=3.0, evidence=evidence)
    assert row["evidence_missing"] is False
    report_before = (evidence_root / "round-x" / "report.jsonl").read_text(encoding="utf-8")

    probe = _NoNetwork(monkeypatch, fail_times=99)
    monkeypatch.setattr("urllib.request.urlopen", probe)
    round_dir = writer.directory
    reporter = LanEventReporter(dict(
        enabled=True, url="http://192.168.1.50/report", retries=1,
        retry_backoff_s=[0.0]), on_failure_path=lambda: round_dir)
    reporter.submit(EVENT_TARGET_DETECTED, dict(task_id="round-x", target_id="target-001",
                                                 timestamp_s=3.0))
    _drain(reporter)
    reporter.shutdown()

    assert len(probe.calls) == 2  # 首发 + 1 次重试都失败
    # 本地证据完全不受外发失败影响。
    report_after = (evidence_root / "round-x" / "report.jsonl").read_text(encoding="utf-8")
    assert report_after == report_before
    assert (evidence_root / "round-x" / row["evidence_path"]).is_file()
    # 失败落盘，能追查。
    failure_log = round_dir / "outbox_failures.jsonl"
    assert failure_log.is_file()
    failure = json.loads(failure_log.read_text(encoding="utf-8").splitlines()[0])
    assert failure["event"] == EVENT_TARGET_DETECTED
    assert "simulated network down" in failure["error"]


def test_reporter_ignores_unknown_event_name(tmp_path):
    reporter = LanEventReporter(dict(enabled=True, url="http://192.168.1.1/"),
                                 on_failure_path=tmp_path)
    with pytest.raises(ValueError, match="unknown competition report event"):
        reporter.submit("not_a_real_event", {})
    reporter.shutdown()


def test_reporter_disabled_when_url_is_empty(tmp_path):
    reporter = LanEventReporter(dict(enabled=True, url=""), on_failure_path=tmp_path)
    assert reporter.enabled is False
    assert reporter.submit(EVENT_TASK_STARTED, dict(task_id="x")) is False
    reporter.shutdown()


def test_multiple_threads_do_not_interleave_json_lines(tmp_path):
    writer = RoundEvidenceWriter(tmp_path / "rounds")
    source = _write_frame(tmp_path / "f.jpg")
    evidence = dict(image_reference=source, image_timestamp_s=1.0, source_camera="front",
                    bbox_xyxy=[0., 0., 1., 1.], confidence=.5, label="sports_ball")

    def worker(index):
        writer.record_confirmation(task_id="round-mt", target_id="target-%03d" % index,
                                    timestamp_s=1.0 + index * .01, evidence=evidence)

    threads = [threading.Thread(target=worker, args=(index,)) for index in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    lines = (tmp_path / "rounds" / "round-mt" / "report.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 8
    for line in lines:
        parsed = json.loads(line)
        assert parsed["schema"] == EVIDENCE_SCHEMA


# ---------------------------------------------------------------- 端到端接线


def test_onboard_runtime_wires_evidence_report_and_event_feed(tmp_path, monkeypatch):
    """START → 3 帧同帧检测 → 确认：证据落盘、事件流、外发失败三者互不影响。"""
    import test_onboard_runtime as runtime_tests
    from host_ui.app.config import Config

    source = tmp_path / "frames" / "f1.jpg"
    _write_frame(source)

    calls = []

    def always_fail(request, timeout=None):  # noqa: ARG001 - urlopen 签名
        calls.append(request.full_url)
        raise OSError("simulated judge endpoint down")

    monkeypatch.setattr("urllib.request.urlopen", always_fail)

    settings = Config({
        "map": {"demo": False},
        "explore": {"exploration_controller": "sim_ported"},
        "competition_report": {
            "enabled": True,
            "round_dir": str(tmp_path / "rounds"),
            "reporter": {"url": "http://192.168.1.50:9000/report", "retries": 0},
        },
    })
    node = runtime_tests.prepared_node(tmp_path, settings)
    try:
        node.transport.task_callback = node.submit_task
        node.transport.detection_callback = node.receive_detection
        task_id = "rescue-round-1"
        assert node.submit_task(dict(command="START", task_id=task_id,
                                     command_id="cmd-start-1"))["ok"]

        stamp = time.monotonic()
        runtime_tests.refresh(node, stamp)
        node.tick(stamp + .04)
        for index in range(3):
            stamp = time.monotonic()
            runtime_tests.refresh(node, stamp)
            payload = dict(timestamp_s=stamp - (2 - index) * .01, image_valid=True,
                           depth_valid=True, localization_valid=True, source="synthetic_replay",
                           source_camera="front", image_reference=str(source),
                           detections=[dict(label="soccer_ball", confidence=.9, track_id="t1",
                                            bbox_xyxy=[10. + index, 10. + index, 30., 30.])])
            node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="detection",
                data=payload, sequence=300 + index, session_id="test",
                received_monotonic_s=stamp))
            assert node.flush_detections(1.0)
            node.tick(stamp + .04)

        report = tmp_path / "rounds" / task_id / "report.jsonl"
        assert report.is_file()
        lines = report.read_text(encoding="utf-8").strip().splitlines()
        assert len(lines) == 1
        row = json.loads(lines[0])
        assert row["evidence_missing"] is False
        assert row["task_id"] == task_id
        image_copy = tmp_path / "rounds" / task_id / row["evidence_path"]
        assert image_copy.is_file()

        # 事件流（实时窗口）里能看到本轮开始 + 每条上报。
        codes = [event["code"] for event in node.events.recent(50)]
        assert "competition_round_started" in codes
        assert "competition_target_evidence" in codes

        # 外发失败：URL 是本机 IP（局域网放行），但请求失败后必须落盘，不能丢本地证据。
        deadline = time.monotonic() + 2.
        failure_log = tmp_path / "rounds" / task_id / "outbox_failures.jsonl"
        while time.monotonic() < deadline and not failure_log.is_file():
            time.sleep(.02)
        assert len(calls) >= 1  # 确实尝试过外发
        assert failure_log.is_file()
        failure_events = [json.loads(line)["event"]
                          for line in failure_log.read_text(encoding="utf-8").splitlines()]
        assert EVENT_TARGET_DETECTED in failure_events

        # 本地证据在外发失败后仍完整。
        assert report.read_text(encoding="utf-8").strip().splitlines()[0] == json.dumps(
            row, ensure_ascii=False, separators=(",", ":"), default=str)
    finally:
        node.shutdown()


def test_onboard_runtime_round_finish_records_event(tmp_path):
    """结束（成功到达终点区域）也走同一事件流；不需要真运动，只要状态机推进到 succeeded。"""
    import test_onboard_runtime as runtime_tests
    from host_ui.app.config import Config

    settings = Config({
        "map": {"demo": False},
        "explore": {"exploration_controller": "sim_ported"},
        "competition_report": {"enabled": True, "round_dir": str(tmp_path / "rounds2"),
                                "reporter": {"url": ""}},
    })
    node = runtime_tests.prepared_node(tmp_path, settings)
    try:
        node.transport.task_callback = node.submit_task
        task_id = "rescue-round-2"
        assert node.submit_task(dict(command="START", task_id=task_id,
                                     command_id="cmd-start-2"))["ok"]
        assert node.competition_evidence.status()["active"] is True

        node._halt("finish_region_reached", "succeeded")

        summary_path = tmp_path / "rounds2" / task_id / "round.json"
        assert summary_path.is_file()
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        assert summary["status"] == "succeeded"
        codes = [event["code"] for event in node.events.recent(50)]
        assert "competition_round_finished" in codes
        assert node.competition_evidence.status()["active"] is False
    finally:
        node.shutdown()
