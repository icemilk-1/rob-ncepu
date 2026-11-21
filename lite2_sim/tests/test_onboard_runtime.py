"""Targeted onboard migration tests without ROS, SDK sockets or simulator scenes."""
import json
import math
from pathlib import Path
import time

import pytest

from host_ui.app.config import Config
from host_ui.app.node import HostNode
from host_ui.app.nav import PointNavigator
from host_ui.app.types import Frame, GridMap
from lite2_sim.onboard.missions import MissionLedger
from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import OnboardExecutionTransport, ShadowRosTransport, sample_age


@pytest.mark.parametrize(("unknown_x", "expected_speed"), [(.4, .25), (.1, 0.)])
def test_shared_collision_preview_slows_or_stops_before_unknown(unknown_x, expected_speed):
    grid = GridMap(30, 20, .1, (-1., -1., 0.), data=bytes(600), name="map")
    grid.set(*grid.world_to_index(unknown_x + .01, .05), 255)
    navigator = PointNavigator({"shared_exploration_core_enabled": True,
                                "inflate_m": 0., "collision_horizon_s": 1.}, {})
    blocked = navigator._blocked_for(grid)
    pose = (.05, .05, 0.)
    assert not navigator._preview_clear(grid, blocked, pose, .5, 0., 1.)
    linear, angular = navigator._safe_command(grid, blocked, pose, .5, 0.)
    assert linear == pytest.approx(expected_speed)
    assert angular == 0.
    if linear:
        assert navigator._preview_clear(grid, blocked, pose, linear, angular, 1.)


def config():
    return Config({"map": {"demo": False}, "explore": {"exploration_controller": "sim_ported"}})


def prepared_node(tmp_path, settings=None):
    node = OnboardNode(settings if settings is not None else config(), tmp_path / "tasks.json")
    transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.transport = transport
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    return node


def refresh(node, now=None):
    now = time.monotonic() if now is None else now
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(map=dict(age_s=0., source_stamp_s=100., received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=0., y=0., yaw_deg=0., frame="map",
            age_s=0., received_monotonic_s=now, map_correction_valid=True,
            map_correction_age_s=0., graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now, control=dict(armed=True, mode_confirmed=True),
            state=dict(received=now, command_received=now, basic=6, rpy_deg=[0., 0., 0.], joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (0., 0., 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now


def command(kind="GOTO", task_id="task-one", command_id="command-one", **kwargs):
    result = dict(command=kind, task_id=task_id, command_id=command_id)
    if kind == "GOTO":
        result.update(x=1., y=0.)
    result.update(kwargs)
    return result


def test_ledger_repeated_command_runs_once_and_rejects_conflict(tmp_path):
    ledger = MissionLedger(tmp_path / "ledger.json")
    calls = []
    payload = command()
    def action(request):
        calls.append(request)
        return {"ok": True}
    assert ledger.execute(payload, action)["ok"]
    assert ledger.execute(payload, action)["duplicate"]
    assert ledger.execute(dict(payload, x=2.), action)["conflict"]
    assert len(calls) == 1


def test_restart_interrupts_task_and_never_replays_reserved_command(tmp_path):
    path = tmp_path / "tasks.json"
    ledger = MissionLedger(path)
    ledger.put_task("t", "START", {}, "running")
    ledger.data["commands"]["old"] = dict(digest="d", pending=True, task_id="t")
    ledger._save()
    loaded = MissionLedger(path)
    assert loaded.task("t")["state"] == "interrupted"
    assert loaded.task() is None
    assert loaded.data["commands"]["old"]["response"]["state"] == "interrupted"


def test_sample_age_preserves_source_age_and_rejects_clock_mismatch():
    sample = dict(age_s=.11, received_monotonic_s=10.)
    assert sample_age(sample, 10.2) == pytest.approx(.31)
    assert sample_age(sample, 9.) == float("inf")


def test_same_input_reuses_original_plan_and_pure_pursuit(tmp_path):
    node = prepared_node(tmp_path)
    host = HostNode(config())
    assert node.config.get("nav") == host.config.get("nav")
    assert node.config.get("explore") == host.config.get("explore")
    grid, pose, now = node.map, (0., 0., 0.), time.monotonic()
    assert node.nav.set_goal(1., 0., None, grid, pose, now) == host.nav.set_goal(1., 0., None, grid, pose, now)
    assert node.nav.snapshot().path == host.nav.snapshot().path
    assert node.nav.update(now + .04, pose, grid) == host.nav.update(now + .04, pose, grid)
    assert node.navigation_source_identity == host.navigation_source_identity
    host.shutdown()


def test_offline_closed_loop_map_pose_to_shadow_velocity_candidate(tmp_path):
    node = prepared_node(tmp_path)
    now = time.monotonic()
    assert node.submit_task(command())["ok"]
    node.tick(now + .04)
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] > 0.
    assert candidate["shadow"] is True
    assert candidate["motion_output_enabled"] is False
    assert node.nav.snapshot().path


@pytest.mark.parametrize("failure", ["cancel", "operator", "stale_localization", "bridge_failure"])
def test_live_goto_only_sends_with_lease_and_revokes_on_stop(tmp_path, monkeypatch, failure):
    now = 100.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    node = OnboardNode(config(), tmp_path / "online-tasks.json", control_socket="/fake/control.sock")
    transport = OnboardExecutionTransport({"limits": node.config.get("limits")},
        node._callbacks, node.control_socket)
    node.transport = transport
    transport.authorization = node._can_execute_navigation
    calls = []
    diagnostics = {}

    def bridge_request(action, **kwargs):
        calls.append((action, kwargs))
        if action == "acquire":
            return {"ok": True, "token": "a" * 48}
        if action == "velocity" and kwargs["linear_m_s"] > 0 and failure == "bridge_failure":
            raise OSError("bridge disconnected")
        return {"ok": True}

    monkeypatch.setattr(transport, "_request", bridge_request)
    monkeypatch.setattr(transport, "publish_diagnostic", diagnostics.__setitem__)
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    transport._data["execution"]["command_source"] = "onboard_local"
    assert not node.arm()[0]
    node.set_operator(1)
    assert node.arm()[0]
    node.tick()
    assert calls[-1][0] == "velocity" and calls[-1][1]["linear_m_s"] == 0
    assert diagnostics["navigation_status"]["motion_output_enabled"] is True
    assert diagnostics["navigation_status"]["candidate"]["motion_output_enabled"] is False
    assert node.submit_task(command())["ok"]
    now += 0.04
    node.tick()
    assert any(action == "velocity" and 0 < data["linear_m_s"] <= 0.05 for action, data in calls)
    if failure == "cancel":
        assert node.submit_task(command("CANCEL", command_id="cancel"))["ok"]
    elif failure == "operator":
        node.release_operator(1)
    elif failure == "stale_localization":
        transport._data["localization"]["valid"] = False
        now += 0.04
        node.tick()
    else:
        now += 0.04
        node.tick()
    assert calls[-1][0] == "stop"
    assert not transport.owns_control()
    assert node.ledger.task("task-one")["state"] != "running"
    assert not node.last_stop["sdk_stop_confirmed"]
    node.shutdown()


def test_ros_task_ingress_dispatches_to_shared_mission_state_machine(tmp_path):
    node = prepared_node(tmp_path)
    node.transport.task_callback = node.submit_task
    payload = command()
    node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="task", data=payload,
                               sequence=100, session_id="test", received_monotonic_s=time.monotonic()))
    assert node.ledger.task("task-one")["state"] == "running"


@pytest.mark.parametrize("public_rgb", [False, True])
def test_ros_detection_ingress_confirms_and_records_rescue_target(
        tmp_path, public_rgb, monkeypatch, record_property):
    node = prepared_node(tmp_path, Config({"explore": {"shared_core_enabled": True}}))
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    node.transport.task_callback = node.submit_task
    node.transport.detection_callback = node.receive_detection
    assert node.submit_task(command("START", task_id="rescue-task", command_id="rescue-start"))["ok"]
    stamp = time.monotonic()
    refresh(node, stamp)
    node.tick(stamp + .04)
    before_report = node.transport.candidate
    assert before_report["linear_m_s"] > 0.
    assert before_report["motion_output_enabled"] is False
    if public_rgb:
        artifact = Path(__file__).resolve().parents[2] / "research/rescue_vision/results/public_rgb_closed_loop.json"
        if not artifact.is_file():
            pytest.skip("generate the public RGB detector replay first")
        replay = json.loads(artifact.read_text(encoding="utf-8"))
        assert replay["detector_executed"]
        frames = replay["detection_frames"]
        assert len(frames) == 3
    for sequence in range(3):
        stamp = time.monotonic()
        refresh(node, stamp)
        payload = dict(timestamp_s=stamp - (2 - sequence) * .01, image_valid=True, depth_valid=True,
                localization_valid=True, source="synthetic_replay", image_reference="fixture.jpg",
                source_camera="front", detections=[dict(
                    label="soccer_ball", confidence=.9, xyz_map=[1., 2., 0.])])
        if public_rgb:
            payload = dict(frames[sequence], source="public_rgb_synthetic_depth_tf",
                           image_reference=replay["rgb_frames"][sequence])
        node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="detection", data=payload,
            sequence=200 + sequence, session_id="test", received_monotonic_s=stamp))
        assert node.flush_detections(1.0)
        node.tick(stamp + .04)
    assert len(node.rescue_mission.results) == 1
    assert node.rescue_mission.results[0]["target_id"] == "target-001"
    assert node.rescue_mission.state in ("perceiving", "navigating")
    target_records = node.ledger.target_records("rescue-task")
    assert len(target_records) == 1
    assert target_records[0]["report_count"] == 1
    assert target_records[0]["localization_status"] == "LOCATED"
    assert target_records[0]["stage_id"] == "S0"
    assert target_records[0]["type"] == "TargetReported"
    assert target_records[0]["image_reference"] == (replay["rgb_frames"][-1] if public_rgb else "fixture.jpg")
    assert target_records[0]["image_camera"] == payload["source_camera"]
    assert target_records[0]["image_timestamp_s"] == target_records[0]["location_timestamp_s"]
    stamp = time.monotonic()
    refresh(node, stamp)
    node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="detection", data=payload,
        sequence=203, session_id="test", received_monotonic_s=stamp))
    assert node.flush_detections(1.)
    node.tick(stamp + .04)
    assert node.nav.state in ("following", "aligning")
    assert node.transport.candidate["linear_m_s"] > 0.
    assert node.transport.candidate["motion_output_enabled"] is False
    after_report = node.transport.candidate
    assert node.ledger.task("rescue-task")["state"] == "running"
    assert MissionLedger(tmp_path / "tasks.json").target_records("rescue-task") == target_records
    # Advance the task clock without injecting a replacement camera frame.
    later = time.monotonic() + 3.
    with monkeypatch.context() as clock:
        clock.setattr(time, "monotonic", lambda: later)
        refresh(node, later)
        node.tick(later)
    assert node.rescue_mission.target_states["target-001"]["state"] == "LOST"
    assert node.ledger.target_records("rescue-task") == target_records
    # Feed back a point-model pose integrated from shadow output.
    goal = node.nav.snapshot().goal
    assert goal is not None
    grid = node.map
    x = y = heading = 0.
    distance = 0.
    dt = .1
    for step in range(1, 401):
        now = later + step * dt
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", lambda: now)
            refresh(node, now)
            node.transport._data["localization"].update(x=x, y=y, yaw_deg=math.degrees(heading))
            node._on_frame(Frame("onboard_ros", now, (x, y, 0.),
                (0., 0., math.degrees(heading)),
                velocity_body=(node.transport.candidate["linear_m_s"], 0., 0.), basic=6))
            node.tick(now)
        if node.exploration_state["goals_visited"] == 1:
            break
        candidate = node.transport.candidate
        assert candidate["motion_output_enabled"] is False
        assert node.nav.state == "arrived" or candidate["linear_m_s"] or candidate["angular_rad_s"], (
            step, node.nav.state, node.nav.snapshot().message, candidate.get("zero_reason"))
        advance = candidate["linear_m_s"] * dt
        turn = candidate["angular_rad_s"] * dt
        x += advance * math.cos(heading + turn / 2)
        y += advance * math.sin(heading + turn / 2)
        heading += turn
        distance += abs(advance)
        assert grid.at(*grid.world_to_index(x, y)) == 0
    assert node.exploration_state["goals_visited"] == 1, (goal, x, y, node.exploration_state["message"],
        node.nav.state, node.transport.candidate, node.ledger.task("rescue-task")["state"])
    assert distance > 0.
    arrival_s = now
    # Fresh closed-map observations let Frontier decide the task is finished.
    for row in range(grid.height):
        for column in range(grid.width):
            edge = column in (0, grid.width - 1) or row in (0, grid.height - 1)
            grid.set(column, row, 100 if edge else 0)
    for revision in range(100, 116):
        elapsed = .1 + revision - 100
        now = arrival_s + elapsed
        grid.source_stamp = revision
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", lambda: now)
            refresh(node, now)
            node.transport._data["localization"].update(x=x, y=y, yaw_deg=math.degrees(heading))
            node.tick(now)
        if node.ledger.task("rescue-task")["state"] == "succeeded":
            break
    assert node.exploration_state["shared_core"]["status"] == "map_complete"
    assert node.exploration_state["goals_visited"] == 1
    assert node.rescue_mission.state == "completed"
    reopened = MissionLedger(tmp_path / "tasks.json")
    assert reopened.task("rescue-task")["state"] == "succeeded"
    assert reopened.target_records("rescue-task") == target_records
    record_property("rescue_replay_result", json.dumps(dict(
        rgb_source=payload["source"], map_depth_tf_and_motion="synthetic",
        motion_output_enabled=False,
        before_report=[before_report["linear_m_s"], before_report["angular_rad_s"]],
        after_report=[after_report["linear_m_s"], after_report["angular_rad_s"]],
        integrated_distance_m=distance, arrival_steps=step, final_pose=[x, y, math.degrees(heading)],
        frontier_status=node.exploration_state["shared_core"]["status"],
        ledger_task_state=reopened.task("rescue-task")["state"],
        target=target_records[0]), ensure_ascii=False, allow_nan=False))


@pytest.mark.parametrize("stage", ["ramp", "tunnel"])
def test_unlocated_suspect_and_bad_vision_payload_never_cancel_navigation(tmp_path, stage):
    node = prepared_node(tmp_path)
    node._stage_ids = [stage]
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    refresh(node)
    assert node.submit_task(command("START", task_id="vision-safety", command_id="start"))["ok"]
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    nav_state = node.nav.state
    assert nav_state in ("following", "aligning")
    node.receive_detection(dict(timestamp_s=now, source_camera="front", image_valid=True,
        depth_valid=False, localization_valid=False, detections=[dict(label="sports_ball",
            confidence=.9, track_id="temporary", bbox_xyxy=[1., 1., 8., 8.])]))
    assert node.flush_detections(1.)
    assert node.nav.state == nav_state
    before = dict(node.transport.candidate)
    assert node.task_snapshot()["last_reobserve"] is None
    node.receive_detection(dict(timestamp_s=now + .1, source_camera="front", image_valid=True,
        depth_valid=False, localization_valid=False, detections=[dict(label="sports_ball",
            confidence=.9, track_id="temporary", bbox_xyxy=[1., 1., 8., 8.])]))
    assert node.flush_detections(1.)
    observation = node.task_snapshot()["last_reobserve"]
    assert observation["stage_id"] == stage and observation["outcome"] == "deferred"
    assert node.ledger.task()["state"] == "running"
    assert node.nav.state == nav_state and node.transport.candidate == before
    node.receive_detection(dict(timestamp_s=float("nan"), image_valid=True, detections=[]))
    assert node.flush_detections(1.)
    assert node._vision_errors == 1
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    assert node.nav.state in ("following", "aligning")


@pytest.mark.parametrize("outcome", ["timeout", "success", "feedback_error"])
def test_runtime_approved_observation_outcomes(tmp_path, outcome):
    node = prepared_node(tmp_path)
    feedback = {"approved": True}
    node._observation_feedback = lambda stage_id: feedback
    node._observation_limit = 1
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    for stamp in (now, now + .1):
        node.receive_detection(dict(timestamp_s=stamp, image_valid=True,
            detections=[dict(label="ball", confidence=.9, track_id="one", pixel=[10., 10.])]))
        assert node.flush_detections()
    assert node.ledger.task()["state"] == "paused"
    assert node.transport.candidate["linear_m_s"] == 0.
    _, observation = node._active_observation
    while time.monotonic() <= observation.requested_s:
        time.sleep(.001)
    approved_at = time.monotonic()
    feedback.update(stationary=True, feedback_s=approved_at)
    node._tick_observation(approved_at, None)
    assert observation.state == "observing"
    if outcome == "feedback_error":
        def failing_feedback(stage_id):
            raise RuntimeError("executor disconnected")
        node._observation_feedback = failing_feedback
        stamp = time.monotonic()
        refresh(node, stamp)
        node.tick(stamp)
        assert node.last_reobserve["reason"] == "observation_approval_missing"
        assert node.ledger.task()["state"] == "paused"
        assert node.transport.candidate["linear_m_s"] == node.transport.candidate["angular_rad_s"] == 0.
        return
    if outcome == "success":
        for age in (.2, 0.):
            capture = time.monotonic()
            refresh(node, capture)
            feedback["feedback_s"] = capture
            node.receive_detection(dict(timestamp_s=now + .2, image_valid=True,
                received_monotonic_s=capture, source_age_at_ingress_s=age,
                localization_valid=True, detections=[dict(label="ball", confidence=.9,
                    track_id="one", pixel=[10., 10.], xyz_map=[1., 2., 0.])]))
            assert node.flush_detections()
            if age:
                assert node.ledger.task()["state"] == "paused"
                assert node.ledger.target_records("task-one") == []
        assert node.last_reobserve["reason"] == "target_reobserved"
        assert node.ledger.task()["state"] == "running"
        assert len(node.ledger.target_records("task-one")) == 1
        return
    timeout = approved_at + 2.1
    feedback["feedback_s"] = timeout
    refresh(node)
    node._tick_observation(timeout, None)
    assert node.last_reobserve["reason"] == "observation_timeout"
    assert node.ledger.task()["state"] == "running"
    for stamp in (now + .3, now + .4):
        node.receive_detection(dict(timestamp_s=stamp, image_valid=True,
            detections=[dict(label="ball", confidence=.9, track_id="two", pixel=[120., 120.])]))
        assert node.flush_detections()
    assert node.last_reobserve["reason"] == "observation_limit_reached"
    assert node.ledger.task()["state"] == "running"


def test_shadow_reobserve_timeout_resumes_exploration_via_task_commands(tmp_path):
    from lite2_sim.onboard.rescue_observation import StationaryObservation

    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    assert node.nav.state in ("following", "aligning")
    previous_memory = node.explorer.suppressed.copy()

    observation = StationaryObservation(now)
    assert node.submit_task(command("PAUSE", command_id="observation-pause"))["ok"]
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] == candidate["angular_rad_s"] == 0.
    assert candidate["motion_output_enabled"] is False
    assert node.last_stop["sdk_stop_confirmed"] is False
    assert observation.advance(now + .1, approved=True, stationary=False) == "waiting_for_stop"
    # Replay executor fixture. A zero shadow candidate is not a stop acknowledgement.
    assert observation.advance(now + .2, approved=True, stationary=True,
                               feedback_s=now + .19) == "observing"
    assert observation.advance(now + 2.3, approved=True, stationary=True,
                               feedback_s=now + 2.29) == "finished"
    assert observation.reason == "observation_timeout"
    assert node.ledger.task()["state"] == "paused"
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="observation-resume"))["ok"]
    resumed = time.monotonic()
    refresh(node, resumed)
    node.tick(resumed + .04)
    assert node.ledger.task()["state"] == "running"
    assert node.explorer.suppressed == previous_memory
    assert node.nav.state in ("following", "aligning")


def test_stationary_observation_requires_new_feedback_and_times_out():
    from lite2_sim.onboard.rescue_observation import StationaryObservation

    observation = StationaryObservation(1.)
    assert observation.advance(1.1, approved=True, stationary=True,
                               feedback_s=1.) == "waiting_for_stop"
    assert observation.advance(1.2, approved=True, stationary=True,
                               feedback_s=1.15) == "observing"
    assert observation.advance(1.3, approved=True, stationary=True,
                               feedback_s=1.25, evidence_s=1.1) == "observing"
    assert observation.advance(3.3, approved=True, stationary=True,
                               feedback_s=3.25) == "finished"
    assert observation.reason == "observation_timeout"
    stalled = StationaryObservation(1.)
    assert stalled.advance(2., approved=True, stationary=False) == "finished"
    assert stalled.reason == "stop_ack_timeout"


def test_vision_worker_discards_frames_past_total_age_budget(tmp_path):
    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    node.receive_detection(dict(timestamp_s=now, image_valid=True,
        received_monotonic_s=now - .3, source_age_at_ingress_s=.3,
        detections=[dict(label="ball", confidence=.9)]))
    assert node.flush_detections()
    assert node.victim_tracker.snapshot() == []
    assert node.task_snapshot()["vision_worker"]["dropped"] == 1


def test_rescue_configuration_controls_confirmation_and_filters_decoys(tmp_path):
    settings = config()
    settings.set("onboard.vision.min_frames", 2)
    node = prepared_node(tmp_path, settings)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    now = time.monotonic()
    for index in range(2):
        node.receive_detection(dict(timestamp_s=now + .1 * index, image_valid=True,
            localization_valid=True, detections=[
                dict(label="rock", confidence=.99, xyz_map=[2., 0., 0.]),
                dict(label="ball", confidence=.9, xyz_map=[1., 0., 0.])]))
        assert node.flush_detections()
    assert len(node.victim_tracker.snapshot()) == 1
    records = node.ledger.target_records("task-one")
    assert len(records) == 1 and records[0]["confirming_frames"] == 2


def test_cancelled_rescue_can_restart_without_old_target_evidence(tmp_path):
    node = prepared_node(tmp_path)
    for y in range(node.map.height):
        for x in range(48, node.map.width):
            node.map.set(x, y, 255)
    assert node.submit_task(command("START"))["ok"]
    node.receive_detection(dict(timestamp_s=time.monotonic(), image_valid=True,
        localization_valid=True, detections=[dict(label="ball", confidence=.9, xyz_map=[1., 2., 0.])]))
    assert node.flush_detections()
    assert len(node.victim_tracker.snapshot()) == 1
    assert node.submit_task(command("CANCEL", command_id="cancel-first"))["ok"]
    refresh(node)
    assert node.submit_task(command("START", task_id="second", command_id="start-second"))["ok"]
    assert node.victim_tracker.snapshot() == []
    assert node.rescue_mission.target_states == {}
    assert node.ledger.target_records("second") == []


def test_ros_heartbeat_refreshes_operator_lease(tmp_path):
    node = prepared_node(tmp_path)
    node.last_operator_activity = time.monotonic() - 10.
    node.transport.heartbeat_callback = node.note_operator_activity
    node.transport.ingest(dict(schema="lite2-onboard-ipc-v1", type="heartbeat", data={},
                               sequence=100, session_id="test", received_monotonic_s=time.monotonic()))
    assert node.last_operator_activity > time.monotonic() - 1.


def test_task_duplicate_does_not_replan_and_pause_resume_cancel(tmp_path):
    node = prepared_node(tmp_path)
    request = command()
    assert node.submit_task(request)["ok"]
    planned = node.nav.snapshot().planned_at
    assert node.submit_task(request)["duplicate"]
    assert node.submit_task(command(command_id="again"))["duplicate"]
    assert node.nav.snapshot().planned_at == planned
    paused = node.submit_task(command("PAUSE", command_id="pause"))
    assert paused["state"] == "paused"
    assert paused["stop"]["sdk_stop_confirmed"] is False
    assert node.transport.candidate["linear_m_s"] == 0.
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="resume"))["state"] == "running"
    assert node.submit_task(command("CANCEL", command_id="cancel"))["state"] == "cancelled"
    assert node.ledger.task() is None


def test_exploration_pause_preserves_failure_memory_on_resume(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.explorer.blacklist(1., 0., "blocked", time.monotonic())
    memory = list(node.explorer.suppressed)
    node.submit_task(command("PAUSE", command_id="pause"))
    assert node.exploration_state["state"] == "paused"
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="resume"))["ok"]
    assert node.explorer.suppressed == memory


def test_paused_exploration_keeps_memory_during_sensor_fault(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.explorer.blacklist(1., 0., "blocked", time.monotonic())
    memory = list(node.explorer.suppressed)
    node.submit_task(command("PAUSE", command_id="pause"))
    node.transport._data["localization"]["map_correction_valid"] = False
    node.tick()
    assert node.exploration_state["state"] == "paused"
    refresh(node)
    assert node.submit_task(command("RESUME", command_id="resume"))["ok"]
    assert node.explorer.suppressed == memory


def test_network_timeout_stops_even_when_require_operator_is_disabled(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command())["ok"]
    node.config.update({"safety": {"require_operator": False}})
    node.last_operator_activity = time.monotonic() - 20.
    node.tick()
    assert node.ledger.task()["state"] == "paused"
    assert node.last_stop["reason"] == "operator_link_timeout"
    assert node.transport.candidate["linear_m_s"] == 0.
    refresh(node)
    node.tick()
    assert node.ledger.task()["state"] == "paused"
    assert node.nav.state == "cancelled"


@pytest.mark.parametrize("fault", ["stale_lidar", "stale_depth", "stale_execution", "stale_correction"])
def test_fresh_vendor_state_cannot_bypass_other_input_freshness(tmp_path, fault):
    node = prepared_node(tmp_path)
    if fault.startswith("stale_") and fault.split("_")[1] in ("lidar", "depth"):
        node.transport._data["sensors"][fault.split("_")[1]]["age_s"] = 10.
    elif fault == "stale_execution":
        node.transport._data["execution"]["received_monotonic_s"] -= 10.
    else:
        node.transport._data["localization"]["graph_active"] = False
    node.transport.send_velocity(.3, .1)
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] == candidate["angular_rad_s"] == 0.
    assert candidate["zero_reason"]
    assert candidate["motion_output_enabled"] is False


def test_exact_tf_with_unverified_map_correction_is_rejected(tmp_path):
    node = prepared_node(tmp_path)
    node.transport._data["localization"]["map_correction_valid"] = False
    assert node.map_pose() is None
    assert node.submit_task(command())["message"] == "localization_invalid"


def test_fresh_graph_activity_keeps_accepted_correction_valid_after_eight_seconds(tmp_path):
    node = prepared_node(tmp_path)
    node.transport._data["localization"]["map_correction_age_s"] = 10.

    status = node.transport.status()

    assert status["localization"]["valid"] is True
    assert status["localization"]["map_correction_age_s"] > 8.


def test_shadow_candidate_has_finite_lease_and_no_sdk_authority(tmp_path):
    node = prepared_node(tmp_path)
    node.transport.send_velocity(.3, .1)
    candidate = node.transport.candidate
    assert candidate["linear_m_s"] == pytest.approx(.3)
    assert candidate["shadow"] is True
    assert candidate["motion_output_enabled"] is False
    assert candidate["authority"] == "shadow_no_sdk"
    assert candidate["valid_until_monotonic_s"] - candidate["created_monotonic_s"] <= .25
    assert node.arm()[0] is False
    assert node.posture("stand")[0] is False
    assert node.set_teleop(.2, .1, True)[0] is False


def test_partial_task_operation_exception_clears_previous_candidate(tmp_path, monkeypatch):
    node = prepared_node(tmp_path)
    node.transport.send_velocity(.2, 0.)
    def broken(kind, request):
        node.safety.set_nav_command(.4, .2, True)
        raise RuntimeError("operation failed after state change")
    monkeypatch.setattr(node, "_start_task", broken)
    response = node.submit_task(command())
    assert response["ok"] is False
    assert node.transport.candidate["linear_m_s"] == 0.
    assert node.ledger.task("task-one")["state"] == "failed"


def test_empty_transport_status_is_valid_json(tmp_path):
    node = OnboardNode(config(), tmp_path / "tasks.json")
    transport = ShadowRosTransport({}, node._callbacks)
    assert json.dumps(transport.status(), allow_nan=False)


def test_goto_arrival_does_not_establish_race_stage_completion(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command())["ok"]
    node.transport._data["localization"]["x"] = 1.
    node.tick()
    assert node.ledger.task("task-one")["state"] == "succeeded"
    observer = node.task_snapshot()["stage_observer"]
    assert observer["stage_passed"] is False
    assert observer["motion_gate_validated"] is False
    assert observer["state"] != "complete"


def test_closed_map_revisions_finish_frontier_rescue_and_ledger(tmp_path, monkeypatch):
    from lite2_sim.onboard.runtime_node import load_onboard_config

    config_path = tmp_path / "host-config.json"
    config_path.write_text(json.dumps({"explore": {"exploration_controller": "sim_ported",
                                                  "shared_core_enabled": False}}), encoding="utf-8")
    settings = load_onboard_config(config_path)
    node = prepared_node(tmp_path, settings)
    grid = node.map
    for x in range(grid.width):
        grid.set(x, 0, 100)
        grid.set(x, grid.height - 1, 100)
    for y in range(grid.height):
        grid.set(0, y, 100)
        grid.set(grid.width - 1, y, 100)
    grid.source_stamp = 100.
    assert node.submit_task(command("START"))["ok"]
    origin = time.monotonic()
    for elapsed, revision in ((.05, 100.), (4., 100.), (5., 101.), (6., 102.)):
        grid.source_stamp = revision
        now = origin + elapsed
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", lambda: now)
            refresh(node, now)
            node.tick(now)
        if revision < 102.:
            assert node.ledger.task("task-one")["state"] == "running"
    assert node.exploration_state.get("shared_core", {}).get("status") == "map_complete", node.exploration_state
    assert node.rescue_mission.state == "completed"
    assert node.ledger.task("task-one")["state"] == "succeeded"
    assert node.transport.candidate["linear_m_s"] == node.transport.candidate["angular_rad_s"] == 0.


def test_frontier_completion_signal_finishes_rescue_and_ledger_in_same_tick(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command("START"))["ok"]
    node.rescue_mission.select_goal((1., 0.))
    node.nav.finish("arrived", "fixture arrival")
    node._set_exploration("completed", "fixture: no remaining frontier")
    now = time.monotonic()
    refresh(node, now)
    node.tick(now + .04)
    assert node.rescue_mission.state == "completed"
    assert node.ledger.task("task-one")["state"] == "succeeded"
    assert node.transport.candidate["linear_m_s"] == node.transport.candidate["angular_rad_s"] == 0.


def test_blocked_goto_has_final_failure_result(tmp_path):
    node = prepared_node(tmp_path)
    assert node.submit_task(command())["ok"]
    node.nav.finish("blocked", "path obstacle")
    node.tick()
    assert node.ledger.task("task-one")["state"] == "failed"
    assert node.ledger.task("task-one")["result"] == "blocked"
