"""Offline end-to-end RACE replay through lite2_sim.onboard test doubles.

No ROS, no robot, no motion.  Reuses the ShadowRosTransport / OnboardNode
harness from lite2_sim/tests/test_race_runtime_wiring.py and drives the full
RACE lifecycle plus recorded-telemetry input gaps.

Usage:
    python navigation_benchmark/race_runtime_replay.py [--json out.json]
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim" / "controllers" / "sensor_capture"))

from host_ui.app.config import Config  # noqa: E402
from host_ui.app.node import HostNode  # noqa: E402
from host_ui.app.types import Frame, GridMap  # noqa: E402
from lite2_sim.onboard.runtime import OnboardNode  # noqa: E402
from lite2_sim.onboard.transport import ShadowRosTransport  # noqa: E402

FINISH = {"x": 1.0, "y": 0.0, "radius_m": 0.5}


class Clock:
    def __init__(self, now=1000.0):
        self.now = float(now)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += float(seconds)


def config(race_cfg=None):
    data = {"map": {"demo": False}, "nav": {"motion_source": "custom"}}
    if race_cfg:
        data["race"] = dict(race_cfg)
    return Config(data)


def refresh(node, clock, pose=(0., 0., 0.), localization_valid=True,
            map_valid=True, map_age_s=0.0):
    now = clock.now
    x, y, yaw = pose
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(
        map=dict(age_s=0.0 if map_valid else 1e9, source_stamp_s=100.,
                 received_monotonic_s=now),
        localization=dict(valid=bool(localization_valid), exact_tf=True,
                          x=x, y=y, yaw_deg=yaw, frame="map", age_s=0.,
                          received_monotonic_s=now, map_correction_valid=True,
                          map_correction_age_s=0., graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now,
                       control=dict(armed=True, mode_confirmed=True),
                       state=dict(received=now, command_received=now, basic=6,
                                  rpy_deg=[0., 0., 0.], joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (x, y, 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now


def prepared(clock, race_cfg=None, big=False):
    node = OnboardNode(config(race_cfg), Path(tempfile.mkdtemp()) / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")},
                                        node._callbacks)
    node.transport.bridge_armed = lambda *args, **kwargs: True
    if big:
        grid = GridMap(400, 400, .05, (-5., -5., 0.), data=bytes(160000), name="map")
    else:
        grid = GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map")
    node.load_map(grid)
    refresh(node, clock)
    node.motion_output_enabled = True
    node.operator_id = "field-operator"
    return node


def race(command="RACE", task_id="race-one", command_id="race-command", **kwargs):
    payload = dict(command=command, task_id=task_id, command_id=command_id)
    payload.update(kwargs)
    return payload


def scenario_full_chain():
    clock = Clock()
    with patch("time.monotonic", clock):
        node = prepared(clock)
        admission = node.submit_task(race(finish_region=dict(FINISH)))
        if not admission.get("ok"):
            return "full_chain", False, {"admission": admission}
        wait = node.task_snapshot()["race"]["status"]
        refresh(node, clock)
        node.tick()
        mission = node._race_mission
        if mission.goal is None:
            return "full_chain", False, {"error": "no first goal",
                                         "mission": mission.snapshot()}
        first_goal = tuple(mission.goal)
        refresh(node, clock, pose=(first_goal[0], first_goal[1], 0.))
        node.tick()
        segment = mission.segment
        # Teleport to the finish region (simulated arrival).
        refresh(node, clock, pose=(FINISH["x"], FINISH["y"], 0.))
        node.tick()
        finishing = mission.status
        finish_cmd = node.submit_task(race("RACE_FINISH", command_id="finish-1"))
        for _ in range(3):
            refresh(node, clock, pose=(FINISH["x"], FINISH["y"], 0.))
            node.tick()
        pending = mission.status
        report = mission.finish_report
        ack = node.submit_task(race("RACE_ACK", command_id="ack-1"))
        final_state = node.ledger.task("race-one")["state"]
        passed = (wait in ("waiting_for_map", "driving") and mission.segment >= 1
                  and finishing == "finishing" and finish_cmd.get("ok")
                  and pending == "finish_pending" and bool(report)
                  and ack.get("ok") and final_state == "succeeded")
        return "full_chain", passed, dict(
            admission_state=admission.get("state"), initial=wait,
            first_goal=list(first_goal), segment=segment, finishing=finishing,
            finish_confirm=finish_cmd.get("ok"), pending=pending,
            report=report, ack=ack, final_state=final_state)


def scenario_input_fault():
    clock = Clock()
    with patch("time.monotonic", clock):
        node = prepared(clock)
        node.submit_task(race(finish_region=dict(FINISH)))
        refresh(node, clock, localization_valid=False)
        node.tick()
        waiting = node._race_mission.status
        no_goal = node._race_mission.goal is None
        zero = node.transport.candidate["linear_m_s"]
        clock.advance(11.0)
        refresh(node, clock, localization_valid=False)
        node.tick()
        after_fault = node._race_mission.status
        paused_state = node.ledger.task("race-one")["state"]
        # The runtime pauses the task on the sensor fault (operator must
        # resume); the module's own fault_timeout is covered by the pure replay.
        refresh(node, clock)
        resume = node.submit_task(race("RESUME", command_id="resume-1"))
        refresh(node, clock)
        node.tick()
        resumed = node._race_mission.status
        passed = (waiting == "waiting_for_map" and paused_state == "paused"
                  and no_goal and abs(zero) < 1e-9
                  and after_fault == "paused" and resume.get("ok")
                  and resumed == "driving")
        return "input_fault_pauses_and_resumes", passed, dict(
            waiting=waiting, ledger_after_fault=paused_state, no_goal=no_goal,
            candidate_linear=zero, after_fault=after_fault,
            resume=resume.get("state"), resumed=resumed)


def scenario_goal_rejected():
    clock = Clock()
    with patch("time.monotonic", clock):
        node = prepared(clock)
        node.submit_task(race(finish_region=dict(FINISH)))
        with patch.object(HostNode, "set_goal",
                          lambda self, x, y, yaw=None: (False, "planning_rejected_test")):
            for _ in range(3):
                refresh(node, clock)
                node.tick()
            # The third rejection is applied inside the same tick after the
            # decision; one more tick forwards the failed decision to _halt.
            refresh(node, clock)
            node.tick()
        status = node._race_mission.status
        reason = node._race_mission.reason
        state = node.ledger.task("race-one")["state"]
        passed = (status == "failed" and reason == "goal_rejected_limit"
                  and state == "failed")
        return "goal_rejected_limit", passed, dict(
            status=status, reason=reason, ledger=state,
            failures=node._race_mission.failures)


def scenario_goal_timeout():
    clock = Clock()
    with patch("time.monotonic", clock):
        node = prepared(clock)
        node.submit_task(race(finish_region=dict(FINISH)))
        refresh(node, clock)
        node.tick()
        if node._race_mission.goal is None:
            return "no_progress_fail_closed", False, {"error": "no first goal"}
        for _ in range(3):
            clock.advance(26.0)
            refresh(node, clock)
            node.tick()
        status = node._race_mission.status
        reason = node._race_mission.reason
        state = node.ledger.task("race-one")["state"]
        # The runtime's nav reports blocked first; both branches are the same
        # fail-closed outcome (3 failures -> failed).
        passed = (status == "failed"
                  and reason in ("goal_timeout_limit", "goal_blocked_limit")
                  and state == "failed")
        return "no_progress_fail_closed", passed, dict(
            status=status, reason=reason, ledger=state,
            failures=node._race_mission.failures,
            note="pure module replay covers goal_timeout_limit exactly; the "
                 "runtime end-to-end hits goal_blocked_limit from nav state")


def scenario_paused_no_auto_resume():
    clock = Clock()
    with patch("time.monotonic", clock):
        node = prepared(clock)
        calls = []
        with patch.object(HostNode, "set_goal",
                          lambda self, x, y, yaw=None: (calls.append((x, y)), (True, "spy_ok"))[1]):
            node.submit_task(race(finish_region=dict(FINISH)))
            refresh(node, clock)
            node.tick()
            running_calls = len(calls)
            pause = node.submit_task(race("PAUSE", command_id="pause-1"))
            refresh(node, clock)
            node.tick()
            paused_calls = len(calls)
            paused_status = node._race_mission.status
            zero = node.transport.candidate["linear_m_s"]
            resume = node.submit_task(race("RESUME", command_id="resume-1"))
            refresh(node, clock)
            node.tick()
            resumed_calls = len(calls)
        passed = (running_calls >= 1 and pause.get("ok")
                  and paused_status == "paused" and paused_calls == running_calls
                  and abs(zero) < 1e-9 and resume.get("ok")
                  and resumed_calls > running_calls)
        return "paused_no_auto_resume", passed, dict(
            running_calls=running_calls, paused_calls=paused_calls,
            resumed_calls=resumed_calls, paused_status=paused_status,
            candidate_linear=zero, pause=pause.get("state"),
            resume=resume.get("state"))


def scenario_historical_inputs(path):
    samples = json.loads(path.read_text(encoding="utf-8")).get("samples") or []
    if not samples:
        return "historical_input_gaps", False, {"error": "no samples"}
    clock = Clock()
    statuses = []
    with patch("time.monotonic", clock):
        node = prepared(clock, race_cfg={"goal_timeout_s": 3600,
                                         "wait_timeout_s": 3600,
                                         "fault_timeout_s": 3600}, big=True)
        node.submit_task(race(finish_region=dict(x=0.5, y=-2.5, radius_m=0.5)))
        for sample in samples:
            state = sample.get("state") or {}
            loc = state.get("localization") or {}
            health = state.get("map_health") or {}
            clock.now = float(sample.get("time") or clock.now)
            pose = (float(loc.get("x") or 0.), float(loc.get("y") or 0.),
                    float(loc.get("yaw_deg") or 0.))
            refresh(node, clock, pose=pose,
                    localization_valid=bool(loc.get("valid")),
                    map_valid=bool(health.get("valid")),
                    map_age_s=float(health.get("age_s") or 0.0))
            node.tick()
            statuses.append((bool(loc.get("valid")), bool(health.get("valid")),
                             node._race_mission.status))
        invalid_statuses = [s for v, m, s in statuses if not (v and m)]
        valid_statuses = [s for v, m, s in statuses if v and m]
        bad_invalid = [s for s in invalid_statuses if s not in ("waiting_for_map", "failed")]
        bad_valid = [s for s in valid_statuses[-20:] if s not in
                     ("driving", "waiting_for_clearance", "finishing", "finish_pending", "completed")]
        passed = not bad_invalid and not bad_valid
        return "historical_input_gaps", passed, dict(
            samples=len(statuses), valid_samples=len(valid_statuses),
            invalid_samples=len(invalid_statuses),
            invalid_status_counts={s: invalid_statuses.count(s) for s in set(invalid_statuses)},
            valid_tail_counts={s: valid_statuses[-20:].count(s) for s in set(valid_statuses[-20:])},
            bad_invalid=bad_invalid[:5], bad_valid=bad_valid[:5],
            source=str(path.relative_to(ROOT)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()
    telemetry = ROOT / "docs/acceptance/manual_05mps_20261114.json"
    scenarios = [
        scenario_full_chain(),
        scenario_input_fault(),
        scenario_goal_rejected(),
        scenario_goal_timeout(),
        scenario_paused_no_auto_resume(),
        scenario_historical_inputs(telemetry),
    ]
    results = []
    failed = 0
    for name, passed, details in scenarios:
        results.append(dict(name=name, passed=bool(passed), details=details))
        print("%s  %s  %s" % ("PASS" if passed else "FAIL", name,
                              json.dumps(details, ensure_ascii=False, default=str)))
        failed += 0 if passed else 1
    summary = dict(runtime_sha256=__import__("hashlib").sha256(
        (ROOT / "lite2_sim/onboard/runtime.py").read_bytes()).hexdigest(),
        scenarios=len(results), passed=len(results) - failed, failed=failed,
        results=results)
    print("\nSUMMARY %d/%d passed" % (len(results) - failed, len(results)))
    if args.json:
        args.json.write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                             encoding="utf-8")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())