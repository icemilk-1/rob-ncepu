"""Offline simulated execution-bridge check for the onboard runtime.

This does NOT talk to ROS, Lite2 or the vendor SDK. On this Windows interpreter
``socket.AF_UNIX`` is unavailable, so the bridge is substituted at
``OnboardExecutionTransport._request``'s boundary: every acquire / prepare /
velocity / stop / estop request is recorded and answered like the real local
bridge would. The recorded calls are evidence for the software data path only.
"""
from __future__ import annotations

import json
import time
from pathlib import Path
import sys

ROOT = Path(r"F:\airace_clean")
sys.path.insert(0, str(ROOT))

from host_ui.app.config import Config  # noqa: E402
from host_ui.app.types import Frame, GridMap  # noqa: E402
from lite2_sim.onboard.runtime import OnboardNode  # noqa: E402
from lite2_sim.onboard.transport import OnboardExecutionTransport, ShadowRosTransport  # noqa: E402

OUT = ROOT / "tmp_test/xavier_demo_20261119"
LEDGER = OUT / "sim_exec_bridge_tasks.json"
REPORT = OUT / "SIM_EXEC_BRIDGE_REPORT_20261119.json"


def config():
    return Config({"map": {"demo": False}, "explore": {"exploration_controller": "sim_ported"}})


def refresh(node, now=None):
    now = time.monotonic() if now is None else now
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0.0, received_monotonic_s=now)
    transport._data = dict(
        map=dict(age_s=0.0, source_stamp_s=100.0, received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=0.0, y=0.0, yaw_deg=0.0, frame="map",
                          age_s=0.0, received_monotonic_s=now, map_correction_valid=True,
                          map_correction_age_s=0.0, graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now, control=dict(armed=True, mode_confirmed=True),
                       state=dict(received=now, command_received=now, basic=6,
                                  rpy_deg=[0.0, 0.0, 0.0], joystick=[0.0, 0.0, 0.0])))
    node._on_frame(Frame("onboard_ros", now, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), basic=6))
    node.last_operator_activity = now


def command(kind="GOTO", task_id="sim-task", command_id="sim-command", **kwargs):
    payload = dict(command=kind, task_id=task_id, command_id=command_id)
    if kind == "GOTO":
        payload.update(x=1.0, y=0.0)
    payload.update(kwargs)
    return payload


class ScriptedBridge:
    """Stand-in for lite2_live.py's local control socket handler."""

    def __init__(self, fail_velocity=False):
        self.calls = []
        self.fail_velocity = fail_velocity
        self.sequence = 0

    def __call__(self, action, **payload):
        self.sequence += 1
        entry = {"n": self.sequence, "action": action,
                 "monotonic_s": round(time.monotonic(), 3),
                 "linear_m_s": payload.get("linear_m_s"),
                 "angular_rad_s": payload.get("angular_rad_s")}
        self.calls.append(entry)
        if action == "acquire":
            return {"ok": True, "token": "a" * 48}
        if action == "velocity" and self.fail_velocity and (payload.get("linear_m_s") or 0) > 0:
            raise OSError("simulated bridge disconnected")
        if action == "stop":
            return {"ok": True, "stop_id": "sim-stop-%d" % self.sequence}
        return {"ok": True}


def make_node(control_socket=None):
    node = OnboardNode(config(), LEDGER, control_socket=control_socket)
    transport = (OnboardExecutionTransport({"limits": node.config.get("limits")},
                                           node._callbacks, control_socket)
                 if control_socket else
                 ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks))
    node.transport = transport
    transport.authorization = node._can_execute_navigation
    node.load_map(GridMap(60, 40, 0.1, (-3.0, -2.0, 0.0), data=bytes(2400), name="map"))
    refresh(node)
    return node, transport


def step(node, dt=0.045):
    """Advance the node one 25 Hz control period (the planner skips zero-dt ticks)."""
    node.tick(time.monotonic() + dt)


def run_shadow_goto():
    node, transport = make_node()
    assert node.submit_task(command(task_id="shadow-task", command_id="shadow-cmd"))["ok"]
    step(node)
    candidate = dict(transport.candidate)
    path_points = len(node.nav.snapshot().path or [])
    node.shutdown()
    return {"candidate": candidate, "path_points": path_points}


def run_bridge_scenario(name, action_after_goto, fail_velocity=False):
    node, transport = make_node(control_socket="/simulated/bridge.sock")
    bridge = ScriptedBridge(fail_velocity=fail_velocity)
    transport._request = bridge
    transport._data["execution"]["command_source"] = "onboard_local"

    assert not node.arm()[0], "arm must fail before an operator is present"
    node.set_operator(1)
    armed, arm_message = node.arm()
    assert armed, arm_message
    step(node)
    baseline = list(bridge.calls)

    task_id = "bridge-task-" + name
    command_id = "bridge-cmd-" + name
    assert node.submit_task(command(task_id=task_id, command_id=command_id))["ok"]
    step(node)
    time.sleep(0.05)
    step(node)
    after_goto = list(bridge.calls)
    candidate_after_goto = dict(transport.candidate)

    if action_after_goto == "cancel":
        assert node.submit_task(command("CANCEL", task_id=task_id,
                                        command_id="cancel-" + name))["ok"]
        step(node)
    elif action_after_goto == "stale":
        transport._state_stamp = time.monotonic() - 1.0
        transport._data["execution"]["received_monotonic_s"] = time.monotonic() - 1.0
        step(node)
    elif action_after_goto == "release":
        node.release_operator(1)
        step(node)

    after = list(bridge.calls)
    result = {
        "scenario": name,
        "arm_ok": armed,
        "baseline_calls": baseline,
        "calls_after_goto": after_goto,
        "candidate_after_goto": candidate_after_goto,
        "calls_after_trigger": after,
        "candidate_after_trigger": dict(transport.candidate),
        "last_stop_id": transport.last_stop_id,
        "owns_control": transport.owns_control(),
        "task_state": (node.ledger.task(task_id) or {}).get("state"),
        "motion_output_enabled": node.motion_output_enabled,
        "control_error": transport.control_error,
    }
    node.shutdown()
    return result


def main() -> int:
    if REPORT.exists():
        REPORT.unlink()
    if LEDGER.exists():
        LEDGER.unlink()
    results = {"af_unix_available": hasattr(__import__("socket"), "AF_UNIX"),
               "note": ("Bridge substituted at _request because AF_UNIX is unavailable "
                        "on this interpreter; no ROS, SDK or hardware was touched."),
               "scenarios": {}}

    results["scenarios"]["shadow_goto"] = run_shadow_goto()
    results["scenarios"]["cancel"] = run_bridge_scenario("cancel", "cancel")
    results["scenarios"]["stale_inputs"] = run_bridge_scenario("stale_inputs", "stale")
    results["scenarios"]["operator_release"] = run_bridge_scenario("operator_release", "release")
    results["scenarios"]["bridge_disconnect"] = run_bridge_scenario(
        "bridge_disconnect", "none", fail_velocity=True)

    REPORT.write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(results, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())