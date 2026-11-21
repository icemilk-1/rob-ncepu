"""Persistent ownership and OS-level duplicate bridge exclusion without ROS."""
import ast
import json
from pathlib import Path

import pytest

from lite2_sim.hardware.bridge_runtime import ControlOwnerStore, OnboardStopFeedback, open_bridge_sockets


@pytest.mark.parametrize("mode", ["host", "release", "estop", "remote_takeover"])
def test_explicit_owner_survives_new_process_instance(tmp_path, mode):
    path = str(tmp_path / "state" / "owner.json")
    assert ControlOwnerStore(path).load() == "host"
    ControlOwnerStore(path).save(mode)
    assert ControlOwnerStore(path).load() == mode
    assert not list((tmp_path / "state").glob(".control_owner_*"))


@pytest.mark.parametrize("content", ['{}', '{"mode":"unknown"}', 'invalid'])
def test_damaged_owner_state_never_defaults_to_host(tmp_path, content):
    path = tmp_path / "owner.json"
    path.write_text(content)
    with pytest.raises(RuntimeError):
        ControlOwnerStore(str(path)).load()


def test_stop_confirmation_requires_new_sustained_body_and_target_feedback():
    tracker = OnboardStopFeedback()
    stop_id = tracker.sent(10.0)

    def sample(stamp, body=0.0, target=0.0, command_stamp=None):
        tracker.observe(stamp, dict(received=stamp, velocity_body=[body, 0., 0.], angular=[0., 0., 0.]),
            dict(command_received=stamp if command_stamp is None else command_stamp,
                 goal_velocity=[target, 0., 0.]))

    for stamp in (10.1, 10.2, 10.3):
        sample(stamp, command_stamp=9.9)
    assert tracker.snapshot()["vendor_zero_confirmed_monotonic_s"] is None
    sample(10.4)
    sample(10.51)
    sample(10.7, body=0.06)
    sample(10.8, target=0.02)
    sample(10.9)
    sample(11.02)
    assert tracker.snapshot()["vendor_zero_confirmed_monotonic_s"] is None
    sample(11.13)
    assert tracker.snapshot()["vendor_zero_confirmed_monotonic_s"] == 11.13
    assert tracker.sent(12.) != stop_id
    assert tracker.snapshot()["vendor_zero_confirmed_monotonic_s"] is None


def test_second_bridge_cannot_claim_receive_or_sender_port():
    receiver, sender = open_bridge_sockets(0, 0)
    try:
        with pytest.raises(OSError):
            open_bridge_sockets(receiver.getsockname()[1], 0)
        with pytest.raises(OSError):
            open_bridge_sockets(0, sender.getsockname()[1])
    finally:
        receiver.close()
        sender.close()


def test_bridge_claims_udp_before_registering_fixed_ros_name():
    path = Path(__file__).resolve().parents[2] / "lite2_sim/hardware/lite2_live.py"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    bridge = next(item for item in tree.body if isinstance(item, ast.FunctionDef)
                  and item.name == "bridge")
    calls = sorted((node.lineno, ast.unparse(node.func)) for node in ast.walk(bridge)
                   if isinstance(node, ast.Call))
    assert next(line for line, name in calls if name == "open_bridge_sockets") < next(
        line for line, name in calls if name == "rospy.init_node")


def test_bridge_starts_standby_heartbeat_before_ros_init():
    """Firmware keepalive must not wait on ROS master/network readiness."""
    path = Path(__file__).resolve().parents[2] / "lite2_sim/hardware/lite2_live.py"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    bridge = next(item for item in tree.body if isinstance(item, ast.FunctionDef)
                  and item.name == "bridge")
    init_line = next(node.lineno for node in ast.walk(bridge)
                     if isinstance(node, ast.Call)
                     and ast.unparse(node.func) == "rospy.init_node")
    daemon_line = next(node.lineno for node in ast.walk(bridge)
                       if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
                       and isinstance(node.value.func, ast.Name)
                       and node.value.func.id == "daemon_standby")
    heartbeat_start = next(
        node.lineno for node in ast.walk(bridge)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
        and node.func.attr == "start"
        and isinstance(node.func.value, ast.Name)
        and node.func.value.id == "heartbeat_thread")
    assert daemon_line < init_line
    assert heartbeat_start < init_line
    source = path.read_text(encoding="utf-8")
    assert "ros_ready" in source and "bridge_stop" in source
