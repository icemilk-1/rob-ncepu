"""Explicit reset compatibility with the original bridge's claim service."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).resolve().parents[1] / "app/transports/ssh_ros_stream.py"


def worker(services=("/airace/claim",), basic=1, owner="estop"):
    calls, replies = [], []
    clock = [100.0]
    registry = [1, "ok", [[], [], [[name, ["/bridge"]] for name in services]]]

    def invoke(service, kind):
        def call():
            calls.append(service)
            return SimpleNamespace(success=True, message="standby only")
        return call

    scope = {
        "rospy": SimpleNamespace(
            get_master=lambda: SimpleNamespace(getSystemState=lambda: registry),
            wait_for_service=lambda *args, **kwargs: None,
            ServiceProxy=invoke),
        "Trigger": object, "SERVICE_WAIT_S": 2,
        "monotonic": lambda: clock[0],
        "math": math,
        "time": SimpleNamespace(sleep=lambda *_args, **_kwargs: None),
        "latest_vendor_state": [{"basic": basic, "received": 99.9}],
        "latest_execution": [{"received_monotonic": 99.9,
                              "control_session": {"paused_reason": owner}}],
        "emit": lambda kind, data: replies.append(data),
    }
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    functions = [item for item in tree.body if isinstance(item, ast.FunctionDef)
                 and item.name in ("_finite", "_service_worker")]
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), "exec"), scope)
    return scope, calls, replies, registry, clock


@pytest.mark.parametrize("basic", [1, 6])
@pytest.mark.parametrize("owner", ["", "estop"])
def test_explicit_reset_uses_legacy_claim_only_in_normal_fresh_state(basic, owner):
    scope, calls, replies, _, _ = worker(basic=basic, owner=owner)
    scope["_service_worker"]("reset_estop")
    assert calls == ["/airace/claim"]
    assert replies == [{"action": "reset_estop", "success": True, "message": "standby only"}]


@pytest.mark.parametrize("basic", [None, 0, 4, 5, 7, 8, 9, 11, 17])
def test_legacy_claim_refuses_protection_or_transitional_posture(basic):
    scope, calls, replies, _, _ = worker(basic=basic)
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]


@pytest.mark.parametrize("owner", [None, "release", "remote_takeover"])
def test_legacy_claim_preserves_another_control_owner(owner):
    scope, calls, replies, _, _ = worker(owner=owner)
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]


@pytest.mark.parametrize("stamp", [None, True, "99.9", float("nan"), float("inf"), 99.0, 100.1])
@pytest.mark.parametrize("source", ["state", "execution"])
def test_missing_invalid_stale_or_future_source_time_refuses_claim(stamp, source):
    scope, calls, replies, _, _ = worker()
    if source == "state":
        scope["latest_vendor_state"][0]["received"] = stamp
    else:
        scope["latest_execution"][0]["received_monotonic"] = stamp
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]


@pytest.mark.parametrize("code", [0, -1])
def test_master_failure_does_not_imply_service_absence(code):
    scope, calls, replies, registry, _ = worker()
    registry[0] = code
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]


def test_registered_reset_service_failure_never_falls_back_to_claim():
    scope, calls, replies, _, _ = worker(services=("/airace/claim", "/airace/reset_estop"))

    def fail_wait(*args, **kwargs):
        raise RuntimeError("registered reset unavailable")

    scope["rospy"].wait_for_service = fail_wait
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]


def test_registered_reset_has_priority_over_legacy_claim():
    scope, calls, replies, _, _ = worker(services=("/airace/claim", "/airace/reset_estop"), basic=9)
    scope["_service_worker"]("reset_estop")
    assert calls == ["/airace/reset_estop"]
    assert replies[-1]["success"]


def test_freshness_and_owner_are_checked_after_service_wait():
    scope, calls, replies, _, clock = worker()

    def delay(*args, **kwargs):
        clock[0] += 1

    scope["rospy"].wait_for_service = delay
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]


def test_missing_both_recovery_services_refuses_reset():
    scope, calls, replies, _, _ = worker(services=())
    scope["_service_worker"]("reset_estop")
    assert not calls
    assert not replies[-1]["success"]
