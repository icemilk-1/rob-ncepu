"""Per-command acceleration limits: UI → transport → bridge wire contract."""
import time
from types import SimpleNamespace

import pytest

from lite2_sim.onboard.transport import OnboardExecutionTransport


def make_transport():
    transport = OnboardExecutionTransport(
        {"limits": {}}, SimpleNamespace(on_frame=lambda *a: None,
                                        on_event=lambda *a: None),
        "/tmp/airace-motion-limits-test.sock")
    sent = []

    def record(action, **kwargs):
        sent.append((action, dict(kwargs)))
        return {"ok": True}

    transport._request = record
    transport._token = "a" * 48
    return transport, sent


def test_set_motion_limits_clamps_and_ignores_invalid_values():
    transport, _ = make_transport()
    try:
        limits = transport.set_motion_limits({"max_accel_m_s2": 0.5,
                                              "max_yaw_accel_rad_s2": 0.3})
        assert limits["max_accel_m_s2"] == pytest.approx(0.5)
        assert limits["max_yaw_accel_rad_s2"] == pytest.approx(0.3)
        limits = transport.set_motion_limits({"max_accel_m_s2": 9.0,
                                              "max_yaw_accel_rad_s2": 9.0})
        assert limits["max_accel_m_s2"] == pytest.approx(3.0)
        assert limits["max_yaw_accel_rad_s2"] == pytest.approx(3.0)
        transport.set_motion_limits({"max_accel_m_s2": 0.4,
                                     "max_yaw_accel_rad_s2": 0.2})
        limits = transport.set_motion_limits({"max_accel_m_s2": float("nan"),
                                              "max_yaw_accel_rad_s2": -1.0})
        assert limits["max_accel_m_s2"] == pytest.approx(0.4)
        assert limits["max_yaw_accel_rad_s2"] == pytest.approx(0.2)
    finally:
        transport._keepalive_stop.set()


def test_default_motion_limits_are_the_bridge_hard_constants():
    transport, _ = make_transport()
    try:
        assert transport._motion_limits == {"max_accel_m_s2": 3.0,
                                            "max_yaw_accel_rad_s2": 3.0}
    finally:
        transport._keepalive_stop.set()


def test_every_velocity_frame_carries_the_configured_acceleration():
    transport, sent = make_transport()
    try:
        transport.set_motion_limits({"max_accel_m_s2": 0.5,
                                     "max_yaw_accel_rad_s2": 0.25})
        transport._send_control_velocity(0.1, 0.0, time.monotonic())
        action, payload = sent[-1]
        assert action == "velocity"
        assert payload["max_accel_m_s2"] == pytest.approx(0.5)
        assert payload["max_yaw_accel_rad_s2"] == pytest.approx(0.25)
        assert payload["keepalive_frame"] is False
        # Keepalive frames carry the same limits and are explicitly marked so
        # the bridge can keep its acceleration state instead of resetting it.
        transport._send_control_velocity(0.0, 0.0, time.monotonic(), keepalive=True)
        _, keepalive_payload = sent[-1]
        assert keepalive_payload["max_accel_m_s2"] == pytest.approx(0.5)
        assert keepalive_payload["max_yaw_accel_rad_s2"] == pytest.approx(0.25)
        assert keepalive_payload["keepalive_frame"] is True
    finally:
        transport._keepalive_stop.set()