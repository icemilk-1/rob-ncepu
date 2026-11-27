"""Unit tests for the pure twist_mux-style bridge VelocityMux arbiter."""
from __future__ import annotations

import math
import pytest

from lite2_sim.hardware.velocity_mux import VelocityMux


def test_idle_when_no_commands_submitted():
    mux = VelocityMux()
    decision = mux.select(10.0)
    assert decision.linear == 0.0
    assert decision.angular == 0.0
    assert decision.source == "idle"
    assert decision.reason == "no_fresh_command"
    assert decision.active_locks == ()


def test_higher_priority_teleop_preempts_onboard_nav_and_falls_back_on_timeout():
    mux = VelocityMux()
    mux.submit("onboard_nav", 0.30, 0.10, now=10.0)
    mux.submit("teleop", 0.50, -0.20, now=10.05)

    d1 = mux.select(10.10)
    assert (d1.source, d1.linear, d1.angular) == ("teleop", 0.50, -0.20)

    # Teleop expires at 10.35 (timeout 0.30s); fresh nav at 10.25 takes over.
    mux.submit("onboard_nav", 0.25, 0.05, now=10.25)
    d2 = mux.select(10.40)
    assert (d2.source, d2.linear, d2.angular) == ("onboard_nav", 0.25, 0.05)

    # Nav expires after 0.25s -> fail-closed zero.
    d3 = mux.select(10.60)
    assert (d3.source, d3.linear, d3.angular) == ("idle", 0.0, 0.0)


def test_safety_locks_override_velocity_channels_in_priority_order():
    mux = VelocityMux()
    mux.submit("teleop", 0.40, 0.0, now=20.0)
    mux.set_lock("obstacle_stop", True, now=20.0, reason="front_obstacle_0.35m")

    d1 = mux.select(20.05)
    assert (d1.linear, d1.angular, d1.source) == (0.0, 0.0, "locked")
    assert d1.reason == "blocked_by:front_obstacle_0.35m"
    assert d1.active_locks == ("obstacle_stop",)

    # Higher-priority estop takes precedence in active_locks ordering.
    mux.set_lock("estop", True, now=20.06, reason="hardware_estop")
    d2 = mux.select(20.07)
    assert d2.reason == "blocked_by:hardware_estop"
    assert d2.active_locks == ("estop", "obstacle_stop")

    # Clearing both restores teleop while still fresh.
    mux.set_lock("estop", False, now=20.08)
    mux.set_lock("obstacle_stop", False, now=20.08)
    d3 = mux.select(20.10)
    assert (d3.source, d3.linear, d3.angular) == ("teleop", 0.40, 0.0)


def test_timed_lock_auto_expires_and_rejects_future_timestamps():
    mux = VelocityMux()
    mux.submit("onboard_nav", 0.20, 0.0, now=5.0)
    mux.set_lock("obstacle_stop", True, now=5.0, timeout_s=0.20, reason="transient_hit")

    assert mux.select(5.10).source == "locked"
    mux.submit("onboard_nav", 0.20, 0.0, now=5.25)
    assert mux.select(5.30).source == "onboard_nav"

    # Future command timestamp (clock jump) is treated as stale -> fail-closed.
    mux.submit("teleop", 0.50, 0.0, now=100.0)
    assert mux.select(5.35).source == "onboard_nav"


def test_rejects_unknown_channel_lock_and_non_finite_values():
    mux = VelocityMux()
    with pytest.raises(ValueError):
        mux.submit("unknown", 0.1, 0.0, now=1.0)
    with pytest.raises(ValueError):
        mux.submit("teleop", math.nan, 0.0, now=1.0)
    with pytest.raises(ValueError):
        mux.set_lock("unknown_lock", True, now=1.0)
    with pytest.raises(ValueError):
        mux.set_lock("estop", True, now=1.0, timeout_s=0.0)
