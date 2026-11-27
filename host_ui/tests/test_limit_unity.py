"""Hard speed/acceleration limits must be identical across every layer.

2026-11-22 operator decision: linear/angular/acceleration hard range is 0–3.
These values live in independent places (host config, bridge guard, TEB
adapter params).  If one side drifts, the现场-correct limit silently becomes
the smaller of the two.  This test makes any single-sided change fail.
"""

import json
from pathlib import Path

import pytest

from host_ui.app.config import DEFAULTS
from lite2_sim.hardware import execution_guard

ROOT = Path(__file__).resolve().parents[2]


def _limits():
    return DEFAULTS["limits"]


def test_bridge_guard_matches_config_limits():
    limits = _limits()
    assert execution_guard.MAX_FORWARD_M_S == pytest.approx(limits["max_forward_m_s"])
    assert execution_guard.MAX_REVERSE_M_S == pytest.approx(limits["max_reverse_m_s"])
    assert execution_guard.MAX_YAW_RAD_S == pytest.approx(limits["max_yaw_rad_s"])
    assert execution_guard.ONBOARD_MAX_FORWARD_M_S == pytest.approx(
        limits["max_forward_m_s"])
    assert execution_guard.ONBOARD_MAX_REVERSE_M_S == pytest.approx(
        limits["max_reverse_m_s"])
    assert execution_guard.ONBOARD_MAX_YAW_RAD_S == pytest.approx(
        limits["max_yaw_rad_s"])
    # The bridge's acceleration limiting used inline defaults before v3; these
    # constants are now the single source and must track the host limits.
    assert execution_guard.MAX_FORWARD_ACCEL_M_S2 == pytest.approx(
        limits["max_accel_m_s2"])
    assert execution_guard.MAX_YAW_ACCEL_RAD_S2 == pytest.approx(
        limits["max_yaw_accel_rad_s2"])


@pytest.mark.parametrize("name", ["config.json", "config.example.json"])
def test_checked_in_host_limits_match_defaults(name):
    limits = _limits()
    data = json.loads((ROOT / "host_ui" / name).read_text(encoding="utf-8"))
    for key in ("max_forward_m_s", "max_reverse_m_s", "max_yaw_rad_s",
                "max_accel_m_s2", "max_yaw_accel_rad_s2"):
        # DEFAULTS/guard hold the 3.0 hard cap; a checked-in field config may
        # deliberately run below it (e.g. 0.6 m/s² after the speed oscillation
        # trial).  The hard cap is still enforced by normalize() and the bridge.
        assert data["limits"][key] <= limits[key] + 1e-9, f"{name}:{key}"
        assert data["limits"][key] > 0.0, f"{name}:{key}"


def test_config_clamp_upper_bounds_match_bridge_hard_caps():
    """Locking DEFAULTS alone is not enough: an over-limit value must clamp to
    the same number the bridge enforces, or a field setting silently diverges."""
    from host_ui.app.config import Config

    over = {key: 9.0 for key in ("max_forward_m_s", "max_reverse_m_s", "max_yaw_rad_s",
                                 "max_accel_m_s2", "max_yaw_accel_rad_s2")}
    limits = Config({"limits": over}).get("limits")
    assert limits["max_forward_m_s"] == pytest.approx(execution_guard.MAX_FORWARD_M_S)
    assert limits["max_reverse_m_s"] == pytest.approx(execution_guard.MAX_REVERSE_M_S)
    assert limits["max_yaw_rad_s"] == pytest.approx(execution_guard.MAX_YAW_RAD_S)
    assert limits["max_accel_m_s2"] == pytest.approx(
        execution_guard.MAX_FORWARD_ACCEL_M_S2)
    assert limits["max_yaw_accel_rad_s2"] == pytest.approx(
        execution_guard.MAX_YAW_ACCEL_RAD_S2)


def test_refresh_motion_config_forwards_limits_to_transport():
    """The bridge must see the same acceleration value the UI set."""
    from host_ui.app.config import Config
    from host_ui.app.node import HostNode

    class _Safety:
        def update_config(self, *args):
            self.args = args

    class _Nav:
        def update_config(self, *args):
            self.args = args

    class _Transport:
        def __init__(self):
            self.limits = None

        def set_motion_limits(self, limits):
            self.limits = dict(limits)

    host = HostNode.__new__(HostNode)
    host.config = Config({"limits": {"max_accel_m_s2": 0.6,
                                     "max_yaw_accel_rad_s2": 1.0}})
    host.safety = _Safety()
    host.nav = _Nav()
    host.transport = _Transport()
    HostNode._refresh_motion_config(host)
    assert host.transport.limits["max_accel_m_s2"] == pytest.approx(0.6)
    assert host.transport.limits["max_yaw_accel_rad_s2"] == pytest.approx(1.0)