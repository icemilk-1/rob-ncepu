"""Safety gates for the firmware-protection recovery integrated into reset."""
import ast
from pathlib import Path

from test_bridge_session import bridge_session


def test_bridge_source_stays_python36_compatible():
    source = (Path(__file__).resolve().parents[2]
              / "lite2_sim/hardware/lite2_live.py").read_text(encoding="utf-8")
    ast.parse(source, feature_version=(3, 6))
    # subprocess.run(capture_output=...) and text=... are Python 3.7+.
    assert "capture_output=" not in source


def _ready(world, basic=9):
    now = world.clock.now
    world.state.update(basic=basic, received=now, rpy_deg=[0.0, 0.0, 0.0])
    world.control.update(armed=False, mode_confirmed=False)
    return now


def test_recovery_allowed_only_for_latched_disarmed_stationary_robot():
    world = bridge_session()
    gate = world.scope["recovery_gate"]
    now = _ready(world)
    assert gate(now) == (True, "")


def test_recovery_refused_while_armed():
    world = bridge_session()
    gate = world.scope["recovery_gate"]
    now = _ready(world)
    world.control["armed"] = True
    assert gate(now) == (False, "armed")


def test_recovery_refused_when_not_in_protection():
    world = bridge_session()
    gate = world.scope["recovery_gate"]
    now = _ready(world, basic=6)
    assert gate(now) == (False, "not_in_protection")


def test_recovery_refused_on_stale_state():
    world = bridge_session()
    gate = world.scope["recovery_gate"]
    now = _ready(world)
    world.state["received"] = now - 5.0
    assert gate(now) == (False, "stale_state")


def test_recovery_refused_when_tilted():
    world = bridge_session()
    gate = world.scope["recovery_gate"]
    now = _ready(world)
    world.state["rpy_deg"] = [25.0, 0.0, 0.0]
    assert gate(now) == (False, "tilt_unsafe")


def test_recovery_refused_when_already_running():
    world = bridge_session()
    gate = world.scope["recovery_gate"]
    now = _ready(world)
    world.scope["motion_recovery"]["state"] = "running"
    assert gate(now) == (False, "already_running")


def test_recovery_disabled_by_configuration():
    world = bridge_session()
    world.scope["MOTION_RECOVERY_ENABLED"] = False
    gate = world.scope["recovery_gate"]
    now = _ready(world)
    assert gate(now) == (False, "recovery_disabled")