"""Offline acceptance smoke for the Lite2 first-motion candidate package.

This intentionally uses no ROS, network, robot SDK, or UDP socket.  It checks
the contract that can be proven on a Windows/WSL workstation before field use.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys


def main(root: Path) -> int:
    root = root.resolve()
    host = root / "host_ui"
    hardware = root / "lite2_sim" / "hardware"
    config = json.loads((host / "config.json").read_text(encoding="utf-8"))
    limits = config["limits"]
    expected = {"max_forward_m_s": 1.0, "max_reverse_m_s": 0.5,
                "max_yaw_rad_s": 0.5}
    assert all(float(limits[key]) == value for key, value in expected.items()), limits
    service = (hardware / "airace-vendor-bridge.service").read_text(encoding="utf-8")
    assert "AIRACE_DEBUG_PROFILE=first_motion" in service

    sys.path.insert(0, str(root))
    from lite2_sim.hardware.bridge_runtime import OnboardStopFeedback
    tracker = OnboardStopFeedback()
    assert tracker.snapshot()["status"] == "not_requested"
    tracker.sent(10.0)
    assert tracker.snapshot(10.2)["status"] == "zero_sent"
    assert tracker.snapshot(10.6)["status"] == "feedback_insufficient"
    tracker.sent(20.0)
    state = {"received": 20.1, "velocity_body": [0.0, 0.0, 0.0],
             "angular": [0.0, 0.0, 0.0]}
    feedback = {"command_received": 20.1, "goal_velocity": [0.0, 0.0, 0.0]}
    for stamp in (20.1, 20.2, 20.35):
        state["received"] = stamp
        feedback["command_received"] = stamp
        tracker.observe(stamp, state, feedback)
    assert tracker.snapshot(20.4)["status"] == "vendor_zero_confirmed"

    manifest = root / "MANIFEST.sha256"
    if manifest.exists():
        for line in manifest.read_text(encoding="utf-8").splitlines():
            digest, relative = line.split("  ", 1)
            actual = hashlib.sha256((root / relative).read_bytes()).hexdigest()
            assert actual == digest, relative
    print(json.dumps({"ok": True, "profile": expected,
                      "stop_states": ["zero_sent", "vendor_zero_confirmed",
                                       "feedback_insufficient"]}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]))
