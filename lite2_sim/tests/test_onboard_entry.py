import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from host_ui.app.config import Config
from lite2_sim.onboard.__main__ import load_onboard_config, resolve_mode, resolve_runtime_lock_path


@pytest.mark.parametrize("mode, socket_path, expected", [
    (None, None, "shadow"),
    (None, "/run/airace/control.sock", "execute"),
    ("shadow", None, "shadow"),
    ("execute", "/run/airace/control.sock", "execute"),
])
def test_mode_resolution_keeps_legacy_socket_inference(mode, socket_path, expected):
    assert resolve_mode(mode, socket_path, Config()) == expected


@pytest.mark.parametrize("mode, socket_path", [
    ("execute", None),
    ("shadow", "/run/airace/control.sock"),
])
def test_mode_resolution_rejects_inconsistent_control_socket(mode, socket_path):
    with pytest.raises(ValueError):
        resolve_mode(mode, socket_path, Config())


def test_mode_resolution_rejects_config_conflicts():
    with pytest.raises(ValueError, match="onboard.shadow"):
        resolve_mode("execute", "/run/airace/control.sock",
                     Config({"onboard": {"shadow": True}}))
    with pytest.raises(ValueError, match="motion_output_enabled"):
        resolve_mode("shadow", None,
                     Config({"onboard": {"motion_output_enabled": True}}))


def test_runtime_lock_path_override_and_default(monkeypatch):
    monkeypatch.setenv("LITE2_RUNTIME_LOCK", "~/custom-runtime.lock")
    assert resolve_runtime_lock_path() == Path.home() / "custom-runtime.lock"
    monkeypatch.delenv("LITE2_RUNTIME_LOCK")
    monkeypatch.setenv("XDG_STATE_HOME", "~/state-root")
    assert resolve_runtime_lock_path() == Path.home() / "state-root" / "airace" / "onboard-runtime.lock"


def test_launch_rate_is_fixed_at_25():
    launch = Path("lite2_sim/launch/onboard_navigation.launch").read_text(encoding="utf-8")
    assert '<arg name="rate" default="25.0" />' in launch


def test_shared_perception_file_is_not_masked_by_config_defaults(tmp_path, monkeypatch):
    perception = tmp_path / "perception.json"
    perception.write_text('{"depth_topic": "/custom/aligned_depth"}', encoding="utf-8")
    monkeypatch.setenv("AIRACE_PERCEPTION_CONFIG", str(perception))
    config_path = tmp_path / "config.json"
    config_path.write_text('{"link": {"kind": "onboard"}}', encoding="utf-8")
    config = load_onboard_config(config_path)
    assert config.get("perception.depth_topic") == "/custom/aligned_depth"


def test_shipped_navigation_uses_rectified_depth_and_rescue_uses_color_registration(monkeypatch):
    from lite2_sim.hardware import perception_config

    root = Path(__file__).resolve().parents[2]
    raw = "/camera/depth/image_rect_raw"
    monkeypatch.delenv("AIRACE_ONBOARD_DEPTH_TOPIC", raising=False)
    assert perception_config.normalize({})["depth_topic"] == raw
    assert Config().get("perception.depth_topic") == raw
    assert perception_config.load(str(root / "lite2_sim/config/perception.json"))["depth_topic"] == raw
    for name in ("config.json", "config.example.json"):
        path = root / "host_ui" / name
        assert json.loads(path.read_text(encoding="utf8"))["perception"]["depth_topic"] == raw
        assert load_onboard_config(path).get("perception.depth_topic") == raw

    launch = ET.parse(root / "lite2_sim/launch/rescue_vision.launch")
    assert launch.find("arg[@name='depth_topic']").get("default") == "/camera/aligned_depth_to_color/image_raw"
