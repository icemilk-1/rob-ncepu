from pathlib import Path
import csv
import json
import os

import pytest

from navigation_benchmark.acceptance.replay_real_data import replay, session_suggestion


def test_recorded_map_path_goal_restore_controller_input(tmp_path):
    from host_ui.app.mapstore import save_map_payload
    from host_ui.app.types import GridMap
    from navigation_core.pure_pursuit import PurePursuitController
    grid = GridMap(80, 80, .05, (-2, -2, 0), data=bytes(6400))
    save_map_payload(grid, tmp_path / "map.json")
    row = dict(ts=10, pose=[0, 0, 90], pose_frame_id="map", nav_goal=[0, 1],
               nav_path=[[0, 0], [0, 1]], nav_path_frame_id="map",
               map_reference={"path": "map.json", "sha256": "recorded-map"})
    result, capability = session_suggestion(row, tmp_path, PurePursuitController({}), {})
    assert result.status == "suggested"
    assert result.command.linear_x_m_s > 0
    assert abs(result.command.angular_z_rad_s) < 1e-8
    assert result.debug["map_version"] == "recorded-map"
    assert "host safety is historical" in capability


ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def recorded_telemetry():
    default = ROOT / "host_ui/sessions/session_20261115_213206_312298/telemetry.jsonl"
    configured = os.getenv("AIRACE_REPLAY_TELEMETRY")
    path = Path(configured) if configured else default
    if not path.is_file():
        if configured:
            pytest.fail(f"AIRACE_REPLAY_TELEMETRY does not exist: {path}")
        pytest.skip("historical robot telemetry is stored outside the checkout")
    return path


def test_saved_lite2_datasets_replay_offline(tmp_path, recorded_telemetry):
    result = replay(
        ROOT / "docs/acceptance/stationary_localization_20261115.json",
        ROOT / "docs/acceptance/map_start_diagnosis_20261115.json",
        recorded_telemetry,
        tmp_path,
    )

    stationary = result["stationary_localization"]
    assert stationary["sample_count"] == 157
    assert abs(stationary["duration_s"] - 31.810) < 0.002
    assert abs(stationary["x_range_m"] - 0.12984) < 0.0001
    diagnosis = result["saved_map_diagnosis"]
    assert abs(diagnosis["nearest_occupied_distance_m"] - 0.04737) < 0.0001
    assert not diagnosis["plan_ok"]
    assert result["session"]["rows"] > 0
    assert not result["session"]["goal_and_path_available"]
    assert result["reconstructed_control"]["valid_suggestions"] + result["reconstructed_control"]["rejected_plans"] == 157
    assert result["reconstructed_control"]["rejected_plans"] > 0
    assert (tmp_path / "commands.csv").is_file()
    assert (tmp_path / "summary.json").is_file()
    assert (tmp_path / "report.md").is_file()


def test_replay_network_isolation_and_determinism(tmp_path, monkeypatch):
    import socket
    import builtins
    original_import = builtins.__import__
    calls = {"network": 0, "transport_or_sdk": 0}

    def deny_network(*args, **kwargs):
        calls["network"] += 1
        raise AssertionError("offline replay attempted network access")

    def guarded_import(name, *args, **kwargs):
        if name.startswith(("host_ui.app.transports", "paramiko", "rospy", "deeprobotics")):
            calls["transport_or_sdk"] += 1
            raise AssertionError("offline replay imported control transport")
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(socket, "socket", deny_network)
    monkeypatch.setattr(socket, "create_connection", deny_network)
    monkeypatch.setattr(builtins, "__import__", guarded_import)
    telemetry = tmp_path / "telemetry.jsonl"
    telemetry.write_text('{"ts": 10, "pose": [0, 0, 0]}\n', encoding="utf-8")
    recorded = ROOT / "docs/acceptance/stationary_localization_20261115.json"
    document = json.loads(recorded.read_text(encoding="utf-8"))
    stationary = tmp_path / "stationary.json"
    stationary.write_text(json.dumps({"samples": document["samples"][:3]}), encoding="utf-8")
    datasets = [stationary, ROOT / "docs/acceptance/map_start_diagnosis_20261115.json", telemetry]
    outputs = [tmp_path / "first", tmp_path / "second"]
    for output in outputs:
        replay(*datasets, output)
    def decisions(output):
        with (output / "commands.csv").open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        for row in rows:
            row.pop("compute_time_ms")
        return rows
    assert decisions(outputs[0]) == decisions(outputs[1])
    assert calls == {"network": 0, "transport_or_sdk": 0}
