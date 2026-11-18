"""Offline inventory and bounded read-only ROS checks; never start ROS or a robot."""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest


SOURCE = Path(__file__).resolve().parents[2] / "lite2_sim/hardware/inspect_vendor_slam.py"
SPEC = importlib.util.spec_from_file_location("vendor_slam_inspection", SOURCE)
inspection = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(inspection)


def write(root, relative, data=b"fixture"):
    target = root / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data)
    return target


def test_inventory_reports_complete_maps_and_does_not_emit_file_contents(tmp_path):
    paths = (
        "mapping_nav_sh/mapping_rslidar.sh",
        "jueying_mapping_localization_ws/src/hdl_localization/launch/local_rslidar_imu.launch",
        "jueying_mapping_localization_ws/src/navigation/nav/config/teb_local_planner_params.yaml",
        "jueying_mapping_localization_ws/src/navigation/nav/config/global_planner_params.yaml",
        "map/jueying.pcd", "map/jueying.pgm", "map/jueying.yaml",
    )
    payload = b"credential-like-private-script-content-not-to-be-printed"
    for path in paths:
        write(tmp_path, path, payload)
    before = {str(p): p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}
    report = inspection.inspect(str(tmp_path))
    assert not report["missing_file_entries"]
    assert not report["missing_file_paths"]
    assert report["maps"]["complete_sets"] == 1
    assert report["files"]["mapping_script"]["sha256"] == hashlib.sha256(payload).hexdigest()
    assert report["files"]["mapping_script"]["size_bytes"] == len(payload)
    assert payload.decode() not in json.dumps(report)
    assert not report["ros"]["requested"] and not report["ros"]["checks"]
    assert report["real_robot_validated"] is False
    assert before == {str(p): p.read_bytes() for p in tmp_path.rglob("*") if p.is_file()}


def test_partial_and_empty_map_sets_are_not_ready(tmp_path):
    write(tmp_path, "map/a.pcd", b"")
    write(tmp_path, "map/a.pgm")
    write(tmp_path, "map/b.yaml")
    report = inspection.inspect(str(tmp_path))
    assert report["maps"]["complete_sets"] == 0
    first, second = report["maps"]["sets"]
    assert first["missing_extensions"] == [".yaml"]
    assert first["invalid_extensions"] == [".pcd"]
    assert second["missing_extensions"] == [".pcd", ".pgm"]
    assert set(report["missing_file_entries"]) == set(report["files"])
    assert report["package_presence_inferred_from_files"] is False


def test_missing_root_is_reported_without_creating_it(tmp_path):
    root = tmp_path / "does-not-exist"
    report = inspection.inspect(str(root))
    assert not root.exists()
    assert report["root_exists"] is False
    assert not report["maps"]["sets"]


def test_symlink_outside_inventory_root_is_not_read(tmp_path):
    outside = write(tmp_path, "outside", b"do not inspect")
    root = tmp_path / "copy"
    target = root / "mapping_nav_sh/mapping_rslidar.sh"
    target.parent.mkdir(parents=True)
    try:
        target.symlink_to(outside)
    except OSError:
        pytest.skip("Symlinks unavailable on this host")
    row = inspection.inspect(str(root))["files"]["mapping_script"]
    assert row["status"] == "outside_root" and row["sha256"] is None


def test_ros_is_opt_in_and_uses_only_fixed_read_commands(tmp_path):
    calls = []

    def runner(arguments, timeout_s):
        calls.append((tuple(arguments), timeout_s))
        return {"status": "executable_unavailable"}

    inspection.inspect(str(tmp_path), runner=runner)
    assert not calls
    report = inspection.inspect(str(tmp_path), ros=True, timeout_s=0.4, runner=runner)
    assert calls == [(arguments, 0.4) for _, arguments in inspection.ROS_COMMANDS]
    assert len(report["ros"]["checks"]) == len(calls)
    assert all(args[:2] in (("rosnode", "list"), ("rostopic", "list"), ("rospack", "find"))
               for args, _ in calls)


def test_arbitrary_ros_command_is_refused_before_subprocess(monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("Nonallowlisted command reached subprocess")

    monkeypatch.setattr(inspection.subprocess, "Popen", forbidden)
    with pytest.raises(ValueError, match="allowlist"):
        inspection.run_read_command(("rostopic", "pub", "/cmd_vel"), 0.1)


def test_missing_documented_path_does_not_mean_package_is_missing(tmp_path):
    report = inspection.inspect(str(tmp_path), ros=True, runner=lambda args, timeout: {
        "status": "ok", "values": ["/different/installed/package/path"]})
    assert "teb_config" in report["missing_file_entries"]
    assert report["ros"]["checks"]["package:teb_local_planner"]["status"] == "ok"
    assert report["package_presence_inferred_from_files"] is False


def test_missing_ros_executable_is_explicit(monkeypatch):
    def missing(*args, **kwargs):
        raise OSError("not installed")

    monkeypatch.setattr(inspection.subprocess, "Popen", missing)
    assert inspection.run_read_command(("rosnode", "list"), 0.1)["status"] == "executable_unavailable"


def test_ros_command_timeout_is_bounded(monkeypatch):
    real_popen = subprocess.Popen
    processes = []

    def slow(*args, **kwargs):
        process = real_popen([sys.executable, "-c", "import time; time.sleep(30)"], **kwargs)
        processes.append(process)
        return process

    monkeypatch.setattr(inspection.subprocess, "Popen", slow)
    row = inspection.run_read_command(("rosnode", "list"), 0.05)
    assert row["status"] == "timeout"
    assert processes[0].poll() is not None


def test_cli_outputs_json_without_ros(tmp_path):
    result = subprocess.run([sys.executable, str(SOURCE), "--root", str(tmp_path)],
                            capture_output=True, check=True, text=True)
    report = json.loads(result.stdout)
    assert report["read_only"] is True
    assert report["ros"]["requested"] is False


@pytest.mark.parametrize("timeout", ["nan", "inf", "0", "-1", "31"])
def test_cli_rejects_unbounded_timeouts(timeout, capsys):
    with pytest.raises(SystemExit) as error:
        inspection.main(["--timeout-s", timeout])
    assert error.value.code == 2
