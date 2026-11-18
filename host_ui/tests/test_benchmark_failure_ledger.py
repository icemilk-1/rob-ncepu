"""Failed processes must remain distinguishable when results are refreshed."""
import json

from navigation_benchmark.benchmark_mujoco import refresh_results, termination_reason, run_provenance


def test_provenance_uses_recorded_source_and_reports_missing_snapshots(tmp_path):
    core = tmp_path / "source_snapshot/controllers/sensor_capture/navigation_core"
    core.mkdir(parents=True)
    (core / "session.py").write_text("recorded source", encoding="utf-8")
    (tmp_path / "config_snapshot.json").write_text("{}", encoding="utf-8")
    config = {"navigation": {"stop_delay_s": .05}}
    first = run_provenance(tmp_path, config)
    assert first["source_sha256"]["session.py"]
    assert first["source_sha256"]["controller_adapter.py"] is None
    assert first["execution_parameters"]["stop_delay_s"] == .05
    (core / "session.py").write_text("other recorded source", encoding="utf-8")
    assert run_provenance(tmp_path, config)["source_sha256"]["session.py"] != first["source_sha256"]["session.py"]


def test_normal_simulation_failure_is_not_an_algorithm_exception():
    for state in ("start_blocked", "timeout", "collision", "localization_lost"):
        assert termination_reason({"passed": False, "result": state}, 1) == state
    assert termination_reason({"passed": False, "result": "runtime_error"}, 1) == "algorithm_exception"


def test_report_flags_mixed_recorded_controller_sources(tmp_path):
    rows = []
    for seed in (42, 43):
        run = tmp_path / str(seed)
        core = run / "source_snapshot/controllers/sensor_capture/navigation_core"
        core.mkdir(parents=True)
        (core / "session.py").write_text(str(seed), encoding="utf-8")
        rows.append(dict(controller="ppo", seed=seed, fault="none", exit_code=1,
                         run_directory=str(run), passed=None, wall_time_s=1, failure="error"))
    (tmp_path / "runs.json").write_text(json.dumps(rows), encoding="utf-8")
    summary = refresh_results(tmp_path)
    assert len(summary["source_variants"]["session.py"]) == 2
    assert "session.py: 2 versions" in (tmp_path / "report.md").read_text(encoding="utf-8")


def test_refresh_preserves_process_failure_and_missing_evaluation(tmp_path):
    rows = [dict(controller="ppo", seed=42, fault="none", exit_code=1,
                 run_directory=None, passed=None, wall_time_s=1,
                 failure="inference traceback"),
            dict(controller="ppo", seed=43, fault="none", exit_code=0,
                 run_directory=None, passed=None, wall_time_s=1, failure=None)]
    (tmp_path / "runs.json").write_text(json.dumps(rows), encoding="utf-8")
    summary = refresh_results(tmp_path)
    refreshed = json.loads((tmp_path / "runs.json").read_text(encoding="utf-8"))
    assert refreshed[0]["termination_reason"] == "algorithm_exception"
    assert refreshed[0]["failure"] == "inference traceback"
    assert refreshed[1]["termination_reason"] == "missing_evaluation"
    assert summary["controllers"]["ppo"]["completed_evaluations"] == 0
    assert summary["controllers"]["ppo"]["collision_rate"] is None
    report = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "algorithm_exception" in report and "missing_evaluation" in report
    import csv
    with (tmp_path / "metrics.csv").open(encoding="utf-8-sig", newline="") as stream:
        metrics = list(csv.DictReader(stream))
    assert len(metrics) == 2
    assert metrics[0]["collision_stop_events"] == ""
