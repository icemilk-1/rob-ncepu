import json
from navigation_benchmark.acceptance.audit_matrix import audit


def test_matrix_audit_accepts_documented_failures_and_requires_native_evidence(tmp_path):
    rows = []
    for controller in ("pure_pursuit", "local_sampling", "ppo"):
        run = tmp_path / controller
        run.mkdir()
        for name in ("course_verification.json", "navigation_summary.json",
                     "config_snapshot.json", "slam_trajectory.csv"):
            (run / name).write_text("{}", encoding="utf-8")
        (run / "course_verification.json").write_text(
            json.dumps({"passed": False, "result": "start_blocked"}), encoding="utf-8")
        rows.append(dict(controller=controller, seed=42, fault="body_occupancy", passed=False,
                         result="start_blocked", run_directory=str(run),
                         distance_travelled_m=0., elapsed_simulation_s=1., collision_stop_events=0,
                         minimum_clearance_m=.1, safety_intervention_ticks=0,
                         navigation_tick_compute_s={"count": 20}))
    (tmp_path / "runs.json").write_text(json.dumps(rows), encoding="utf-8")
    result = audit([tmp_path], seeds=(42,), faults=("body_occupancy",))
    assert result["matrix_evidence_complete"]
    (tmp_path / "ppo/course_verification.json").write_text(
        json.dumps({"passed": True, "result": "goal_reached"}), encoding="utf-8")
    result = audit([tmp_path], seeds=(42,), faults=("body_occupancy",))
    assert "ledger/native passed mismatch" in result["incomplete_cases"][0]["issues"]
    (tmp_path / "ppo/course_verification.json").unlink()
    result = audit([tmp_path], seeds=(42,), faults=("body_occupancy",))
    assert not result["matrix_evidence_complete"]
    assert "native evidence missing: course_verification.json" in result["incomplete_cases"][0]["issues"]
