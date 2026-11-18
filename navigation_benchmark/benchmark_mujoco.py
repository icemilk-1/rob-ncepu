"""Run reproducible MuJoCo course comparisons and summarize their evidence."""
from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "lite2_sim"
DEFAULT_SEEDS = (42, 43, 45)


def termination_reason(evidence, exit_code):
    """A simulator exit code of one also represents normal task failure."""
    if not evidence:
        return "algorithm_exception" if exit_code else "missing_evaluation"
    state = evidence.get("result")
    if state in ("runtime_error", "algorithm_exception"):
        return "algorithm_exception"
    if evidence.get("passed"):
        return None
    if state and state != "goal_reached":
        return state
    failed = [key for key, passed in evidence.get("checks", {}).items() if passed is False]
    return "evaluation_failed:" + ",".join(failed)


def write_reports(output, records, summary):
    columns = ["controller", "seed", "fault", "passed", "result", "termination_reason",
               "distance_travelled_m", "elapsed_simulation_s", "collision_stop_events",
               "minimum_clearance_m", "clearance_scope", "safety_intervention_ticks", "wall_time_s",
               "model_sha256", "run_directory"]
    with (output / "metrics.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(records)
    lines = ["# Navigation benchmark report", "",
             "Scope: MuJoCo simulation; execution parameters remain uncalibrated on physical Lite2.", "",
             "| Controller | Runs | Successes | Success rate | Collision rate |",
             "|---|---:|---:|---:|---:|"]
    for controller, values in summary["controllers"].items():
        success = values.get("success_rate")
        collision = values.get("collision_rate")
        lines.append("| %s | %s | %s | %s | %s |" % (
            controller, values["runs"], values["successes"],
            "unavailable" if success is None else "%.3f" % success,
            "unavailable" if collision is None else "%.3f" % collision))
    lines.extend(["", "## Run outcomes", "",
                  "| Controller | Seed | Fault | Outcome |",
                  "|---|---:|---|---|"])
    for row in records:
        reason = row.get("termination_reason") or ("passed" if row.get("passed") else "unavailable")
        lines.append("| %s | %s | %s | %s |" % (
            row["controller"], row["seed"], row.get("fault", "none"), reason))
    lines.extend(["", "## Measurement limits", "",
                  "Missing values remain blank in metrics.csv and null in runs.json.",
                  "Collision rate is the fraction of measured runs with at least one executor collision stop.",
                  "Clearance scope is retained per run as clearance_scope. Where scene_clearance.json is complete, distances cover the executor body envelope against all group-3 collision geometries using truth poses and recorded stage height settings. Older fallback measurements cover rubble only.",
                  "Compute times measure the navigation tick (including planning when scheduled); wall times also include sensor simulation and artifact generation.",
                  "Safety counts are intervention ticks, separate from manual intervention and collision stops.",
                  "Pending measurements: " + (", ".join(summary.get("metrics_pending", [])) or "none"), "",
                  "Native evidence paths, configuration and source hashes are retained in runs.json.", ""])
    variants = summary.get("source_variants", {})
    if variants:
        lines.extend(["## Source consistency", "",
                      "These recorded source files have multiple hashes across the selected runs. Review before treating the runs as one frozen-version comparison:", ""])
        lines.extend("- %s: %d versions" % (name, len(hashes))
                     for name, hashes in sorted(variants.items()))
        lines.append("")
    (output / "report.md").write_text("\n".join(lines), encoding="utf-8")


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run_provenance(run_dir, config):
    """Hash recorded inputs, never substitute current source for a historical run."""
    if run_dir is None:
        return {}
    snapshot = run_dir / "source_snapshot"
    core = snapshot / "controllers" / "sensor_capture" / "navigation_core"
    sources = {}
    for name in ("pure_pursuit.py", "controller_adapter.py", "control.py", "session.py",
                 "local_policy.py", "course.py", "contracts.py"):
        source = core / name
        sources[name] = _sha256(source) if source.is_file() else None
    navigation = config.get("navigation") or {}
    execution_keys = ("max_linear_speed_m_s", "max_yaw_speed_rad_s",
                      "acceleration_m_s2", "deceleration_m_s2",
                      "angular_acceleration_rad_s2", "stop_delay_s", "control_period_s",
                      "navigation_timeout_s", "command_timeout_s")
    config_path = run_dir / "config_snapshot.json"
    return {"source_sha256": sources,
            "config_sha256": _sha256(config_path) if config_path.is_file() else None,
            "execution_parameters": {key: navigation.get(key) for key in execution_keys},
            "execution_calibration": "simulation assumptions; physical calibration pending",
            "stage_execution_overrides": config.get("course"),
            "sampled_randomization": config.get("randomization_sampled")}


def _refresh_clearance(run_dir: Path) -> dict:
    """Recompute evaluation-only clearance from the recorded MuJoCo truth trace."""
    try:
        import numpy as np
        import mujoco
    except ImportError:
        return {}
    sys.path.insert(0, str(SIM / "controllers" / "sensor_capture"))
    sys.path.insert(0, str(SIM))
    from mujoco_navigation import obstacle_avoidance_audit, scene_clearance_audit

    scene = run_dir / "scene.xml"
    config_path = run_dir / "config_snapshot.json"
    trace_path = run_dir / "slam_trajectory.csv"
    if not (scene.is_file() and config_path.is_file() and trace_path.is_file()):
        return {}
    model = mujoco.MjModel.from_xml_path(str(scene))
    config = json.loads(config_path.read_text(encoding="utf-8"))
    trace = np.loadtxt(trace_path, delimiter=",", skiprows=1)
    audit = obstacle_avoidance_audit(model, config, trace.tolist())
    input_path = run_dir / "navigation_inputs.jsonl.gz"
    if input_path.is_file():
        with gzip.open(input_path, "rt", encoding="utf-8") as stream:
            inputs = [json.loads(line) for line in stream if line.strip()]
        scene = scene_clearance_audit(model, config, trace.tolist(), inputs)
        (run_dir / "scene_clearance.json").write_text(json.dumps(scene, indent=2), encoding="utf-8")
        audit["rubble_minimum_clearance_m"] = audit.get("minimum_clearance_m")
        if scene["complete"]:
            audit["minimum_clearance_m"] = scene["minimum_clearance_m"]
            audit["clearance_scope"] = scene["scope"]
    (run_dir / "obstacle_avoidance_verification.json").write_text(
        json.dumps(audit, indent=2), encoding="utf-8")
    return audit


def _training_manifest(model: Path | None, model_sha256: str | None = None) -> dict:
    candidates = []
    if model is not None:
        candidates.append(model.resolve().parent / "training_manifest.json")
    if model_sha256:
        for manifest_path in (SIM / "runs").glob("rl_*/**/training_manifest.json"):
            policy_path = manifest_path.parent / "policy.zip"
            if policy_path.is_file() and _sha256(policy_path) == model_sha256:
                candidates.append(manifest_path)
    for manifest_path in candidates:
        if manifest_path.is_file():
            try:
                return json.loads(manifest_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
    return {}


def _run_matrix(output, seeds, ppo_model, fault, course_stage, selected_controllers=None,
                scene='ruins_reference', goal=None):
    controllers = [("pure_pursuit", None), ("local_sampling", None)]
    if ppo_model is not None:
        controllers.append(("ppo", ppo_model.resolve()))
    if selected_controllers:
        controllers = [entry for entry in controllers if entry[0] in selected_controllers]
    records = []
    for controller, model in controllers:
        for seed in seeds:
            command = [sys.executable, str(SIM / "run_mujoco.py"), "--scene", scene,
                       "--course" if goal is None else "--navigate", "--headless", "--seed", str(seed), "--controller", controller,
                       "--fault", fault]
            if goal is not None:
                command.extend(['--goal-x', str(goal[0]), '--goal-y', str(goal[1])])
            if course_stage:
                command.extend(("--course-stage", course_stage))
            if model is not None:
                command.extend(("--local-policy", str(model)))
            started = time.perf_counter()
            process = subprocess.run(command, cwd=SIM, capture_output=True, text=True)
            elapsed_wall = time.perf_counter() - started
            run_dir = None
            for line in process.stdout.splitlines():
                if line.startswith("Run output: "):
                    run_dir = Path(line.split("Run output: ", 1)[1].strip())
                    if not run_dir.is_absolute():
                        run_dir = SIM / run_dir
            evidence_path = run_dir / ('course_verification.json' if goal is None else 'navigation_verification.json') if run_dir else None
            evidence = None
            if evidence_path is not None and evidence_path.is_file():
                evidence = json.loads(evidence_path.read_text(encoding="utf-8"))
            navigation_path = run_dir / "navigation_summary.json" if run_dir else None
            navigation = (json.loads(navigation_path.read_text(encoding="utf-8"))
                          if navigation_path is not None and navigation_path.is_file() else None)
            metrics = (navigation or {}).get("evaluation_only", {})
            clearance_path = run_dir / "obstacle_avoidance_verification.json" if run_dir else None
            clearance = (json.loads(clearance_path.read_text(encoding="utf-8"))
                         if clearance_path is not None and clearance_path.is_file() else {})
            config_path = run_dir / "config_snapshot.json" if run_dir else None
            config = (json.loads(config_path.read_text(encoding="utf-8"))
                      if config_path is not None and config_path.is_file() else {})
            policy_config = config.get("rl_policy") or {}
            training_manifest = _training_manifest(model, policy_config.get("sha256"))
            checks = (evidence or {}).get("checks", {})
            failed_checks = [name for name, passed in checks.items() if passed is False]
            terminal_state = (evidence or {}).get("result")
            records.append({
                "controller": controller, "seed": seed,
                "fault": fault,
                "provenance": run_provenance(run_dir, config),
                "model_sha256": (config.get("rl_policy") or {}).get("sha256"),
                "encoder_dimension": training_manifest.get("encoder_dimension"),
                "policy_enabled_stages": policy_config.get("stages", []),
                "random_seed": (config.get("navigation") or {}).get("random_seed", seed),
                "exit_code": process.returncode, "wall_time_s": elapsed_wall,
                "run_directory": str(run_dir.resolve()) if run_dir else None,
                "result": None if evidence is None else evidence.get("result"),
                "passed": None if evidence is None else evidence.get("passed"),
                "failed_checks": failed_checks,
                "termination_reason": termination_reason(evidence, process.returncode),
                "stages": None if evidence is None else evidence.get("stages"),
                "manual_interventions": None if evidence is None else evidence.get("manual_interventions"),
                "distance_travelled_m": metrics.get("distance_travelled_m"),
                "elapsed_simulation_s": (navigation or {}).get("elapsed_simulation_s"),
                "collision_stop_events": metrics.get("collision_stop_events"),
                "safety_intervention_ticks": metrics.get("safety_intervention_ticks"),
                "minimum_clearance_m": clearance.get("minimum_clearance_m"),
                "clearance_sample_count": clearance.get("clearance_sample_count"),
                "navigation_tick_compute_s": metrics.get("navigation_tick_compute_s"),
                "failure": (process.stderr[-4000:] if process.returncode != 0 else
                            (None if evidence is None or evidence.get("passed")
                             else "failed checks: " + ", ".join(failed_checks))),
            })
            output.mkdir(parents=True, exist_ok=True)
            (output / "runs.json").write_text(json.dumps(records, indent=2), encoding="utf-8")
    return records


def _summarize(records):
    grouped = {}
    for controller in sorted({row["controller"] for row in records}):
        rows = [row for row in records if row["controller"] == controller]
        scored = [row for row in rows if row["passed"] is not None]
        collision_scored = [row for row in rows if row.get("collision_stop_events") is not None]
        grouped[controller] = {
            "runs": len(rows), "completed_evaluations": len(scored),
            "successes": sum(bool(row["passed"]) for row in scored),
            "success_rate": (sum(bool(row["passed"]) for row in scored) / len(scored)
                             if scored else None),
            "collision_rate": (sum(row["collision_stop_events"] > 0 for row in collision_scored)
                               / len(collision_scored) if collision_scored else None),
            "collision_evaluated_runs": len(collision_scored),
            "missing_or_failed_runs": [row["seed"] for row in rows if row["passed"] is None],
            "failed_evaluations": [
                {"seed": row["seed"], "fault": row.get("fault", "none"),
                 "reason": row.get("termination_reason"),
                 "failed_checks": row.get("failed_checks", [])}
                for row in rows if row.get("passed") is False],
            "mean_wall_time_s": (sum(row["wall_time_s"] for row in rows) / len(rows)
                                 if rows else None),
            "physical_validation": False,
        }
    return grouped


def refresh_results(output: Path, merge_results: Path | None = None) -> dict:
    """Add simulation metrics to an existing run ledger without rerunning it."""
    records_path = output / "runs.json"
    records = json.loads(records_path.read_text(encoding="utf-8"))
    if merge_results is not None:
        replacement_rows = json.loads((merge_results / "runs.json").read_text(encoding="utf-8"))
        replacements = {(row["controller"], row["seed"], row.get("fault", "none")): row
                        for row in replacement_rows}
        records = [replacements.get((row["controller"], row["seed"],
                                     row.get("fault", "none")), row) for row in records]
    for record in records:
        run_dir = Path(record["run_directory"]) if record.get("run_directory") else None
        summary_path = run_dir / "navigation_summary.json" if run_dir else None
        navigation = (json.loads(summary_path.read_text(encoding="utf-8"))
                      if summary_path is not None and summary_path.is_file() else {})
        evidence_path = run_dir / "course_verification.json" if run_dir else None
        evidence = (json.loads(evidence_path.read_text(encoding="utf-8"))
                    if evidence_path is not None and evidence_path.is_file() else {})
        clearance_path = run_dir / "obstacle_avoidance_verification.json" if run_dir else None
        clearance = (json.loads(clearance_path.read_text(encoding="utf-8"))
                     if clearance_path is not None and clearance_path.is_file() else {})
        if (clearance.get("clearance_scope") is None and run_dir is not None):
            clearance = _refresh_clearance(run_dir) or clearance
        config_path = run_dir / "config_snapshot.json" if run_dir else None
        config = (json.loads(config_path.read_text(encoding="utf-8"))
                  if config_path is not None and config_path.is_file() else {})
        metrics = navigation.get("evaluation_only", {})
        record["provenance"] = run_provenance(run_dir, config)
        record["distance_travelled_m"] = metrics.get("distance_travelled_m")
        record["elapsed_simulation_s"] = navigation.get("elapsed_simulation_s")
        record["collision_stop_events"] = metrics.get("collision_stop_events")
        record["safety_intervention_ticks"] = metrics.get("safety_intervention_ticks")
        record["minimum_clearance_m"] = clearance.get("minimum_clearance_m")
        record["clearance_scope"] = clearance.get("clearance_scope", clearance.get("scope"))
        record["rubble_minimum_clearance_m"] = clearance.get("rubble_minimum_clearance_m")
        record["clearance_sample_count"] = clearance.get("clearance_sample_count")
        record["navigation_tick_compute_s"] = metrics.get("navigation_tick_compute_s")
        checks = evidence.get("checks", {})
        record["failed_checks"] = [name for name, passed in checks.items() if passed is False]
        terminal_state = evidence.get("result")
        record["termination_reason"] = termination_reason(evidence, record.get("exit_code", 0))
        if evidence and not evidence.get("passed") and record.get("exit_code", 0) == 0:
            record["failure"] = "failed checks: " + ", ".join(record["failed_checks"])
        record["model_sha256"] = (config.get("rl_policy") or {}).get("sha256")
        policy = config.get("rl_policy") or {}
        model_path = Path(policy["model"]) if policy.get("model") else None
        training_manifest = _training_manifest(model_path, record.get("model_sha256"))
        record["encoder_dimension"] = training_manifest.get("encoder_dimension")
        record["policy_enabled_stages"] = policy.get("stages", [])
        decisions_path = run_dir / "local_policy_decisions.jsonl" if run_dir else None
        if decisions_path is not None and decisions_path.is_file():
            actions = active = interventions = 0
            with decisions_path.open(encoding="utf-8") as stream:
                for line in stream:
                    if not line.strip():
                        continue
                    debug = json.loads(line).get("debug")
                    if debug is not None:
                        active += 1
                        actions += debug.get("raw_action") is not None
                        interventions += bool(debug.get("intervened"))
            record["policy_inference_evidence"] = {
                "active_ticks": active, "raw_action_ticks": actions,
                "guard_intervention_ticks": interventions}
        record["random_seed"] = (config.get("navigation") or {}).get("random_seed", record.get("seed"))
        source_path = (run_dir / "source_snapshot" / "controllers" / "sensor_capture"
                       / "navigation_core" / "pure_pursuit.py") if run_dir else None
        record["controller_source_sha256"] = (
            _sha256(source_path) if source_path is not None and source_path.is_file() else None)
    records_path.write_text(json.dumps(records, indent=2), encoding="utf-8")
    has_clearance = bool(records) and all(row.get("minimum_clearance_m") is not None
                                          for row in records)
    has_timing = bool(records) and all(row.get("navigation_tick_compute_s") is not None
                                       for row in records)
    has_safety = bool(records) and all(row.get("safety_intervention_ticks") is not None
                                       for row in records)
    ppo_manifest = next((row for row in records if row.get("controller") == "ppo"), None)
    source_hashes = {}
    for row in records:
        for name, digest in ((row.get("provenance") or {}).get("source_sha256") or {}).items():
            if digest is not None:
                source_hashes.setdefault(name, set()).add(digest)
    source_variants = {name: sorted(hashes) for name, hashes in source_hashes.items()
                       if len(hashes) > 1}
    metrics_available = ["course_success", "stage_results", "manual_interventions",
                         "distance_travelled_m", "collision_stop_events",
                         "elapsed_simulation_s", "wall_time_s"]
    if has_safety:
        metrics_available.append("safety_intervention_ticks")
    if has_clearance:
        metrics_available.append("minimum_clearance_m")
    if has_timing:
        metrics_available.append("navigation_tick_compute_s")
    summary = {
        "schema": "lite2-navigation-benchmark-v1",
        "scene": "ruins_reference", "runs": len(records),
        "controllers": _summarize(records), "runs_file": str(records_path.resolve()),
        "source_variants": source_variants,
        "ppo_policy": (None if ppo_manifest is None else {
            "sha256": ppo_manifest.get("model_sha256"),
            "encoder_dimension": ppo_manifest.get("encoder_dimension"),
            "enabled_stages": ppo_manifest.get("policy_enabled_stages"),
        }),
        "metrics_available": metrics_available,
        "metrics_pending": (([] if has_clearance else ["minimum_clearance_m"])
                            + ([] if has_timing else ["navigation_tick_compute_s"])
                            + ([] if has_safety else ["safety_intervention_ticks"])),
        "scope": "MuJoCo simulation only. Physical Lite2 validation is false.",
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    write_reports(output, records, summary)
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", default=list(DEFAULT_SEEDS))
    parser.add_argument("--ppo-model", type=Path)
    parser.add_argument("--controllers", nargs="+",
                        choices=("pure_pursuit", "local_sampling", "ppo"),
                        help="Optional controller subset for focused reruns.")
    parser.add_argument("--fault", choices=("none", "localization_drift", "body_occupancy"), default="none")
    parser.add_argument("--faults", nargs="+", choices=("none", "localization_drift", "body_occupancy"),
                        help="Run each selected fault as a separate complete controller/seed matrix.")
    parser.add_argument("--course-stage", help="Optionally limit each run to one named course stage.")
    parser.add_argument("--out", type=Path, default=ROOT / "navigation_benchmark/results/mujoco_course")
    parser.add_argument("--refresh-existing", action="store_true",
                        help="Add native simulation metrics to an existing runs.json without rerunning.")
    parser.add_argument("--merge-results", type=Path,
                        help="Replace matching controller/seed/fault rows from another results directory before refreshing.")
    args = parser.parse_args()
    if args.refresh_existing:
        print(json.dumps(refresh_results(args.out, args.merge_results), indent=2))
        return 0
    if args.ppo_model is not None and not args.ppo_model.is_file():
        parser.error("PPO model does not exist")
    if args.controllers and "ppo" in args.controllers and args.ppo_model is None:
        parser.error("Selecting PPO requires --ppo-model.")
    if args.faults:
        records = []
        for fault in dict.fromkeys(args.faults):
            child = args.out / fault
            rows = _run_matrix(child, args.seeds, args.ppo_model, fault,
                               args.course_stage, args.controllers)
            refresh_results(child)
            records.extend(rows)
            args.out.mkdir(parents=True, exist_ok=True)
            (args.out / "runs.json").write_text(json.dumps(records, indent=2), encoding="utf-8")
        summary = refresh_results(args.out)
        summary.update(faults=list(dict.fromkeys(args.faults)), seeds=args.seeds,
                       course_stage=args.course_stage, course=True)
        (args.out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(json.dumps(summary, indent=2))
        return 0 if all(row["passed"] is not None for row in records) else 1
    records = _run_matrix(args.out, args.seeds, args.ppo_model, args.fault,
                          args.course_stage, args.controllers)
    ppo_training = _training_manifest(args.ppo_model)
    summary = {
        "schema": "lite2-navigation-benchmark-v1",
        "created_at": datetime.now(timezone.utc).isoformat(),
        "scene": "ruins_reference", "seeds": args.seeds,
        "course": True, "course_stage": args.course_stage, "fault": args.fault,
        "controllers": _summarize(records),
        "ppo_model": None if args.ppo_model is None else {
            "path": str(args.ppo_model.resolve()), "sha256": _sha256(args.ppo_model),
            "encoder_dimension": ppo_training.get("encoder_dimension"),
            "enabled_stages": (next((row.get("policy_enabled_stages") for row in records
                                       if row["controller"] == "ppo"), []))},
        "metrics_available": ["course_success", "stage_results", "manual_interventions",
                              "distance_travelled_m", "collision_stop_events",
                              "minimum_clearance_m", "navigation_tick_compute_s",
                              "elapsed_simulation_s", "wall_time_s"],
        "metrics_pending": ["safety_interventions"],
        "scope": "MuJoCo simulation only. Physical robot validation is false.",
    }
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    refreshed = refresh_results(args.out)
    for key in ("created_at", "seeds", "course", "course_stage", "fault", "ppo_model"):
        refreshed[key] = summary[key]
    summary = refreshed
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if all(row["passed"] is not None for row in records) else 1


if __name__ == "__main__":
    raise SystemExit(main())
