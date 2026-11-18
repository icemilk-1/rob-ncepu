"""Check exact controller/seed/fault coverage without confusing task failure with missing evidence."""
import argparse
import itertools
import json
from pathlib import Path


def audit(directories, seeds=(42, 43, 45), faults=("none", "body_occupancy", "localization_drift")):
    rows = {}
    for directory in directories:
        ledger = Path(directory) / "runs.json"
        if not ledger.is_file():
            continue
        for row in json.loads(ledger.read_text(encoding="utf-8")):
            key = (row["controller"], row["seed"], row.get("fault", "none"))
            rows[key] = row
    expected = set(itertools.product(("pure_pursuit", "local_sampling", "ppo"), seeds, faults))
    missing = sorted(expected - rows.keys())
    incomplete = []
    for key in sorted(expected & rows.keys()):
        row = rows[key]
        issues = []
        if row.get("passed") is None and not row.get("failure"):
            issues.append("missing evaluation and failure evidence")
        run = Path(row["run_directory"]) if row.get("run_directory") else None
        if run is None or not run.is_dir():
            issues.append("native run directory missing")
        if row.get("passed") is not None:
            if run is not None and run.is_dir():
                for artifact in ("course_verification.json", "navigation_summary.json",
                                 "config_snapshot.json", "slam_trajectory.csv"):
                    if not (run / artifact).is_file():
                        issues.append("native evidence missing: " + artifact)
                course_path = run / "course_verification.json"
                if course_path.is_file():
                    try:
                        native = json.loads(course_path.read_text(encoding="utf-8"))
                        if native.get("passed") is not row.get("passed"):
                            issues.append("ledger/native passed mismatch")
                        if native.get("result") != row.get("result"):
                            issues.append("ledger/native terminal state mismatch")
                    except (OSError, ValueError):
                        issues.append("native course evidence unreadable")
            for metric in ("distance_travelled_m", "elapsed_simulation_s", "collision_stop_events",
                           "minimum_clearance_m", "safety_intervention_ticks", "navigation_tick_compute_s"):
                if row.get(metric) is None:
                    issues.append("missing " + metric)
        if issues:
            incomplete.append({"case": key, "issues": issues})
    return {"expected_cases": len(expected), "recorded_cases": len(expected & rows.keys()),
            "missing_cases": missing, "incomplete_cases": incomplete,
            "matrix_evidence_complete": not missing and not incomplete,
            "scope": "Matrix coverage only; does not certify P0/P1 or physical hardware."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    result = audit(args.directories)
    payload = json.dumps(result, indent=2)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(payload, encoding="utf-8")
    print(payload)
    return 0 if result["matrix_evidence_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
