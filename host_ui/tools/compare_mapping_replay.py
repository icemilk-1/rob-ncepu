"""Compare baseline vs turns mapping-replay metrics offline.

Never edits production launch. Promotion is a recommendation only; evidence
must come from isolated rosbag replay JSON reports.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
PRODUCTION = ROOT / "lite2_sim/hardware/navigation_mapping.launch"


def _finite(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return number


def summarize_poses(poses: list[dict]) -> dict:
    """poses: [{x,y,yaw_deg}, ...] in one frame (odom or map)."""
    xs, ys, yaws = [], [], []
    for pose in poses:
        x, y, yaw = (_finite(pose.get("x")), _finite(pose.get("y")),
                     _finite(pose.get("yaw_deg")))
        if None in (x, y, yaw):
            continue
        xs.append(x)
        ys.append(y)
        yaws.append(yaw)
    if not xs:
        return {"count": 0}
    return {
        "count": len(xs),
        "x_range_m": max(xs) - min(xs),
        "y_range_m": max(ys) - min(ys),
        "xy_range_m": max(max(xs) - min(xs), max(ys) - min(ys)),
        "yaw_range_deg": max(yaws) - min(yaws),
        "endpoint_error_m": math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]),
    }


def compare_reports(baseline: dict, turns: dict) -> dict:
    """Compare two replay metric reports produced after bag playback."""
    result = {
        "schema": "lite2-mapping-replay-compare-v1",
        "scope": "offline_metrics_only",
        "production_launch_modified": False,
        "production_path": str(PRODUCTION.resolve()),
        "real_robot_validated": False,
        "baseline": baseline,
        "turns": turns,
        "deltas": {},
        "promotion": {
            "recommend_update_production": False,
            "reasons": [],
            "blockers": [],
        },
    }
    keys = (
        "keyframe_count",
        "xy_range_m",
        "yaw_range_deg",
        "endpoint_error_m",
        "wall_ghost_m",
        "processing_lag_p95_s",
        "queue_backlog_frames",
    )
    for key in keys:
        left, right = _finite(baseline.get(key)), _finite(turns.get(key))
        if left is None or right is None:
            continue
        result["deltas"][key] = {
            "baseline": left,
            "turns": right,
            "delta": right - left,
        }

    promo = result["promotion"]
    ghost_b = _finite(baseline.get("wall_ghost_m"))
    ghost_t = _finite(turns.get("wall_ghost_m"))
    end_b = _finite(baseline.get("endpoint_error_m"))
    end_t = _finite(turns.get("endpoint_error_m"))
    lag_t = _finite(turns.get("processing_lag_p95_s"))
    backlog = _finite(turns.get("queue_backlog_frames"))

    if ghost_t is not None and ghost_b is not None and ghost_t + 1e-9 < ghost_b:
        promo["reasons"].append("turns_lower_wall_ghost")
    if end_t is not None and end_b is not None and end_t + 1e-9 < end_b:
        promo["reasons"].append("turns_lower_endpoint_error")
    if lag_t is not None and lag_t > 0.2:
        promo["blockers"].append("turns_processing_lag_p95_above_0.2s")
    if backlog is not None and backlog > 2:
        promo["blockers"].append("turns_queue_backlog_above_2")
    if not baseline.get("bag_id") or baseline.get("bag_id") != turns.get("bag_id"):
        promo["blockers"].append("reports_not_from_same_bag")
    if not baseline.get("scenario") or baseline.get("scenario") != turns.get("scenario"):
        promo["blockers"].append("reports_not_from_same_scenario")
    if ghost_t is None and end_t is None:
        promo["blockers"].append("missing_core_accuracy_metrics")

    improved = bool(promo["reasons"]) and not promo["blockers"]
    # Require an explicit operator confirmation flag in the turns report.
    if improved and turns.get("operator_confirms_better") is True:
        promo["recommend_update_production"] = True
    elif improved:
        promo["blockers"].append("operator_confirmation_required")
    else:
        if not promo["reasons"]:
            promo["blockers"].append("no_accuracy_improvement_observed")
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--turns", type=Path, required=True)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "docs/acceptance/mapping_replay_compare.json")
    args = parser.parse_args(argv)
    baseline = json.loads(args.baseline.read_text(encoding="utf-8"))
    turns = json.loads(args.turns.read_text(encoding="utf-8"))
    report = compare_reports(baseline, turns)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                        encoding="utf-8")
    print(json.dumps({
        "output": str(args.out.resolve()),
        "recommend_update_production": report["promotion"]["recommend_update_production"],
        "blockers": report["promotion"]["blockers"],
        "production_launch_modified": False,
    }, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
