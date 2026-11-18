"""Deterministically reconstruct PPO guard decisions and same-input controls.

This is an offline diagnostics entry point. It imports neither the robot SDK nor
the simulator executor, and writes only beneath results/p3_1_diagnostics.
"""
import copy
import argparse
import csv
import gzip
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "lite2_sim"
OUT = ROOT / "navigation_benchmark/results/p3_1_diagnostics/ppo_guard"
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(SIM / "controllers/sensor_capture"))
sys.path.insert(0, str(SIM / "tools"))

import replay_navigation
from navigation_core import local_policy

SUSTAINED_CYCLES = 10  # configurable: 0.5 s at the recorded 20 Hz control rate
BEFORE_CYCLES = 20
AFTER_CYCLES = 50
SEEDS = (42, 43, 45)
LEDGER = ROOT / "navigation_benchmark/results/unified_controller_course/runs.json"


def _path_progress(path, xy):
    if not path or len(path) < 2:
        return None
    best = (float("inf"), 0.0)
    walked = 0.0
    px, py = xy
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        length = math.sqrt(length2)
        if length2 <= 1e-15:
            continue
        u = max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / length2))
        qx, qy = a[0] + u * dx, a[1] + u * dy
        distance = math.hypot(px - qx, py - qy)
        if distance < best[0]:
            best = (distance, walked + u * length)
        walked += length
    return best[1]


def _controller_wrapper(original, rows, map_snapshots):
    def wrapped(session, policy, preferred, now):
        # Run the preserved PPO implementation first; its input/state is not
        # altered by the diagnostics. The session remains at the decision pose.
        command = original(session, policy, preferred, now)
        debug = copy.deepcopy(session.local_policy_debug or {})

        # Evaluate the existing sampler against a shallow session view with its
        # mutable controller settings/path state detached. The occupancy grid is
        # shared read-only; no simulator truth or execution state is accessible.
        shadow = copy.copy(session)
        shadow.settings = dict(session.settings)
        shadow.plan = copy.copy(session.plan)
        shadow.navigator = copy.copy(session.navigator)
        sampling = shadow._local_rollout(preferred, now)
        sample_trace = []
        sample_safe, _, sample_verdict = session.check_local_candidate(
            sampling.linear_x_m_s, sampling.angular_z_rad_s, trace=sample_trace)

        raw = debug.get("raw_action")
        mapped = None
        ppo_trace = []
        ppo_safe = None
        ppo_reason = debug.get("reason")
        if raw is not None:
            clipped = np.clip(np.asarray(raw, dtype=float), -1.0, 1.0)
            mapped = [float((clipped[0] + 1.0) * 0.5 * session.settings["max_linear_speed_m_s"]),
                      float(clipped[1] * session.settings["max_yaw_speed_rad_s"])]
            ppo_safe, _, verdict = session.check_local_candidate(*mapped, trace=ppo_trace)
            if ppo_safe:
                ppo_reason = None
            elif ppo_reason is None:
                ppo_reason = "unsafe_" + str(verdict)

        path = [list(point) for point in session.plan.path]
        path_hash = hashlib.sha256(json.dumps(path, separators=(",", ":")).encode()).hexdigest()[:16]
        pose = list(session.pose)
        goal = None if session.goal is None else list(session.goal)
        distance_goal = None if goal is None else math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        snapshot_key = None
        if ppo_reason == "unsafe_occupied" and ppo_trace:
            snapshot_key = "%.9f" % now
            if snapshot_key not in map_snapshots:
                map_snapshots[snapshot_key] = {
                    "timestamp_s": now, "pose": pose, "goal": goal, "path": path,
                    "resolution_m": float(session.grid.resolution),
                    "x_min_m": float(session.grid.x_min), "y_min_m": float(session.grid.y_min),
                    "log_odds": np.asarray(session.grid.log_odds, dtype=np.float32).copy(),
                    "threshold": float(session.settings["occupied_log_odds_threshold"]),
                    "body_points": np.asarray(session.body_points, dtype=np.float32).copy(),
                    "guard_trace": ppo_trace,
                }
        rows.append({
            "timestamp_s": float(now), "pose_x_m": pose[0], "pose_y_m": pose[1], "pose_yaw_rad": pose[2],
            "goal_x_m": None if goal is None else goal[0], "goal_y_m": None if goal is None else goal[1],
            "goal_distance_m": distance_goal, "global_path_json": json.dumps(path, separators=(",", ":")),
            "path_hash": path_hash, "path_projection_m": _path_progress(path, pose[:2]),
            "preferred_v_m_s": preferred.linear_x_m_s, "preferred_w_rad_s": preferred.angular_z_rad_s,
            "ppo_raw_action_v_norm": None if raw is None else raw[0],
            "ppo_raw_action_w_norm": None if raw is None else raw[1],
            "ppo_action_v_limit_m_s": float(session.settings["max_linear_speed_m_s"]),
            "ppo_action_w_limit_rad_s": float(session.settings["max_yaw_speed_rad_s"]),
            "ppo_mapped_v_m_s": None if mapped is None else mapped[0],
            "ppo_mapped_w_rad_s": None if mapped is None else mapped[1],
            "ppo_guard_safe": ppo_safe, "ppo_guard_reason": ppo_reason,
            "ppo_guard_applied_v_m_s": command.linear_x_m_s,
            "ppo_guard_applied_w_rad_s": command.angular_z_rad_s,
            "historical_applied_v_m_s": debug.get("applied", [None, None])[0],
            "historical_applied_w_rad_s": debug.get("applied", [None, None])[1],
            "ppo_guard_trace_json": json.dumps(ppo_trace, separators=(",", ":")),
            "sampling_v_m_s": sampling.linear_x_m_s, "sampling_w_rad_s": sampling.angular_z_rad_s,
            "sampling_guard_safe": sample_safe, "sampling_guard_reason": None if sample_safe else sample_verdict,
            "sampling_guard_trace_json": json.dumps(sample_trace, separators=(",", ":")),
            "sampling_debug_json": json.dumps(getattr(shadow, "local_rollout_debug", None), separators=(",", ":")),
            "ppo_inference_s": debug.get("duration_s"), "map_snapshot_key": snapshot_key,
            "observation_reconstruction": "deterministic_replay",
        })
        return command
    return wrapped


def _load_native_runs():
    records = json.loads(LEDGER.read_text(encoding="utf-8"))
    return {int(item["seed"]): Path(item["run_directory"])
            for item in records if item["controller"] == "ppo" and item["fault"] == "none"}


def _read_jsonl(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def _join_executor(rows, run_dir):
    trajectory = []
    with (run_dir / "slam_trajectory.csv").open(newline="", encoding="utf-8") as stream:
        trajectory = list(csv.DictReader(stream))
    times = np.asarray([float(row["sim_time_s"]) for row in trajectory])
    for row in rows:
        # The command is emitted at t and executor.step integrates [t,t+dt];
        # trace rows are stamped after that integration.
        expected = row["timestamp_s"] + 0.05
        index = int(np.argmin(np.abs(times - expected)))
        sample = trajectory[index]
        if abs(times[index] - expected) <= 1e-6:
            row["executor_sample_timestamp_s"] = times[index]
            row["executor_truth_x_m"] = float(sample["truth_x_m_eval"])
            row["executor_truth_y_m"] = float(sample["truth_y_m_eval"])
            row["executor_applied_v_m_s"] = float(sample["executed_v_m_s"])
            row["executor_applied_w_rad_s"] = float(sample["executed_w_rad_s"])
        else:
            row["executor_sample_timestamp_s"] = None
            row["executor_truth_x_m"] = row["executor_truth_y_m"] = None
            row["executor_applied_v_m_s"] = row["executor_applied_w_rad_s"] = None


def _segments(rows, minimum):
    spans = []
    start = None
    last = None
    for index, row in enumerate(rows):
        rejected = row["ppo_guard_reason"] == "unsafe_occupied"
        contiguous = (last is not None and index == last + 1 and
                     abs(row["timestamp_s"] - rows[last]["timestamp_s"] - 0.05) < 1e-6)
        if rejected:
            if start is None or not contiguous:
                if start is not None and last - start + 1 >= minimum:
                    spans.append((start, last))
                start = index
            last = index
        elif start is not None:
            if last - start + 1 >= minimum:
                spans.append((start, last))
            start = last = None
    if start is not None and last - start + 1 >= minimum:
        spans.append((start, last))
    return spans


def _statistics(rows, spans):
    active = [r for r in rows if r["ppo_raw_action_v_norm"] is not None]
    raw_v = np.asarray([r["ppo_mapped_v_m_s"] for r in active], dtype=float)
    raw_w = np.asarray([r["ppo_mapped_w_rad_s"] for r in active], dtype=float)
    action = np.asarray([[r["ppo_raw_action_v_norm"], r["ppo_raw_action_w_norm"]] for r in active], dtype=float)
    diffs = np.linalg.norm(np.diff(action, axis=0), axis=1) if len(action) > 1 else np.asarray([])
    reasons = Counter(r["ppo_guard_reason"] or "accepted" for r in active)
    max_v = float(active[0]["ppo_action_v_limit_m_s"])
    max_w = float(active[0]["ppo_action_w_limit_rad_s"])
    sampler_forward = [r for r in active if float(r["sampling_v_m_s"]) >= 0.0]
    sampler_representable = [r for r in sampler_forward
        if float(r["sampling_v_m_s"]) <= max_v + 1e-9 and
           abs(float(r["sampling_w_rad_s"])) <= max_w + 1e-9]
    shared_safe = [r for r in active if r["sampling_guard_safe"]]
    sample_safe_ppo_rejected = [r for r in shared_safe if r["ppo_guard_reason"] == "unsafe_occupied"]
    truth = [r for r in active if r.get("executor_truth_x_m") is not None]
    max_still = cur = 0
    for previous, current in zip(truth, truth[1:]):
        if math.hypot(current["executor_truth_x_m"] - previous["executor_truth_x_m"],
                      current["executor_truth_y_m"] - previous["executor_truth_y_m"]) < 0.002:
            cur += 1
            max_still = max(max_still, cur)
        else:
            cur = 0
    window_s = []
    for begin in np.arange(math.floor(active[0]["timestamp_s"]), active[-1]["timestamp_s"] + 1e-9, 5.0):
        subset = [r for r in active if begin <= r["timestamp_s"] < begin + 5.0]
        if not subset:
            continue
        accepted_truth = [r for r in subset if r.get("executor_truth_x_m") is not None]
        window_s.append({
            "start_s": float(begin), "end_s": float(begin + 5), "cycles": len(subset),
            "unsafe_occupied_rate": sum(r["ppo_guard_reason"] == "unsafe_occupied" for r in subset) / len(subset),
            "truth_progress_m": (math.hypot(accepted_truth[-1]["executor_truth_x_m"] - accepted_truth[0]["executor_truth_x_m"],
                                             accepted_truth[-1]["executor_truth_y_m"] - accepted_truth[0]["executor_truth_y_m"])
                                 if len(accepted_truth) > 1 else 0.0),
            "goal_distance_change_m": (subset[-1]["goal_distance_m"] - subset[0]["goal_distance_m"]
                                        if subset[0]["goal_distance_m"] is not None and subset[-1]["goal_distance_m"] is not None else None),
            "path_projection_change_m": (subset[-1]["path_projection_m"] - subset[0]["path_projection_m"]
                                          if subset[-1]["path_hash"] == subset[0]["path_hash"] else None),
            "path_changed": subset[-1]["path_hash"] != subset[0]["path_hash"],
        })
    return {
        "active_cycles": len(active), "rejection_counts": dict(reasons),
        "unsafe_occupied_rate": reasons["unsafe_occupied"] / max(1, len(active)),
        "mapped_raw_linear_m_s": {"mean": float(np.mean(raw_v)), "p50": float(np.quantile(raw_v, .5)),
                                  "p90": float(np.quantile(raw_v, .9)), "p99": float(np.quantile(raw_v, .99)), "max": float(np.max(raw_v))},
        "mapped_raw_angular_rad_s": {"mean": float(np.mean(raw_w)), "p50": float(np.quantile(raw_w, .5)),
                                    "p90": float(np.quantile(raw_w, .9)), "p99": float(np.quantile(raw_w, .99)),
                                    "min": float(np.min(raw_w)), "max": float(np.max(raw_w))},
        "normalized_action_delta": {"mean": float(np.mean(diffs)) if len(diffs) else 0.0,
                                    "p95": float(np.quantile(diffs, .95)) if len(diffs) else 0.0,
                                    "max": float(np.max(diffs)) if len(diffs) else 0.0},
        "same_observation_comparison": {
            "sampling_guard_safe_cycles": len(shared_safe),
            "sampling_safe_while_ppo_unsafe_occupied": len(sample_safe_ppo_rejected),
            "sampling_safe_ratio": len(shared_safe) / max(1, len(active)),
            "safe_sampling_action_forward_and_within_ppo_limits": len(sampler_representable),
            "safe_sampling_action_representable_ratio": len(sampler_representable) / max(1, len(shared_safe)),
            "safe_sampling_linear_range_m_s": ([float(min(r["sampling_v_m_s"] for r in shared_safe)),
                                                  float(max(r["sampling_v_m_s"] for r in shared_safe))] if shared_safe else None),
            "ppo_action_limits_m_s_rad_s": [max_v, max_w],
            "safe_sampling_angular_abs_max_rad_s": (float(max(abs(r["sampling_w_rad_s"]) for r in shared_safe)) if shared_safe else None),
        },
        "longest_truth_immobility_s_approx": max_still * 0.05,
        "window_metrics_5s": window_s,
        "sustained_windows": [{"start_index": a, "end_index": b,
                               "start_s": rows[a]["timestamp_s"], "end_s": rows[b]["timestamp_s"],
                               "cycles": b-a+1, "span_s": rows[b]["timestamp_s"]-rows[a]["timestamp_s"]}
                              for a, b in spans],
    }


def _write_seed(seed, run_dir):
    rows, snapshots = [], {}
    original = local_policy.guarded_policy_command
    local_policy.guarded_policy_command = _controller_wrapper(original, rows, snapshots)
    try:
        replay_result, _ = replay_navigation.replay(run_dir)
    finally:
        local_policy.guarded_policy_command = original
    _join_executor(rows, run_dir)

    # Cross-check the reconstructed decisions against the independently saved
    # per-cycle history before relying on any reconstructed swept geometry.
    historic = {float(x["timestamp_s"]): x for x in _read_jsonl(run_dir / "local_policy_decisions.jsonl")}
    mismatches = []
    for row in rows:
        item = historic.get(row["timestamp_s"])
        if item is None:
            mismatches.append({"timestamp_s": row["timestamp_s"], "field": "missing_historical_frame"})
            continue
        old = item.get("debug") or {}
        for name, left, right in (
            ("reason", row["ppo_guard_reason"], old.get("reason")),
            ("raw_action", [row["ppo_raw_action_v_norm"], row["ppo_raw_action_w_norm"]], old.get("raw_action")),
            ("applied", [row["historical_applied_v_m_s"], row["historical_applied_w_rad_s"]], old.get("applied")),
        ):
            if left is None and right is None:
                continue
            try:
                equal = np.allclose(np.asarray(left, dtype=float), np.asarray(right, dtype=float), rtol=0, atol=1e-8)
            except (TypeError, ValueError):
                equal = left == right
            if not equal:
                mismatches.append({"timestamp_s": row["timestamp_s"], "field": name, "reconstructed": left, "recorded": right})
                break

    spans = _segments(rows, SUSTAINED_CYCLES)
    first_reject = next((i for i, row in enumerate(rows) if row["ppo_guard_reason"] == "unsafe_occupied"), None)
    first_sustained = spans[0][0] if spans else None
    critical = set()
    for index in (first_reject, first_sustained):
        if index is not None:
            critical.update(range(max(0, index - BEFORE_CYCLES), min(len(rows), index + AFTER_CYCLES + 1)))
    for index, row in enumerate(rows):
        row["first_rejection_context"] = bool(first_reject is not None and max(0, first_reject-BEFORE_CYCLES) <= index <= min(len(rows)-1, first_reject+AFTER_CYCLES))
        row["first_sustained_context"] = bool(first_sustained is not None and max(0, first_sustained-BEFORE_CYCLES) <= index <= min(len(rows)-1, first_sustained+AFTER_CYCLES))
    path = OUT / f"seed_{seed}.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0]) if rows else ["timestamp_s"]
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    diag = _statistics(rows, spans)
    diag.update({
        "seed": seed, "run_directory": str(run_dir), "deterministic_replay": replay_result,
        "reconstruction_vs_historical_decisions": {"matched": not mismatches, "mismatch_count": len(mismatches), "examples": mismatches[:10]},
        "sustained_threshold_cycles": SUSTAINED_CYCLES, "control_period_s": 0.05,
        "first_unsafe_occupied": None if first_reject is None else {"index": first_reject, "timestamp_s": rows[first_reject]["timestamp_s"]},
        "first_sustained_window": None if first_sustained is None else diag["sustained_windows"][0],
        "sampled_observation_count": len(rows),
        "swept_trace_reconstruction": "available only when a deterministic PPO candidate check is rejected; trace records first rejecting 0.1 s prediction step and hit grid cells",
        "unsafe_obstacle_requests": {"row_col=" + str(cell): count for cell, count in Counter(
            tuple(cell) for row in rows for hit in json.loads(row["ppo_guard_trace_json"])
            if hit.get("reason") == "occupied" for cell in hit.get("cells", [])).items()},
        "open_loop_comparison_scope": "same recorded decision state only; no counterfactual closed-loop trajectory claim",
    })
    (OUT / f"seed_{seed}_summary.json").write_text(json.dumps(diag, indent=2), encoding="utf-8")

    # Store a visualization for the first sustained refusal; if no 10-cycle
    # window exists, use the first isolated refusal instead.
    representative = first_sustained if first_sustained is not None else first_reject
    if representative is not None:
        row = rows[representative]
        key = row["map_snapshot_key"]
        if key and key in snapshots:
            _plot_map(seed, snapshots[key], OUT / f"seed_{seed}_first_refusal_map.png")
    return diag, rows


def _plot_map(seed, snap, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    data = snap["log_odds"]
    resolution, xmin, ymin = snap["resolution_m"], snap["x_min_m"], snap["y_min_m"]
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(data >= snap["threshold"], origin="lower",
              extent=[xmin, xmin+data.shape[1]*resolution, ymin, ymin+data.shape[0]*resolution],
              cmap="gray_r", interpolation="nearest", alpha=.8)
    x, y, yaw = snap["pose"]
    points = snap["body_points"]
    c, s = math.cos(yaw), math.sin(yaw)
    world = np.column_stack((x+c*points[:, 0]-s*points[:, 1], y+s*points[:, 0]+c*points[:, 1]))
    current_rect = _footprint_polygon(snap["pose"], .30, .22)
    ax.add_patch(Polygon(current_rect, closed=True, fill=False, edgecolor="royalblue",
                         linewidth=2, label="current body footprint"))
    ax.scatter(world[:, 0], world[:, 1], s=2, c="royalblue", alpha=.25)
    trace = snap["guard_trace"]
    for item in trace:
        p = item["pose"]
        rejected = item.get("reason") == "occupied"
        rect = _footprint_polygon(p, .30, .22)
        ax.add_patch(Polygon(rect, closed=True, fill=False,
                             edgecolor="red" if rejected else "darkorange",
                             linewidth=1.7 if rejected else 1.0, alpha=.9,
                             label="first rejecting swept footprint" if rejected else
                                   ("prior swept footprint prediction" if item is trace[0] else None)))
        ax.scatter([p[0]], [p[1]], marker="x", c="red" if rejected else "darkorange", s=24)
        for row, col in item.get("cells", []):
            cx, cy = xmin+(col+.5)*resolution, ymin+(row+.5)*resolution
            ax.add_patch(plt.Rectangle((cx-resolution/2, cy-resolution/2), resolution, resolution,
                                       facecolor="red", edgecolor="darkred", alpha=.75))
    if snap["goal"]:
        gx, gy = snap["goal"][0]-x, snap["goal"][1]-y
        norm = math.hypot(gx, gy)
        if norm > 1e-9:
            ax.arrow(x, y, .65*gx/norm, .65*gy/norm, color="green", width=.008,
                     head_width=.08, length_includes_head=True, label="goal direction")
    path = snap.get("path") or []
    if path:
        ax.plot([point[0] for point in path], [point[1] for point in path],
                color="purple", linewidth=1.2, alpha=.8, label="global path (local portion shown)")
    ax.set(xlim=(x-1.2,x+1.2), ylim=(y-1.2,y+1.2))
    ax.set_aspect("equal"); ax.set_title(f"PPO seed {seed} at {snap['timestamp_s']:.2f}s: reconstructed unsafe_occupied")
    ax.set_xlabel("map x (m)"); ax.set_ylabel("map y (m)"); ax.legend(loc="best")
    fig.tight_layout(); fig.savefig(output, dpi=160); plt.close(fig)


def _footprint_polygon(pose, half_x, half_y):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+c*px-s*py, y+s*px+c*py)
            for px, py in ((-half_x,-half_y),(half_x,-half_y),
                           (half_x,half_y),(-half_x,half_y))]


def regenerate_maps():
    """Rebuild event-time occupancy snapshots and swept-footprint overlays only."""
    ppo = json.loads((OUT / "ppo_diagnostics.json").read_text(encoding="utf-8"))
    original = local_policy.guarded_policy_command
    outputs = []
    for summary in ppo["seeds"]:
        seed = summary["seed"]
        run_dir = Path(summary["run_directory"])
        event_time = summary["first_sustained_window"]["start_s"]
        captured = {}
        def capture(session, policy, preferred, now):
            command = original(session, policy, preferred, now)
            if abs(now-event_time) <= 1e-8:
                debug = session.local_policy_debug or {}
                raw = debug.get("raw_action")
                trace = []
                if raw is not None:
                    action = np.clip(np.asarray(raw, dtype=float), -1.0, 1.0)
                    linear = (action[0]+1.0)*.5*session.settings["max_linear_speed_m_s"]
                    angular = action[1]*session.settings["max_yaw_speed_rad_s"]
                    session.check_local_candidate(linear, angular, trace=trace)
                captured.update({"timestamp_s": now, "pose": list(session.pose),
                    "goal": None if session.goal is None else list(session.goal),
                    "path": [list(point) for point in session.plan.path],
                    "resolution_m": float(session.grid.resolution),
                    "x_min_m": float(session.grid.x_min), "y_min_m": float(session.grid.y_min),
                    "log_odds": np.asarray(session.grid.log_odds, dtype=np.float32).copy(),
                    "threshold": float(session.settings["occupied_log_odds_threshold"]),
                    "body_points": np.asarray(session.body_points, dtype=np.float32).copy(),
                    "guard_trace": trace})
            return command
        local_policy.guarded_policy_command = capture
        try:
            replay_result, _ = replay_navigation.replay(run_dir, until_s=event_time)
        finally:
            local_policy.guarded_policy_command = original
        if not captured:
            raise RuntimeError(f"failed to reconstruct event map for seed {seed} at {event_time}")
        image_path = OUT / f"seed_{seed}_first_refusal_map.png"
        _plot_map(seed, captured, image_path)
        snapshot_path = OUT / f"seed_{seed}_first_refusal_map.npz"
        np.savez_compressed(snapshot_path, log_odds=captured["log_odds"],
                            pose=np.asarray(captured["pose"]), goal=np.asarray(captured["goal"]),
                            path=np.asarray(captured["path"]), resolution_m=captured["resolution_m"],
                            origin_xy_m=np.asarray([captured["x_min_m"], captured["y_min_m"]]),
                            guard_trace_json=np.asarray(json.dumps(captured["guard_trace"])))
        outputs.append({"seed": seed, "timestamp_s": event_time, "replay_frames": replay_result["frames"],
                        "replay_mismatched_frames": replay_result["mismatched_frames"],
                        "map_png": str(image_path), "snapshot_npz": str(snapshot_path),
                        "predicted_pose_steps": len(captured["guard_trace"])})
    (OUT / "map_snapshot_reconstruction.json").write_text(json.dumps(outputs, indent=2), encoding="utf-8")
    return outputs


def main():
    global SUSTAINED_CYCLES, BEFORE_CYCLES, AFTER_CYCLES
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=list(SEEDS))
    parser.add_argument("--sustained-cycles", type=int, default=SUSTAINED_CYCLES,
                        help="minimum consecutive unsafe_occupied decisions (20 Hz default)")
    parser.add_argument("--before-cycles", type=int, default=BEFORE_CYCLES)
    parser.add_argument("--after-cycles", type=int, default=AFTER_CYCLES)
    parser.add_argument("--regenerate-maps", action="store_true",
                        help="replay only to each first sustained refusal and save event maps/footprint plots")
    args = parser.parse_args()
    if args.sustained_cycles < 1 or args.before_cycles < 0 or args.after_cycles < 0:
        parser.error("sustained cycles must be positive and context cycles non-negative")
    SUSTAINED_CYCLES, BEFORE_CYCLES, AFTER_CYCLES = args.sustained_cycles, args.before_cycles, args.after_cycles
    OUT.mkdir(parents=True, exist_ok=True)
    if args.regenerate_maps:
        print(json.dumps(regenerate_maps(), indent=2))
        return
    runs = _load_native_runs()
    all_diag, all_rows = [], {}
    for seed in args.seeds:
        diag, rows = _write_seed(seed, runs[seed])
        all_diag.append(diag); all_rows[seed] = rows
        print(f"seed {seed}: frames={len(rows)} replay={diag['deterministic_replay']['passed']} historical_match={diag['reconstruction_vs_historical_decisions']['matched']} reject={diag['rejection_counts']}")
    for seed in SEEDS:
        summary_path = OUT / f"seed_{seed}_summary.json"
        if seed not in args.seeds and summary_path.exists():
            all_diag.append(json.loads(summary_path.read_text(encoding="utf-8")))
            with (OUT / f"seed_{seed}.csv").open(newline="", encoding="utf-8-sig") as stream:
                all_rows[seed] = list(csv.DictReader(stream))
    # Dense open-loop comparison: the shared guard is applied to both raw
    # controller outputs at each same replayed observation.
    compared = []
    for seed, rows in all_rows.items():
        for row in rows:
            compared.append({"seed": seed, "timestamp_s": row["timestamp_s"], "pose_x_m": row["pose_x_m"],
                             "pose_y_m": row["pose_y_m"], "pose_yaw_rad": row["pose_yaw_rad"],
                             "goal_distance_m": row["goal_distance_m"], "path_hash": row["path_hash"],
                             "ppo_raw_action_v_norm": row["ppo_raw_action_v_norm"],
                             "ppo_raw_action_w_norm": row["ppo_raw_action_w_norm"],
                             "ppo_action_v_limit_m_s": row["ppo_action_v_limit_m_s"],
                             "ppo_action_w_limit_rad_s": row["ppo_action_w_limit_rad_s"],
                             "ppo_mapped_v_m_s": row["ppo_mapped_v_m_s"], "ppo_mapped_w_rad_s": row["ppo_mapped_w_rad_s"],
                             "ppo_guard_safe": row["ppo_guard_safe"], "ppo_guard_reason": row["ppo_guard_reason"],
                             "ppo_guard_v_m_s": row["ppo_guard_applied_v_m_s"], "ppo_guard_w_rad_s": row["ppo_guard_applied_w_rad_s"],
                             "sampling_raw_v_m_s": row["sampling_v_m_s"], "sampling_raw_w_rad_s": row["sampling_w_rad_s"],
                             "sampling_guard_safe": row["sampling_guard_safe"], "sampling_guard_reason": row["sampling_guard_reason"]})
    with (OUT / "action_comparison.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(compared[0]))
        writer.writeheader(); writer.writerows(compared)
    _plot_timeline(all_rows, OUT / "guard_timeline.png")
    all_diag.sort(key=lambda item: item["seed"])
    result = {
        "thresholds": {"sustained_cycles": SUSTAINED_CYCLES, "cycle_period_s": .05,
                       "context_before_cycles": BEFORE_CYCLES, "context_after_cycles": AFTER_CYCLES},
        "seeds": all_diag,
        "action_mapping": {"normalized_v": "(clip(a0,-1,1)+1)/2 * max_linear_speed; forward-only range [0,max]",
                           "normalized_w": "clip(a1,-1,1) * max_yaw_speed",
                           "observation_dimension": 2997, "encoder_channels": "3x30x30 grid, 4x72 scan history, 9 state values"},
        "training_inference_preprocessing": "verified shared LocalObservationEncoder implementation and deterministic predict path; the source snapshot differs only in inference preparation-error rejection and model-load warmup outside encode(); the training manifest declares fixed clipped scales and the action mappings match",
        "scope": "open-loop action comparison on identical replayed observation states; sampled controller actions do not imply counterfactual robot trajectories",
    }
    (OUT / "ppo_diagnostics.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({"seeds": [{"seed": x["seed"], "first_rejection": x["first_unsafe_occupied"],
                                  "first_sustained": x["first_sustained_window"],
                                  "history_match": x["reconstruction_vs_historical_decisions"]}
                                 for x in all_diag]}, indent=2))


def _plot_timeline(all_rows, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=False)
    for ax, (seed, rows) in zip(axes, all_rows.items()):
        ts = np.asarray([r["timestamp_s"] for r in rows])
        rejected = np.asarray([r["ppo_guard_reason"] == "unsafe_occupied" for r in rows], dtype=float)
        v = np.asarray([0 if r["executor_applied_v_m_s"] is None else r["executor_applied_v_m_s"] for r in rows])
        distance = np.asarray([np.nan if r["goal_distance_m"] is None else r["goal_distance_m"] for r in rows])
        ax.plot(ts, rejected, color="crimson", alpha=.7, label="unsafe_occupied")
        ax.plot(ts, v, color="navy", linewidth=.8, label="executor v (sampled)")
        ax.set_ylabel(f"seed {seed}\nreject / m/s"); ax.grid(True, alpha=.25)
        twin = ax.twinx(); twin.plot(ts, distance, color="darkgreen", linewidth=.7, alpha=.7, label="goal distance")
        twin.set_ylabel("goal distance (m)")
    axes[-1].set_xlabel("simulation time (s)")
    fig.suptitle("Recorded PPO guard, executor velocity and replayed goal distance")
    fig.tight_layout(); fig.savefig(output, dpi=160); plt.close(fig)


if __name__ == "__main__":
    main()
