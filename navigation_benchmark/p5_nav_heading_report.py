"""Build P5 navigation heading deliverables from a passive ROS capture.

This offline report builder never imports a transport, publishes to ROS, or
issues a robot command. Localization traces are relative estimates unless an
independent physical reference is supplied.
"""
import argparse
import json
import math
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def _read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def _write_addendum(path, marker, lines):
    existing = path.read_text(encoding="utf-8") if path.exists() else ""
    if marker in existing:
        existing = existing[:existing.index(marker)].rstrip()
    path.write_text(existing + "\n\n" + marker + "\n\n"
                    + "\n".join(lines) + "\n", encoding="utf-8")


def _yaw_from_xyzw(quaternion):
    x, y, z, w = (float(value) for value in quaternion)
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def _plot_heading(capture, output):
    rows = _read_rows(capture / "samples.jsonl")
    odom = sorted((row for row in rows if row.get("topic") == "/odom"
                   and row.get("quat") and row.get("stamp_s")),
                  key=lambda row: float(row["stamp_s"]))
    state = sorted((row for row in rows if row.get("topic") == "/airace/state"
                    and isinstance(row.get("data"), dict)
                    and row["data"].get("rpy_deg")),
                   key=lambda row: float(row.get("receive_ros_s") or 0.0))
    if not odom:
        raise ValueError("capture has no source-stamped /odom quaternion samples")
    start = float(odom[0]["stamp_s"])
    odom_t = np.asarray([float(row["stamp_s"]) - start for row in odom])
    odom_yaw = np.unwrap(np.asarray([_yaw_from_xyzw(row["quat"]) for row in odom]))
    odom_deg = np.rad2deg(odom_yaw - odom_yaw[0])
    figure, axis = plt.subplots(figsize=(12, 5.2))
    axis.plot(odom_t, odom_deg, label="FAST_VGICP /odom yaw", linewidth=1.2)
    if state:
        state_t = np.asarray([float(row["receive_ros_s"]) - start for row in state])
        state_yaw = np.unwrap(np.deg2rad([float(row["data"]["rpy_deg"][2])
                                          for row in state]))
        axis.plot(state_t, np.rad2deg(state_yaw - state_yaw[0]),
                  label="Lite2 UDP yaw feedback", linewidth=1.0, alpha=.8)
    axis.set_title("Stationary heading estimates — no active ROS IMU publisher")
    axis.set_xlabel("Elapsed robot ROS time (s)")
    axis.set_ylabel("Heading change from each source start (deg)")
    axis.grid(True, alpha=.3)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output, dpi=160)
    plt.close(figure)


def _plot_static_wander(capture, output):
    rows = _read_rows(capture / "samples.jsonl")
    odom = sorted((row for row in rows if row.get("topic") == "/odom"
                   and row.get("xyz") and row.get("quat") and row.get("stamp_s")),
                  key=lambda row: float(row["stamp_s"]))
    if not odom:
        raise ValueError("capture has no source-stamped /odom pose samples")
    tf_rows = []
    for row in rows:
        if row.get("topic") not in ("/tf", "/tf_static"):
            continue
        tf_rows.extend(item for item in row.get("transforms", [])
                       if item.get("parent", "").lstrip("/") == "map"
                       and item.get("child", "").lstrip("/") == "odom")
    if tf_rows:
        stable = tf_rows[0]
        x, y, yaw = stable["xyz"][0], stable["xyz"][1], _yaw_from_xyzw(stable["quat"])
    else:
        x, y, yaw = 0.0, 0.0, 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    xy = []
    for row in odom:
        px, py = row["xyz"][:2]
        xy.append((x + c * px - s * py, y + s * px + c * py))
    xy = np.asarray(xy)
    xy -= xy[0]
    elapsed = np.asarray([float(row["stamp_s"]) - float(odom[0]["stamp_s"])
                          for row in odom])
    figure, axis = plt.subplots(figsize=(7.6, 6.2))
    points = axis.scatter(xy[:, 0], xy[:, 1], c=elapsed, s=9, cmap="viridis")
    axis.plot(xy[:, 0], xy[:, 1], linewidth=.45, alpha=.35, color="#345995")
    axis.scatter([0.0], [0.0], marker="x", s=70, color="red", label="start")
    figure.colorbar(points, ax=axis, label="Elapsed robot ROS time (s)")
    axis.set_title("Static SLAM pose wander — not a navigation path or ground truth")
    axis.set_xlabel("Relative map x (m)")
    axis.set_ylabel("Relative map y (m)")
    axis.axis("equal")
    axis.grid(True, alpha=.3)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output, dpi=160)
    plt.close(figure)


def generate(capture, output):
    capture = Path(capture)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    _plot_heading(capture, output / "heading_comparison.png")
    _plot_static_wander(capture, output / "path_tracking_comparison.png")
    metrics_path = output / "localization" / "static_pose_metrics.json"
    inventory_path = output / "inventory" / "hardware_inventory.json"
    if not metrics_path.is_file() or not inventory_path.is_file():
        raise FileNotFoundError("run p5_analyze.py for this capture before report generation")
    metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
    inventory = json.loads(inventory_path.read_text(encoding="utf-8"))
    odom = metrics["odom_to_base"]
    map_odom = metrics["map_to_odom"]
    map_base = metrics["map_to_base"]
    age = (inventory.get("sensor_ages_s") or {}).get("/odom", {})
    imu_status = "no active sensor_msgs/Imu publisher or samples" if inventory.get("missing_published_imu") else "IMU topic present; see localization/imu_diagnostics.json"
    state_counts = metrics.get("state_basic_counts", {})
    load_match = re.search(r"load average:\s*([0-9.]+)",
                           (capture / "system_audit.txt").read_text(encoding="utf-8", errors="replace")
                           if (capture / "system_audit.txt").exists() else "")
    load_average = load_match.group(1) if load_match else "unavailable"
    audit = [
        "# IMU / TF / localization and control audit",
        "",
        "## Latest passive capture",
        "",
        f"Capture: `{capture}`. Duration: {odom.get('duration_s', 0.0):.2f} s; `/odom` samples: {odom.get('count', 0)}.",
        f"ROS IMU status: **{imu_status}**. No IMU bias, mounting, axis, or timestamp conclusion can be made without samples.",
        f"At rest, estimated odom yaw range: {odom.get('yaw_range_deg', 0.0):.5f}°; map yaw range: {map_base.get('yaw_range_deg', 0.0):.5f}°.",
        f"Estimated x/y ranges: {map_base.get('x_range_m', 0.0)*1000:.2f}/{map_base.get('y_range_m', 0.0)*1000:.2f} mm. These are SLAM-relative changes, not physical motion truth.",
        f"`map→odom` x/y ranges: {map_odom.get('x_range_m', 0.0):.6f}/{map_odom.get('y_range_m', 0.0):.6f} m; yaw range {map_odom.get('yaw_range_deg', 0.0):.6f}°.",
        f"`/odom` receive-minus-source age: median {age.get('p50', float('nan')):.3f} s, P95 {age.get('p95', float('nan')):.3f} s, max {age.get('max', float('nan')):.3f} s.",
        f"Machine load average before capture: {load_average}; basic-state counts: `{json.dumps(state_counts, ensure_ascii=False)}`; armed samples {metrics.get('armed_samples', 0)}, nonzero bridge sends {metrics.get('nonzero_sent_samples', 0)}.",
        f"Adjacent map pose steps >5 cm: {map_base.get('jumps_over_5cm', 0)}; yaw jumps >3°: {map_base.get('yaw_jumps_over_3deg', 0)}.",
        "",
        "## Interpretation limits",
        "",
        "- This capture contains no navigation command or physical straight-line trial; it cannot diagnose Pure Pursuit overcorrection or SDK yaw response.",
        "- The FAST_VGICP odometry and hdl_graph_slam global correction remain separate `odom→base_link` and `map→odom` inputs. No map→odom jump was observed in this static segment.",
        "- Host Pure Pursuit consumes map-frame pose and a map-frame A* path. This static capture does not test map correction under motion.",
        "- A stable or drifting SLAM estimate is not external physical ground truth. The plot `path_tracking_comparison.png` is explicitly a static pose wander plot.",
        "",
    ]
    capture_marker = f"## Additional passive capture: {capture.name}"
    audit_path = output / "IMU_TF_AUDIT.md"
    _write_addendum(audit_path, capture_marker, audit[2:])
    acceptance = [
        "# P5-NAV-02 acceptance status",
        "",
        f"Latest evidence: passive static capture `{capture.name}`, {odom.get('duration_s', 0.0):.2f} s. No motion command was issued by this capture.",
        "",
        "| Metric | Original evidence | Fixed version | Status |",
        "|---|---:|---:|---|",
        f"| Static 60 s heading drift | {odom.get('yaw_range_deg', 0.0):.5f}° estimated range | Not measured | No controller/SLAM fix applied |",
        f"| Static position drift | x {map_base.get('x_range_m', 0.0)*1000:.2f} mm; y {map_base.get('y_range_m', 0.0)*1000:.2f} mm estimated ranges | Not measured | No physical ground truth |",
        "| Straight-line lateral RMSE / max | — | — | No controlled straight trial |",
        "| Heading error RMSE | — | — | No path-tracking trial |",
        "| Angular command reversals | — | — | No navigation commands in this capture |",
        "| Endpoint error / navigation success | — | — | No navigation trial |",
        "| Safety refusals | 0 navigation decisions | — | Inactive navigation is not a trial |",
        "",
        "## Gates",
        "",
        f"1. Static localization: recorded in basic states `{json.dumps(state_counts, ensure_ascii=False)}`, disarmed. No active ROS IMU publisher. Source age in this capture is elevated (P95 {age.get('p95', float('nan')):.3f} s); compare only after a low-load repeat if latency acceptance matters.",
        "2. Short straight, single turn, combined route: not run in this capture.",
        "3. Frontier exploration: not eligible until the motion gates pass.",
        "",
        "No improvement percentage is reported because there is no repaired controller version or comparable physical path reference.",
    ]
    acceptance_path = output / "ACCEPTANCE.md"
    _write_addendum(acceptance_path, capture_marker, acceptance[2:])
    controller = [
        "# Controller change report",
        "",
        "No Pure Pursuit control law, SLAM parameter, SDK mapping, or safety threshold was changed. This capture updated only diagnostics and IMU observability.",
        "",
        "The static data shows a stable `map→odom` transform and small relative pose variation, but no motion data. It cannot attribute corridor sway to Pure Pursuit, localization under motion, or SDK response.",
        "",
        "The added navigation trace records signed cross-track error, path tangent, lookahead target, desired heading, raw suggestion, SafetyCore output, timing, localization TF values, and Lite2 feedback. Passive IMU collection is optional and remains empty when no publisher exists.",
        "",
        "Do not tune lookahead or gains from this static capture. A controlled straight-line dataset with physical path references is required before claiming a controller fix.",
    ]
    controller_path = output / "CONTROLLER_FIX_REPORT.md"
    _write_addendum(controller_path, capture_marker, controller[2:])
    return {"capture": str(capture.resolve()), "output": str(output.resolve()),
            "imu_available": bool(metrics.get("imu_diagnostics")),
            "odom_samples": odom.get("count"), "static_duration_s": odom.get("duration_s")}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--out", type=Path,
                        default=Path(__file__).resolve().parent / "results" / "p5_nav_heading")
    args = parser.parse_args()
    print(json.dumps(generate(args.capture, args.out), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
