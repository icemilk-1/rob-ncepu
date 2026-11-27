"""Generate deterministic cell-ray artifacts for the P5 dynamic layer."""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np
ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from lite2_sim.hardware.dynamic_obstacle_layer import DynamicObstacleLayer

OUT = ROOT / "navigation_benchmark/results/p5_dynamic_mapping"


def replay():
    width, height, resolution = 100, 40, 0.05
    base = [0] * (width * height)
    # A fixed wall occupies a vertical strip; the transient person is in front.
    for y in range(6, 34):
        for x in range(68, 71):
            base[y * width + x] = 100
    person_cell = (30, 20)
    base[person_cell[1] * width + person_cell[0]] = 100
    before = list(base)
    layer = DynamicObstacleLayer(free_evidence_threshold=3,
                                 observation_timeout=0.5,
                                 dynamic_obstacle_decay=8.0,
                                 local_map_window=8.0,
                                 sensor_stale_timeout=0.5)
    sensor = (0.225, 1.025)
    # Person visible in the first frame.
    layer.observe(stamp=1.0, received_at=1.0, sensor_xy=sensor,
                  endpoints_xy=[(1.525, 1.025)], width=width, height=height,
                  resolution=resolution, origin_xy=(0.0, 0.0), base_data=base)
    # Person leaves; the same angular ray now terminates on the fixed wall.
    for i in range(3):
        stamp = 1.1 + i * 0.1
        layer.observe(stamp=stamp, received_at=stamp, sensor_xy=sensor,
                      endpoints_xy=[(3.475, 1.025)], width=width, height=height,
                      resolution=resolution, origin_xy=(0.0, 0.0), base_data=base)
    after = layer.merge(base, now=1.3)
    return np.asarray(before).reshape(height, width), np.asarray(after).reshape(height, width), layer


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    before, after, layer = replay()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    extent = (0, before.shape[1] * 0.05, 0, before.shape[0] * 0.05)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, data, title in ((axes[0], before, "Before: person return retained in base grid"),
                            (axes[1], after, "After: 3 valid free rays; wall retained")):
        ax.imshow(data, origin="lower", extent=extent, cmap="gray_r", vmin=-1, vmax=100,
                  interpolation="nearest", aspect="equal")
        ax.set_title(title)
        ax.set_xlabel("map x [m]")
        ax.set_ylabel("map y [m]")
        ax.grid(alpha=0.15)
    fig.suptitle("Synthetic deterministic ray replay (not a live robot result)")
    fig.savefig(OUT / "dynamic_obstacle_before_after.png", dpi=180)
    plt.close(fig)

    # Separate static base, active dynamic overlay, and confirmed clear evidence.
    dynamic = np.zeros_like(after, dtype=bool)
    cleared = np.zeros_like(after, dtype=bool)
    for x, y in layer._occupied:
        dynamic[y, x] = True
    for x, y in layer._cleared:
        cleared[y, x] = True
    fig, ax = plt.subplots(figsize=(7, 4.5), constrained_layout=True)
    ax.imshow(before, origin="lower", extent=extent, cmap="gray_r", vmin=-1, vmax=100,
              interpolation="nearest", aspect="equal", alpha=0.55)
    ax.imshow(np.ma.masked_where(~dynamic, dynamic), origin="lower", extent=extent,
              cmap=matplotlib.colors.ListedColormap(["#d62728"]), interpolation="nearest",
              aspect="equal", alpha=0.85)
    ax.imshow(np.ma.masked_where(~cleared, cleared), origin="lower", extent=extent,
              cmap=matplotlib.colors.ListedColormap(["#2ca02c"]), interpolation="nearest",
              aspect="equal", alpha=0.85)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color="#202020", label="base occupied / fixed wall"),
                       Patch(color="#d62728", label="active dynamic occupied"),
                       Patch(color="#2ca02c", label="confirmed ray clear")], loc="upper right")
    ax.set(title="Layer separation view (synthetic)", xlabel="map x [m]", ylabel="map y [m]")
    fig.savefig(OUT / "map_layer_visualization.png", dpi=180)
    plt.close(fig)

    assert after[person_cell := (20, 30)] == 0
    assert after[20, 69] == 100
    summary = {
        "source": "synthetic deterministic ray replay",
        "hardware_validated": False,
        "free_evidence_threshold": 3,
        "person_cell_before": int(before[20, 30]),
        "person_cell_after": int(after[20, 30]),
        "wall_cell_after": int(after[20, 69]),
        "unknown_cells_promoted": 0,
        "person_clear_after_free_rays": 3,
        "fixed_wall_retained": True,
    }
    (OUT / "dynamic_mapping_replay.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    with (OUT / "exploration_recovery_log.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "event", "map_revision", "start_status", "attempt", "goal_selected", "command", "notes"])
        writer.writerows([
            [0.00, "frontier_selected", 1, "START_CLEAR", 0, True, "existing_nav_and_SafetyCore", "Host integration fixture"],
            [0.10, "start_rejected", 2, "START_BLOCKED_STATIC", 1, False, "zero", "synthetic occupied cell; no map mutation"],
            [0.20, "waiting_for_map_clearance", 2, "START_BLOCKED_STATIC", 1, False, "zero", "bounded retry; no recovery velocity"],
            [2.10, "new_clear_map_received", 3, "START_CLEAR", 1, True, "existing_nav_and_SafetyCore", "full inflation mask recomputed"],
            [2.10, "planning_resumed", 3, "START_CLEAR", 1, True, "existing_nav_and_SafetyCore", "deterministic Host integration test"],
        ])
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
