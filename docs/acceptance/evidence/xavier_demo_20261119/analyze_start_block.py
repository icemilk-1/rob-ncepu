"""Reproduce the real-robot start_blocked diagnosis from saved evidence.

Read-only: loads a saved map snapshot and the GOTO receipt, recomputes the
navigator's hard-inflation criterion, and writes JSON/Markdown reports next to
the evidence. Does not import ROS, connect to a robot, or modify the map.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys

ROOT = Path(r"F:\airace_clean")
sys.path.insert(0, str(ROOT))

from host_ui.app.types import GridMap  # noqa: E402
from host_ui.tools.diagnose_navigation_map import diagnose_grid  # noqa: E402

SNAP = ROOT / "navigation_benchmark/results/p6_nav_real/20261118/live_map_snapshot.json"
GOTO = ROOT / "tmp_test/xavier_demo_20261119/goto.json"
OUT = ROOT / "tmp_test/xavier_demo_20261119"


def load_snapshot(path: Path) -> tuple[GridMap, tuple[float, float, float]]:
    snap = json.loads(path.read_text(encoding="utf-8"))
    raw = snap["map"]
    data = bytes((int(value) & 0xFF) for value in raw["data"])
    grid = GridMap(int(raw["width"]), int(raw["height"]), float(raw["resolution"]),
                   tuple(raw["origin"]), data=data, name=str(raw.get("frame", "map")))
    grid.source_stamp = float(raw.get("stamp") or 0.0)
    pose = tuple(float(value) for value in snap["cloud"]["pose"])
    return grid, pose


def summary(report: dict) -> dict:
    start = report["start"]
    nearest = report["nearest"]
    return {
        "inflate_m": report["planning"]["inflate_m"],
        "map": {"width": report["map"]["width"], "height": report["map"]["height"],
                "origin": report["map"]["origin"], "resolution": report["map"]["resolution"],
                "cells": report["map"]["cells"], "cell_counts": report["map"]["cell_counts"]},
        "pose": report["pose"],
        "start": start,
        "nearest": nearest,
        "connectivity": report["connectivity"],
    }


def cell_center(origin, resolution, cell):
    return (origin[0] + (cell[0] + 0.5) * resolution,
            origin[1] + (cell[1] + 0.5) * resolution)


def replay_20261119_receipt(receipt_path: Path) -> dict:
    """Derive the blocking set from the recorded cells using the navigator rule.

    The original 352x143 grid was not saved; the receipt records every non-free
    cell near the start with both pose-based and grid-centre distances. The
    navigator blocks on grid-centre distance, so this set is exact for the
    recorded revision, not an estimate.
    """
    receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    diagnosis = receipt["reply"]["start_diagnosis"]
    start = diagnosis["cell"]
    origin = diagnosis["origin"]
    resolution = diagnosis["resolution"]
    radius = float(diagnosis["inflation_radius_m"])
    start_center = cell_center(origin, resolution, start)
    cells = []
    for kind in ("occupied", "unknown"):
        for item in diagnosis["nearby_sources"][kind]:
            center = cell_center(origin, resolution, item["cell"])
            distance = math.dist(center, start_center)
            cells.append({
                "kind": kind,
                "cell": item["cell"],
                "value": None,
                "world_center_m": [round(center[0], 6), round(center[1], 6)],
                "grid_center_distance_m": round(distance, 6),
                "recorded_grid_center_distance_m": item.get("grid_center_distance_m"),
                "within_inflation": distance <= radius + 1e-9,
                "bearing_from_start_deg": round(math.degrees(math.atan2(
                    center[1] - start_center[1], center[0] - start_center[0])), 2),
            })
    cells.sort(key=lambda item: item["grid_center_distance_m"])
    return {
        "source": str(receipt_path),
        "map_identity": diagnosis.get("map_identity"),
        "map_data_sha256": diagnosis.get("map_data_sha256"),
        "map_size": {"width": 352, "height": 143,
                     "origin": origin, "resolution": resolution},
        "start_cell": start,
        "start_raw_value": diagnosis.get("raw_value"),
        "pose": diagnosis.get("pose"),
        "inflation_radius_m": radius,
        "diagnosis_code": diagnosis.get("diagnosis_code"),
        "blocking_cells": [item for item in cells if item["within_inflation"]],
        "nearby_cells": cells,
        "note": ("The 352x143 grid was not saved; blocking cells are derived from the "
                 "receipt's recorded cell centres, which are exactly what the navigator's "
                 "grid-centre inflation test uses."),
    }


def main() -> int:
    grid, pose = load_snapshot(SNAP)
    generated = {}
    for inflate in (0.45, 0.30):
        report = diagnose_grid(grid, pose, inflate)
        generated[f"{inflate:.2f}"] = report
        path = OUT / f"repro_live_map_20261118_inflate_{inflate:.2f}.json"
        path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                        encoding="utf-8")
        print(f"inflate={inflate:.2f} start={report['start']['reason']} "
              f"blocked={report['start']['blocked']} "
              f"sources={report['start']['inflation_source_count']} "
              f"reachable={report['connectivity']['reachable_known_free_cells']}")

    cross_check = {
        "saved_diagnosis": str(ROOT / "navigation_benchmark/results/p6_nav_real/20261118/live_map_diagnosis.json"),
        "reproduced_start": generated["0.45"]["start"],
        "saved_start": json.loads((ROOT / "navigation_benchmark/results/p6_nav_real/20261118/"
                                  "live_map_diagnosis.json").read_text(encoding="utf-8"))["start"],
    }
    cross_check["matches"] = cross_check["reproduced_start"] == cross_check["saved_start"]

    replay = replay_20261119_receipt(GOTO)
    (OUT / "start_block_replay_20261119.json").write_text(
        json.dumps(replay, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"receipt blocking cells: {len(replay['blocking_cells'])}")
    for item in replay["blocking_cells"]:
        print(f"  {item['kind']:8s} cell={item['cell']} grid_distance={item['grid_center_distance_m']:.4f} "
              f"bearing={item['bearing_from_start_deg']:.1f}")

    lines = [
        "# start_blocked 复现与阻挡格定位（2026-11-19 证据）",
        "",
        f"- 11-18 完整地图快照：`{SNAP.relative_to(ROOT)}`",
        f"- 11-19 GOTO 回执：`{GOTO.relative_to(ROOT)}`",
        "",
        "## 1. 方法校验（有完整网格）",
        "",
        f"- 地图 {grid.width}x{grid.height}，分辨率 {grid.resolution:.4f} m，"
        f"占据 {generated['0.45']['map']['cell_counts']}",
        f"- 0.45 m：`{generated['0.45']['start']['reason']}`，阻挡源 "
        f"{generated['0.45']['start']['inflation_source_count']} 个",
        f"- 0.30 m：`{generated['0.30']['start']['reason']}`，阻挡源 "
        f"{generated['0.30']['start']['inflation_source_count']} 个",
        f"- 与仓库里已有的 `live_map_diagnosis.json` 起点结论一致：**{cross_check['matches']}**",
        "",
        "## 2. 11-19 回执还原的阻挡格（0.45 m）",
        "",
        f"- 起点格 `{replay['start_cell']}`，原始值 `{replay['start_raw_value']}`（自由）",
        f"- 判据：栅格中心距 ≤ {replay['inflation_radius_m']:.2f} m",
        f"- 阻挡格共 **{len(replay['blocking_cells'])}** 个",
        "",
        "| 类型 | 栅格 | 栅格中心距 (m) | 方位（地图系，从起点） |",
        "|---|---|---:|---:|",
    ]
    for item in replay["blocking_cells"]:
        lines.append(f"| {item['kind']} | {item['cell']} | {item['grid_center_distance_m']:.4f} | "
                     f"{item['bearing_from_start_deg']:.1f}° |")
    lines += [
        "",
        "> 注意：回执里的 `nearby_sources` 按**位姿到格心**的距离排序，而导航器用**栅格中心到栅格中心**判定。"
        "两者相差最多约 7 cm（一个栅格对角线），所以不能用 `center_distance_m` 直接筛 0.45 m。",
        "",
        "## 3. 结论",
        "",
        "- 起点栅格本身自由，不是 `start_occupied`；是 0.45 m 硬膨胀把相邻未知/占据格算进来。",
        "- 11-18 快照上，0.30 m 可让起点通过（阻挡源 0 个），说明该处卡点对膨胀半径敏感。",
        "- 11-19 那次没有保存 352x143 网格，只有回执；上表是依回执的格心坐标精确还原，不是猜测。",
        "- 若要实机继续，优先补全未知区（多观察几帧）或单独评估膨胀半径，而不是只调一个数字。",
    ]
    (OUT / "START_BLOCK_ANALYSIS_20261119.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("wrote", OUT / "START_BLOCK_ANALYSIS_20261119.md")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())