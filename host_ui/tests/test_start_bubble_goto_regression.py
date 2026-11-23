"""首动起点气泡回归：11-18 真机地图快照 + 11-19 起点阻塞重建图。

11-19 真机 GOTO 被 ``shared_core:start_blocked`` 拒绝（证据见
``docs/acceptance/evidence/xavier_demo_20261119/``）。根因是部署配置
``explore.start_inflate_m=0`` 关闭了起点气泡，0.45 m 全局膨胀把机器人
脚下的起点格判死。本文件锁定：气泡关闭时复现拒绝、0.25 m 气泡只解除
起点区（全局膨胀不变）、部署配置必须保持 0 < start_inflate_m < nav.inflate_m。
"""
import json
from pathlib import Path

import pytest

from host_ui.app.config import Config
from host_ui.app.types import GridMap
from navigation_core.exploration_adapters import from_host_grid
from navigation_core.exploration_grid import plan_path as shared_plan

ROOT = Path(__file__).resolve().parents[2]
SNAPSHOT_1118 = ROOT / "navigation_benchmark/results/p6_nav_real/20261118/live_map_snapshot.json"
REPLAY_1119 = ROOT / "docs/acceptance/evidence/xavier_demo_20261119/start_block_replay_20261119.json"
POSE_1118 = (-0.004697965923696765, 0.001928235404193402)
GOAL_1118 = (0.4993444117374377, -0.0014750196451037837)
GOAL_1119 = (0.6246870280376433, 0.00458374096968428)
INFLATE = 0.45


def grid_1118():
    data = json.loads(SNAPSHOT_1118.read_text(encoding="utf-8"))["map"]
    return GridMap(data["width"], data["height"], data["resolution"], tuple(data["origin"]),
                   data=bytes(255 if value < 0 else value for value in data["data"]), name="map")


def grid_1119():
    replay = json.loads(REPLAY_1119.read_text(encoding="utf-8"))
    size = replay["map_size"]
    grid = GridMap(size["width"], size["height"], size["resolution"], tuple(size["origin"]),
                   data=bytes(size["width"] * size["height"]), name="map")
    for item in replay["blocking_cells"]:
        grid.set(*item["cell"], 255 if item["kind"] == "unknown" else 100)
    return grid, tuple(replay["pose"])


def plan(grid, pose, goal, bubble):
    return shared_plan(from_host_grid(grid), pose, goal, INFLATE,
                       diagnose_start=True, start_inflate_m=bubble)


def test_real_1118_snapshot_start_blocked_without_bubble():
    result = plan(grid_1118(), POSE_1118, GOAL_1118, 0.0)
    assert result["status"] == "start_blocked"
    assert result["start_diagnosis"]["inflation_sources"]
    assert result["start_diagnosis"]["diagnosis_code"].startswith("START_BLOCKED")


def test_real_1118_snapshot_bubble_unblocks_start_only():
    result = plan(grid_1118(), POSE_1118, GOAL_1118, 0.25)
    # 该次试跑的假想目标本身贴近未知区（P6_NAV_REAL_STATUS.md 记录：0.30 m
    # 全局膨胀时目标即 goal_blocked）。气泡只解除起点，不伪造一条会撞进
    # 未知区的路径，因此这里只断言"不再拒绝起点"。
    assert result["status"] != "start_blocked"


def test_real_1119_rebuild_reproduces_start_blocked():
    grid, pose = grid_1119()
    result = plan(grid, pose, GOAL_1119, 0.0)
    assert result["status"] == "start_blocked"
    assert set(result["start_diagnosis"]["inflation_sources"]) == {"occupied", "unknown"}


def test_real_1119_rebuild_bubble_finds_short_path():
    grid, pose = grid_1119()
    result = plan(grid, pose, GOAL_1119, 0.25)
    assert result["status"] == "path_found"
    assert list(result["path"][-1]) == pytest.approx(list(GOAL_1119))


def test_shared_plan_allows_unknown_goal_only_when_enabled():
    # 未知格不再记成障碍（2026-11-22 现场决定）：allow_unknown=False 时
    # 未知目标格照旧拒绝；True 时可通过已知空闲走廊抵达未知目标格。
    grid = GridMap(60, 20, 0.05, (0.0, 0.0, 0.0),
                   data=bytes([255]) * (60 * 20), name="map")
    for gx in range(10, 49):
        grid.set(gx, 10, 0)          # 已知空闲走廊
    grid.set(10, 10, 0)              # 起点格空闲
    pose = (0.55, 0.525)             # 格 (11,10)
    goal = (2.45, 0.525)             # 格 (49,10)，本身仍是未知
    core = from_host_grid(grid)
    blocked = shared_plan(core, pose, goal, 0.0, allow_unknown=False)
    assert blocked["status"] == "goal_blocked"
    allowed = shared_plan(core, pose, goal, 0.0, allow_unknown=True)
    assert allowed["status"] == "path_found"


def test_deployed_config_keeps_start_bubble_between_zero_and_global():
    config = Config.load(ROOT / "host_ui" / "config.json")
    bubble = config.get("explore.start_inflate_m")
    # 2026-11-22 现场: 站立时腿部遮挡的近场未知格可近至 0.158 m，0.25 气泡
    # 仍会判死起点；0.10 只忽略机身体内的格子（半宽 0.22–0.30 m）。
    assert bubble == pytest.approx(0.10)
    assert 0.0 < bubble < config.get("nav.inflate_m")


def test_deployed_config_treats_unknown_as_traversable():
    # 2026-11-22 现场操作员决定（教室空旷环境）：未知区按可通行处理，
    # 占用格与其膨胀仍然阻塞（与 Nav2 默认 costmap 语义一致）。
    config = Config.load(ROOT / "host_ui" / "config.json")
    assert config.get("nav.allow_unknown") is True