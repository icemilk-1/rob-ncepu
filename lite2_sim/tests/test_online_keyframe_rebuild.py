"""第二、三刀回归测试：FastSLAM 条件关键帧在线重建 P(m | x_1:t) 与机载回环无缝重规划。"""
from __future__ import annotations

import ast
import math
import struct
import time
from pathlib import Path
from types import SimpleNamespace

from host_ui.app.config import Config
from host_ui.app.map_identity import attach_identity
from host_ui.app.types import FREE, OCCUPIED, GridMap
from lite2_sim.hardware import keyframe_occupancy_rebuild as kf_mod
from lite2_sim.hardware import online_keyframe_rebuild_node as online_mod
from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport

REPO_ROOT = Path(__file__).resolve().parents[2]


def _make_fake_pointcloud2(points_xyz):
    fields = [
        SimpleNamespace(name="x", offset=0, datatype=7),
        SimpleNamespace(name="y", offset=4, datatype=7),
        SimpleNamespace(name="z", offset=8, datatype=7),
    ]
    packer = struct.Struct("<fff")
    buf = bytearray()
    for x, y, z in points_xyz:
        buf.extend(packer.pack(float(x), float(y), float(z)))
    return SimpleNamespace(
        fields=fields,
        point_step=12,
        width=len(points_xyz),
        height=1,
        is_bigendian=False,
        data=bytes(buf),
    )


def test_python27_compatible_ast_for_keyframe_rebuild_modules():
    for rel in (
        "lite2_sim/hardware/keyframe_occupancy_rebuild.py",
        "lite2_sim/hardware/online_keyframe_rebuild_node.py",
    ):
        src = (REPO_ROOT / rel).read_text(encoding="utf-8")
        tree = ast.parse(src, filename=rel)
        py3_only = [
            type(n).__name__
            for n in ast.walk(tree)
            if isinstance(n, (ast.JoinedStr, ast.AnnAssign, ast.NamedExpr, ast.AsyncFunctionDef))
            or (
                isinstance(n, ast.FunctionDef)
                and (
                    n.returns
                    or n.args.kwonlyargs
                    or any(a.annotation for a in n.args.args)
                )
            )
        ]
        assert not py3_only, f"{rel} 含有不兼容 ROS Melodic Python 2.7 的语法：{py3_only}"


def test_pointcloud2_unpack_and_scan_compaction():
    raw_pts = [
        (1.01, 0.01, 0.30),
        (1.02, 0.02, 0.35),  # 落入同一 5cm 栅格，压缩去重
        (0.50, 0.00, 0.02),  # 低于 min_z 地面滤除
        (2.00, 0.50, 0.50),
    ]
    msg = _make_fake_pointcloud2(raw_pts)
    unpacked = online_mod.extract_xyz_from_pointcloud2(msg)
    assert len(unpacked) == 4
    compact = online_mod.downsample_body_points(
        unpacked, cell_m=0.05, min_z=0.15, max_z=1.5, max_range=12.0
    )
    assert len(compact) == 2


def test_online_rebuilder_eliminates_loop_closure_ghost_wall():
    rebuilder = online_mod.OnlineKeyframeRebuilder(
        resolution=0.05,
        max_range=8.0,
        obstacle_min_above_m=0.15,
        obstacle_max_above_m=1.5,
        max_keyframes=50,
        keyframe_delta_trans=0.20,
        keyframe_delta_angle=0.20,
        rebuild_trans_thresh_m=0.15,
        rebuild_yaw_thresh_rad=math.radians(5.0),
        min_rebuild_interval_s=2.0,
        sensor_origin=(0.0, 0.0, 0.0),
    )

    # 关键帧 1：里程计原点，前方 x=1.5m 有一面墙
    assert rebuilder.observe_scan(1.0, (0.0, 0.0, 0.0), [(1.5, 0.0, 0.4)]) is True
    # 关键帧内微小抖动不重复插入
    assert rebuilder.observe_scan(1.1, (0.05, 0.0, 0.02), [(1.45, 0.0, 0.4)]) is False
    # 关键帧 2：前进 0.5m，同一面物理墙在机体系 x=1.0m
    assert rebuilder.observe_scan(2.0, (0.5, 0.0, 0.0), [(1.0, 0.0, 0.4)]) is True
    assert rebuilder.keyframe_count == 2

    # 初次强制构建：墙在世界坐标 (1.5, 0.0)
    grid1 = rebuilder.maybe_rebuild(2.0, force=True)
    assert grid1 is not None
    assert grid1.content_revision == 1
    gx_old, gy_old = grid1.index(1.5, 0.0)
    assert grid1.get_cell(gx_old, gy_old) == 2

    # 微小 map->odom 抖动（2cm）不触发重建
    assert rebuilder.observe_correction(0.02, 0.0, 0.0, 3.0) is False
    assert rebuilder.maybe_rebuild(6.0) is None

    # 发生显著回环校正：map->odom 沿 +y 修正 +0.40m
    assert rebuilder.observe_correction(0.0, 0.40, 0.0, 6.0) is True
    # 冷却期内（<2.0s）不抢占 CPU
    assert rebuilder.maybe_rebuild(3.0) is None
    # 冷却期满后后台原子重投影：墙整体迁往 (1.5, +0.40)，旧位姿不留双影墙
    grid2 = rebuilder.maybe_rebuild(6.5)
    assert grid2 is not None
    assert grid2.content_revision == 2
    assert grid2.map_identity.startswith("kf-rebuild-2-")
    gx_new, gy_new = grid2.index(1.5, 0.40)
    assert grid2.get_cell(gx_new, gy_new) == 2
    old_idx = grid2.index(1.5, 0.0)
    if old_idx is not None:
        assert grid2.get_cell(*old_idx) != 2

    int8_data = grid2.to_occupancy_int8()
    assert len(int8_data) == grid2.width * grid2.height
    assert 100 in int8_data and 0 in int8_data


def test_max_keyframes_evicts_oldest_deterministically():
    builder = kf_mod.KeyframeMapBuilder(resolution=0.1, max_range=5.0, max_keyframes=2)
    for idx in (1, 2, 3):
        builder.upsert(
            kf_mod.Keyframe(
                keyframe_id=idx,
                stamp=float(idx),
                cloud_frame="base_link",
                sensor_origin=(0.0, 0.0, 0.0),
                cloud=[(1.0, 0.0, 0.3)],
                optimized_pose=(float(idx), 0.0, 0.0),
            )
        )
    ids = [row["id"] for row in builder.export_keyframes()]
    assert ids == [2, 3]


def _feed_valid_onboard_inputs(node: OnboardNode, grid: GridMap, now_mono: float, seq_start: int = 1):
    # 直接通过公开 transport.ingest 驱动状态/定位/传感器/地图健康
    node.transport._connected = True
    base_wall = 1000.0
    envelopes = [
        (
            "state",
            {
                "received": now_mono,
                "basic": 6,
                "gait": 1,
                "motion": 1,
                "position": [0.0, 0.0, 0.0],
                "rpy_deg": [0.0, 0.0, 0.0],
                "velocity_body": [0.0, 0.0, 0.0],
                "velocity_world": [0.0, 0.0, 0.0],
                "joystick": [0.0, 0.0, 0.0],
                "goal_velocity": [0.0, 0.0, 0.0],
                "battery_percent": 80.0,
            },
        ),
        (
            "execution",
            {
                "received_monotonic_s": now_mono,
                "command_source": "onboard_local",
                "control": {"armed": True, "mode_confirmed": True},
                "obstacle_guard": {"calibrated": True, "source_missing": False, "reason": "ok"},
            },
        ),
        (
            "localization",
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_deg": 0.0,
                "frame": "map",
                "valid": True,
                "exact_tf": True,
                "age_s": 0.02,
                "received_monotonic_s": now_mono,
                "map_correction_valid": True,
                "map_correction_age_s": 0.1,
                "source_stamp_s": base_wall,
            },
        ),
        (
            "sensors",
            {
                "lidar": {"valid": True, "age_s": 0.02, "received_monotonic_s": now_mono},
                "depth": {"valid": True, "age_s": 0.02, "received_monotonic_s": now_mono},
            },
        ),
    ]
    seq = seq_start
    for kind, data in envelopes:
        node.transport.ingest(
            {
                "schema": "lite2-onboard-ipc-v1",
                "type": kind,
                "data": data,
                "sequence": seq,
                "received_monotonic_s": now_mono,
            }
        )
        seq += 1
    payload = grid.to_payload()
    payload.update(source_stamp_s=base_wall, age_s=0.05, received_monotonic_s=now_mono)
    node.transport._data["map"] = payload
    node._on_map(grid)
    return seq


def test_onboard_goto_survives_keyframe_rebuild_and_automatically_replans(tmp_path):
    cfg = Config(
        {
            "map": {"demo": False},
            "record": {"enabled": False},
            "first_motion": {"enabled": False},
            "explore": {"start_inflate_m": 0.0, "start_exit_m": 0.0},
            "nav": {"inflate_m": 0.10},
        }
    )
    node = OnboardNode(
        cfg,
        ledger_path=tmp_path / "tasks.json",
        socket_path=str(tmp_path / "ingress.sock"),
    )
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.link_kind = "onboard"
    try:
        node.set_operator(1)
        now = time.monotonic()

        grid1 = GridMap(60, 60, 0.1, origin=(-3.0, -3.0, 0.0), name="map")
        for gy in range(60):
            for gx in range(60):
                grid1.set(gx, gy, FREE)
        attach_identity(grid1, content_revision=1, map_identity="kf-rebuild-1-init")
        seq = _feed_valid_onboard_inputs(node, grid1, now, seq_start=1)

        res = node.submit_task(
            {"command": "GOTO", "task_id": "t-goto-1", "command_id": "c-1", "x": 1.2, "y": 0.0}
        )
        assert res["ok"] is True
        assert node.ledger.task()["state"] == "running"
        assert node.nav.state in ("following", "aligning")

        # 回环重建发布新版本地图（origin 偏移 0.25m）：
        # 1) on_map 立即停掉旧路径并发 map_correction_replan，但不得将 GOTO 任务判为 cancelled/failed！
        grid2 = GridMap(60, 60, 0.1, origin=(-2.75, -3.0, 0.0), name="map")
        for gy in range(60):
            for gx in range(60):
                grid2.set(gx, gy, FREE)
        attach_identity(grid2, content_revision=2, map_identity="kf-rebuild-2-loop")
        now2 = time.monotonic()
        node.note_operator_activity()
        _feed_valid_onboard_inputs(node, grid2, now2, seq_start=seq)

        assert node.ledger.task()["state"] == "running"
        assert node.nav.state == "cancelled"

        # 2) 下一拍 tick 自动在校正后的新地图上重规划并恢复跟踪
        node.tick(now2)
        assert node.ledger.task()["state"] == "running"
        assert node.nav.state in ("following", "aligning")
        codes = [ev["code"] for ev in node.events.recent(30)]
        assert "map_correction_replan" in codes
        assert "map_correction_replanned" in codes

        # 3) 若另一次回环重建后目标点变成障碍物，则下一拍 fail-closed 终止任务
        grid3 = GridMap(60, 60, 0.1, origin=(-2.50, -3.0, 0.0), name="map")
        for gy in range(60):
            for gx in range(60):
                grid3.set(gx, gy, OCCUPIED)
        attach_identity(grid3, content_revision=3, map_identity="kf-rebuild-3-blocked")
        now3 = time.monotonic()
        node.note_operator_activity()
        _feed_valid_onboard_inputs(node, grid3, now3, seq_start=seq + 10)
        node.tick(now3)
        assert node.ledger.task() is None
        assert node.ledger.task("t-goto-1")["state"] == "failed"
    finally:
        node.shutdown()


def test_onboard_start_exploration_survives_keyframe_rebuild_without_cancelling_mission(tmp_path):
    cfg = Config(
        {
            "map": {"demo": False},
            "record": {"enabled": False},
            "first_motion": {"enabled": False},
            "explore": {"start_inflate_m": 0.0, "start_exit_m": 0.0},
        }
    )
    node = OnboardNode(
        cfg,
        ledger_path=tmp_path / "tasks.json",
        socket_path=str(tmp_path / "ingress.sock"),
    )
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")}, node._callbacks)
    node.link_kind = "onboard"
    try:
        node.set_operator(1)
        now = time.monotonic()
        grid1 = GridMap(60, 60, 0.1, origin=(-3.0, -3.0, 0.0), name="map")
        for gy in range(20, 40):
            for gx in range(20, 45):
                grid1.set(gx, gy, FREE)
        attach_identity(grid1, content_revision=1, map_identity="kf-rebuild-1-exp")
        seq = _feed_valid_onboard_inputs(node, grid1, now, seq_start=1)

        res = node.submit_task({"command": "START", "task_id": "t-exp-1", "command_id": "c-exp-1"})
        assert res["ok"] is True
        node.tick(now)
        assert node.ledger.task("t-exp-1")["state"] == "running"

        # 强制构造回环重建（origin 平移 0.30m）且当前正在跟踪前沿
        node.nav._state = "following"
        grid2 = GridMap(60, 60, 0.1, origin=(-2.70, -3.0, 0.0), name="map")
        for gy in range(20, 40):
            for gx in range(20, 45):
                grid2.set(gx, gy, FREE)
        attach_identity(grid2, content_revision=2, map_identity="kf-rebuild-2-exp")
        now2 = time.monotonic()
        node.note_operator_activity()
        _feed_valid_onboard_inputs(node, grid2, now2, seq_start=seq + 5)

        # 旧缺陷会把整个 START 任务误置为 cancelled 终态；修复后任务保持 running 并在新图继续探索
        assert node.ledger.task("t-exp-1")["state"] == "running"
        assert node.exploration_state["state"] == "active"
    finally:
        node.shutdown()


def test_hdl_snapshot_uses_each_graph_pose_and_its_own_cloud(tmp_path):
    for index, x in enumerate((0.0, 2.0)):
        frame = tmp_path / ("%06d" % index)
        frame.mkdir()
        (frame / "data").write_text(
            "stamp %d 250000000\nestimate\n1 0 0 %s\n0 1 0 0\n0 0 1 0\n0 0 0 1\nid %d\n"
            % (10 + index, x, index), encoding="ascii")
        (frame / "cloud.pcd").write_bytes(
            b"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            b"POINTS 1\nDATA binary\n" + struct.pack("<ffff", 1.0, 0.0, 0.2, 7.0))
    builder = kf_mod.KeyframeMapBuilder(resolution=0.1)
    grid = online_mod.rebuild_graph_snapshot(str(tmp_path), builder, (0.0, 0.0, 0.0), 1)
    rows = builder.export_keyframes()
    assert [(row["stamp"], row["optimized_pose"][0]) for row in rows] == [(10.25, 0.0), (11.25, 2.0)]
    assert grid.to_occupancy_int8().count(100) == 2


def test_roslaunch_remapping_reaches_ros_node(monkeypatch):
    import sys

    launched = []
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace(
        myargv=lambda argv: [arg for arg in argv if ":=" not in arg]))
    monkeypatch.setattr(online_mod, "run_ros_node", lambda: launched.append(True))
    assert online_mod.main(["__name:=online_keyframe_rebuild", "__log:=/tmp/node.log"]) == 0
    assert launched == [True]
