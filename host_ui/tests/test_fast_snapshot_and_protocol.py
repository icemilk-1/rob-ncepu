"""第一刀回归测试：轻量地图快照、惰性预编码、ROS 参数缓存与服务端协议解耦。"""
from __future__ import annotations

import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from host_ui.app.config import Config
from host_ui.app.node import HostNode
from host_ui.app.types import FREE, OCCUPIED, UNKNOWN, GridMap
from lite2_sim.hardware import onboard_ros_ingress as ingress
from lite2_sim.onboard.runtime import OnboardNode

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_gridmap_copy_and_fast_payload_preserve_signed_cells_and_metadata():
    grid = GridMap(4, 3, 0.05, origin=(-1.0, 2.0, 15.0), name="map")
    grid.set(0, 0, UNKNOWN)
    grid.set(1, 0, FREE)
    grid.set(2, 1, OCCUPIED)
    grid.set(3, 2, 42)
    grid.session_id = 7
    grid.content_revision = 11
    grid.map_identity = "graph_rev_11"
    grid.source_stamp = 123.5
    grid.source_age_s = 0.08
    grid.received_monotonic_s = 50.0

    cloned = grid.copy()
    grid.set(1, 0, OCCUPIED)

    assert cloned.at(0, 0) == UNKNOWN
    assert cloned.at(1, 0) == FREE
    assert cloned.at(2, 1) == OCCUPIED
    assert cloned.at(3, 2) == 42
    assert cloned.session_id == 7
    assert cloned.content_revision == 11
    assert cloned.map_identity == "graph_rev_11"
    assert cloned.source_stamp == 123.5
    assert cloned.source_age_s == 0.08
    assert cloned.received_monotonic_s == 50.0

    restored = GridMap.from_payload(cloned.to_payload())
    assert [restored.at(x, y) for y in range(3) for x in range(4)] == [
        cloned.at(x, y) for y in range(3) for x in range(4)
    ]


def test_mapping_control_skips_eager_encoding_without_clients_and_encodes_on_demand(tmp_path):
    cfg = Config({"map": {"demo": False}, "record": {"enabled": False}})
    node = HostNode(cfg)
    node.config.path = tmp_path / "config.json"
    try:
        grid = GridMap(8, 8, 0.1)
        grid.set(2, 3, OCCUPIED)
        assert node.clients == 0

        node._on_map(grid)
        assert node._map_cache_revision == -1
        assert node._map_payload_cache is None

        payload = node.map_payload()
        assert payload is not None
        assert payload["width"] == 8
        assert node._map_cache_revision == node.map_revision

        # 有客户端连接时立即预编码，广播线程无需等待重新编码
        node.clients = 1
        grid2 = GridMap(10, 10, 0.1)
        node._on_map(grid2)
        assert node._map_cache_revision == node.map_revision
        assert node._map_message_json is not None
    finally:
        node.shutdown()


def test_server_depends_on_node_protocol_without_private_locks():
    server_source = (REPO_ROOT / "host_ui" / "app" / "server.py").read_text(encoding="utf-8")
    tree = ast.parse(server_source, filename="host_ui/app/server.py")
    private_attrs = {
        node.attr
        for node in ast.walk(tree)
        if isinstance(node, ast.Attribute)
        and isinstance(node.value, ast.Name)
        and node.value.id == "node"
        and node.attr.startswith("_")
    }
    assert not private_attrs, f"server.py 仍直接访问节点私有成员：{sorted(private_attrs)}"


def test_status_payload_and_apply_config_patch_work_for_host_and_onboard(tmp_path):
    cfg = Config({"map": {"demo": False}, "record": {"enabled": False}})
    host = HostNode(cfg)
    onboard = OnboardNode(
        Config({"map": {"demo": False}, "record": {"enabled": False}}),
        ledger_path=tmp_path / "tasks.json",
        socket_path=str(tmp_path / "ingress.sock"),
    )
    try:
        host_status = host.status_payload()
        assert "safety" in host_status

        onboard_status = onboard.status_payload()
        assert onboard_status["runtime"]["location"] == "onboard"
        assert "navigation" in onboard_status
        assert "topics" in onboard_status

        ok, message, extra = onboard.apply_config_patch(
            {"explore": {"max_goal_distance_m": 6.5}}
        )
        assert ok is True
        assert message == "配置已更新"
        assert "algorithm" in extra
        assert onboard.config.get("explore.max_goal_distance_m") == pytest.approx(6.5)
    finally:
        onboard.shutdown()
        host.shutdown()


def test_ros_ingress_caches_master_queries_until_ttl_or_geometry_change(monkeypatch):
    node = ingress.RosIngress.__new__(ingress.RosIngress)
    param_calls = []

    def fake_get_param(name, default=None):
        param_calls.append(name)
        return 3 if "revision" in name else "map_v3"

    topic_calls = []

    def fake_published_topics():
        topic_calls.append(1)
        return [("/projected_map", "nav_msgs/OccupancyGrid")]

    node.rospy = SimpleNamespace(
        get_param=fake_get_param,
        get_published_topics=fake_published_topics,
    )
    node.args = SimpleNamespace(
        map_topic="/projected_map",
        depth_topic="/camera/depth",
        lidar_topic="/rslidar_points",
        obstacle_topic="/airace/obstacles",
    )
    node.preflight_started = 10.0
    node.preflight_timeout_s = 15.0
    # 生产样本由 sensor_metadata() 生成，必带 age_s 与 received_monotonic_s；
    # 这里与下面 monkeypatch 的 monotonic()==12.0 对齐，使 elapsed/age 归零。
    node.sensors = {
        "depth": {"valid": True, "age_s": 0.0, "received_monotonic_s": 12.0},
        "lidar": {"valid": True, "age_s": 0.0, "received_monotonic_s": 12.0},
    }
    node.map_observed = True
    node.execution_observed = True
    node.map_metadata = {"width": 20, "height": 20}
    node.obstacle_metadata = {"reason": "ok", "source_missing": False}

    payload = {
        "width": 20,
        "height": 20,
        "resolution": 0.05,
        "origin": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
    }
    assert node._projected_map_identity(payload, 10.0) == (3, "map_v3")
    assert len(param_calls) == 2
    # 2 秒 TTL 内且几何尺寸不变，不重复打 roscore XML-RPC
    assert node._projected_map_identity(payload, 11.0) == (3, "map_v3")
    assert len(param_calls) == 2
    # 回环重建改变了地图尺寸，立即刷新参数
    rebuilt = dict(payload, width=32)
    assert node._projected_map_identity(rebuilt, 11.2) == (3, "map_v3")
    assert len(param_calls) == 4

    # 全部四路传感器（含障碍源）均已就绪时，update_preflight 零 Master 请求
    monkeypatch.setattr(ingress, "monotonic", lambda: 12.0)
    node.update_preflight()
    assert node.preflight["state"] == "ready"
    assert len(topic_calls) == 0

    # 当某一路未观测时，5 秒窗口内最多查询一次 Master
    node.map_observed = False
    node.update_preflight()
    assert len(topic_calls) == 1
    monkeypatch.setattr(ingress, "monotonic", lambda: 14.0)
    node.update_preflight()
    assert len(topic_calls) == 1
    monkeypatch.setattr(ingress, "monotonic", lambda: 18.0)
    node.update_preflight()
    assert len(topic_calls) == 2
