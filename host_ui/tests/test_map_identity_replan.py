"""Map identity correction should stop active navigation for replan."""
from host_ui.app.config import Config
from host_ui.app.map_identity import attach_identity
from host_ui.app.node import HostNode
from host_ui.app.types import GridMap


def _node_with_map():
    node = HostNode(Config({"map": {"demo": False}, "record": {"enabled": False}}))
    grid = GridMap(20, 20, 0.05, origin=(0.0, 0.0, 0.0), name="map")
    attach_identity(grid, content_revision=1, map_identity="kf-rebuild-1-aaa")
    node._on_map(grid)
    return node


def test_significant_rebuild_cancels_following_navigation():
    node = _node_with_map()
    node.nav._state = "following"
    node.nav._message = "跟踪中"
    updated = GridMap(20, 20, 0.05, origin=(0.25, 0.0, 0.0), name="map")
    attach_identity(updated, content_revision=2, map_identity="kf-rebuild-2-bbb")
    node._on_map(updated)
    assert node.nav.state == "cancelled"
    codes = [event["code"] for event in node.events.recent(20)]
    assert "map_correction_replan" in codes
    assert "nav_cancel" in codes


def test_ordinary_octomap_growth_does_not_cancel():
    node = _node_with_map()
    node.map.content_revision = 0
    node.map.map_identity = ""
    node.nav._state = "following"
    node.nav._message = "跟踪中"
    grown = GridMap(24, 24, 0.05, origin=(0.0, 0.0, 0.0), name="map")
    node._on_map(grown)
    assert node.nav.state == "following"
    codes = [event["code"] for event in node.events.recent(20)]
    assert "map_correction_replan" not in codes
