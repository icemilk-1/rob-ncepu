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


def test_live_map_without_identity_gets_stable_fallback():
    """The live octomap sets no identity; a stable fallback must not look like a rebuild."""
    node = _node_with_map()
    node.map.map_identity = ""
    node.nav._state = "following"
    node.nav._message = "跟踪中"
    grown = GridMap(21, 21, 0.05, origin=(0.0, 0.0, 0.0), name="map")
    node._on_map(grown)
    assert node.map.map_identity == "projected_map"
    assert node.nav.state == "following"


def test_single_cell_growth_is_not_announced():
    node = _node_with_map()
    node.map.map_identity = "projected_map"

    def announced():
        return len([event for event in node.events.recent(50)
                    if event["code"] == "map_loaded"])

    before = announced()
    small = GridMap(21, 21, 0.05, origin=(0.0, 0.0, 0.0), name="map")
    attach_identity(small, map_identity="projected_map")
    node._on_map(small)
    assert announced() == before
    big = GridMap(40, 40, 0.05, origin=(0.0, 0.0, 0.0), name="map")
    attach_identity(big, map_identity="projected_map")
    node._on_map(big)
    assert announced() == before + 1
