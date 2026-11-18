"""Map packages preserve ROS row order, occupancy values and atomic visibility."""
import hashlib
import json
import math
from pathlib import Path

import pytest

import host_ui.app.mapstore as mapstore
import host_ui.app.node as node_module
from host_ui.app.config import Config
from host_ui.app.mapstore import load_map_file, save_map_bundle
from host_ui.app.node import HostNode
from host_ui.app.types import GridMap


def probability_grid():
    return GridMap(4, 2, 0.05, (-1.2, 3.4, 37.0),
                   data=bytes([0, 1, 49, 50, 65, 99, 100, 255]),
                   name='lab #1 "east"')


def test_bundle_json_and_raw_ros_map_roundtrip_all_probabilities(tmp_path):
    grid = probability_grid()
    target = tmp_path / "room"
    returned = save_map_bundle(grid, target, {
        "source_stamp": 1234.5, "map_session": 7,
        "source_frame": grid.name, "host_ui_version": "test",
    })
    assert returned == target / "map.json"
    assert {p.name for p in target.iterdir()} == {
        "map.json", "map.yaml", "map.pgm", "manifest.json"}
    for path in (returned, target / "map.yaml", target / "map.pgm"):
        restored = load_map_file(path)
        assert restored.data == grid.data
        assert restored.origin == pytest.approx(grid.origin)
        assert restored.resolution == grid.resolution
        assert restored.name == grid.name
    manifest = json.loads((target / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["format"] == "occupancy_grid_2d"
    assert manifest["provenance"]["source_stamp"] == 1234.5
    assert manifest["provenance"]["map_session"] == 7
    for name, properties in manifest["files"].items():
        data = (target / name).read_bytes()
        assert properties["bytes"] == len(data)
        assert properties["sha256"] == hashlib.sha256(data).hexdigest()


def test_ros_pgm_uses_top_row_first_and_yaml_origin_radians(tmp_path):
    grid = probability_grid()
    save_map_bundle(grid, tmp_path / "room")
    width, height, maximum, pixels = mapstore._decode_pnm(
        (tmp_path / "room/map.pgm").read_bytes())
    assert (width, height, maximum) == (4, 2, 255)
    assert pixels == [65, 99, 100, 255, 0, 1, 49, 50]
    fields = mapstore._parse_ros_map_yaml(
        (tmp_path / "room/map.yaml").read_text(encoding="utf-8"), "test")
    assert fields["mode"] == "raw"
    assert fields["negate"] is False
    assert fields["origin"][2] == pytest.approx(math.radians(37))


def test_partial_write_never_publishes_bundle(tmp_path, monkeypatch):
    target = tmp_path / "room"
    synced = []

    def disk_failure(descriptor):
        synced.append(descriptor)
        if len(synced) == 3:
            raise OSError("disk full")

    monkeypatch.setattr(mapstore.os, "fsync", disk_failure)
    with pytest.raises(OSError, match="disk full"):
        save_map_bundle(probability_grid(), target)
    assert len(synced) == 3
    assert not target.exists()
    assert list(tmp_path.iterdir()) == []


def test_existing_bundle_is_preserved(tmp_path):
    target = tmp_path / "room"
    save_map_bundle(probability_grid(), target)
    original = {p.name: p.read_bytes() for p in target.iterdir()}
    with pytest.raises(FileExistsError):
        save_map_bundle(GridMap(1, 1, 1, data=b"\x00"), target)
    assert {p.name: p.read_bytes() for p in target.iterdir()} == original


def test_saved_bundle_is_listed_without_metadata_as_a_map(tmp_path, monkeypatch):
    from fastapi.testclient import TestClient
    from host_ui.app import server
    from host_ui.app.config import Config

    save_map_bundle(probability_grid(), tmp_path / "room")
    monkeypatch.setattr(server, "MAPS_DIR", tmp_path)
    app = server.create_app(Config({"record": {"enabled": False}}), auto_connect=False)
    with TestClient(app) as client:
        maps = client.get("/api/maps").json()["maps"]
    assert {Path(item["path"]).name for item in maps} == {"map.yaml", "map.json"}


def test_normal_save_entry_captures_source_identity_and_keeps_return_path(tmp_path, monkeypatch):
    monkeypatch.setattr(node_module, "REPO_ROOT", tmp_path)
    node = HostNode(Config({"map": {"demo": False}, "record": {"enabled": False}}))
    node.map = probability_grid()
    node.map.source_stamp = 200.25
    node.map.session_id = 9
    node.map_revision = 13
    ok, path = node.save_map()
    assert ok
    assert Path(path).name == "map.json"
    metadata = json.loads(Path(path).with_name("manifest.json").read_text(encoding="utf-8"))
    assert metadata["provenance"]["map_session"] == 9
    assert metadata["provenance"]["source_stamp"] == 200.25
    assert metadata["provenance"]["source_frame"] == node.map.name
    assert metadata["provenance"]["map_revision"] == 13
    assert metadata["provenance"]["host_ui_version"] == node.version
    previous = node._saved_map
    def disk_full(descriptor):
        raise OSError("full")

    monkeypatch.setattr(mapstore.os, "fsync", disk_full)
    ok, message = node.save_map()
    assert not ok
    assert "地图保存失败" in message
    assert node._saved_map == previous
