"""Offline diagnostics must retain obstacles and explain planner connectivity."""
import json
import math

import pytest

from host_ui.app.mapstore import save_map_payload
from host_ui.app.types import GridMap
from host_ui.tools.diagnose_navigation_map import diagnose_file, diagnose_grid, main


def open_grid(width=7, height=7, origin=(0.0, 0.0, 0.0)):
    return GridMap(width, height, 1.0, origin=origin, data=bytes(width * height))


def test_occupied_start_is_reported_without_self_clearing():
    grid = open_grid()
    grid.set(3, 3, 100)
    before = grid.to_payload()
    report = diagnose_grid(grid, (3.5, 3.5, 0.0), 0.3)
    assert grid.to_payload() == before
    assert report["start"]["blocked"]
    assert report["start"]["reason"] == "start_occupied"
    assert report["nearest"]["occupied"]["cell_edge_distance_m"] == 0.0
    assert report["connectivity"]["reachable_known_free_cells"] == 0
    assert report["planning"]["self_clearing"] is False


def test_inflated_start_names_both_obstacle_and_unknown_sources():
    grid = open_grid()
    grid.set(2, 3, 100)
    grid.set(4, 3, -1)
    report = diagnose_grid(grid, (3.5, 3.5, 0.0), 1.0)
    assert report["start"]["reason"] == "start_in_inflation"
    assert report["start"]["raw_value"] == 0
    assert report["start"]["inflation_source_count"] == 2
    assert {item["kind"] for item in report["start"]["inflation_sources_preview"]} == {"occupied", "unknown"}
    assert report["connectivity"]["raw_known_free_component_cells"] == 47


def test_connectivity_cannot_cut_a_diagonal_corner():
    grid = open_grid(3, 3)
    grid.set(1, 0, 100)
    grid.set(0, 1, 100)
    report = diagnose_grid(grid, (0.5, 0.5, 0.0), 0.0)
    assert report["connectivity"]["traversable_known_free_cells"] == 7
    assert report["connectivity"]["reachable_known_free_cells"] == 1
    assert report["connectivity"]["unreachable_traversable_cells"] == 6


def test_unknown_separates_known_free_components():
    grid = open_grid(5, 3)
    for y in range(3):
        grid.set(2, y, -1)
    report = diagnose_grid(grid, (0.5, 1.5, 0.0), 0.0)
    assert report["connectivity"]["reachable_known_free_cells"] == 6
    assert report["map"]["cell_counts"] == {"free": 12, "occupied": 0, "unknown": 3}
    assert report["nearest"]["unknown"]["cell"] == [2, 1]
    assert report["nearest"]["occupied"] is None


def test_rotated_grid_distances_and_body_bearing():
    grid = open_grid(origin=(10.0, -2.0, 90.0))
    grid.set(4, 2, 100)
    x, y = grid.cell_center(2, 2)
    report = diagnose_grid(grid, (x, y, 90.0), 0.0)
    obstacle = report["nearest"]["occupied"]
    assert obstacle["center_distance_m"] == pytest.approx(2.0)
    assert obstacle["cell_edge_distance_m"] == pytest.approx(1.5)
    assert obstacle["bearing_map_deg"] == pytest.approx(90.0)
    assert obstacle["bearing_body_deg"] == pytest.approx(0.0)
    assert report["start"]["cell"] == [2, 2]


def test_outside_map_and_unknown_start_are_explicit():
    grid = open_grid()
    report = diagnose_grid(grid, (-0.1, 0.5, 0.0), 0.0)
    assert report["start"]["reason"] == "start_outside_map"
    assert report["start"]["raw_value"] is None
    assert report["connectivity"]["reachable_known_free_cells"] == 0
    grid.set(0, 0, -1)
    assert diagnose_grid(grid, (0.5, 0.5, 0.0), 0.0)["start"]["reason"] == "start_unknown"


@pytest.mark.parametrize("pose,inflate_m", [
    ((math.nan, 0.0, 0.0), 0.3), ((0.0, 0.0, math.inf), 0.3),
    ((0.0, 0.0, 0.0), math.nan), ((0.0, 0.0, 0.0), math.inf),
    ((0.0, 0.0, 0.0), -0.1),
])
def test_nonfinite_and_negative_inputs_are_rejected(pose, inflate_m):
    with pytest.raises(ValueError):
        diagnose_grid(open_grid(), pose, inflate_m)


@pytest.mark.parametrize("attribute,value", [("resolution", math.inf), ("origin", (math.nan, 0.0, 0.0))])
def test_nonfinite_map_metadata_is_rejected(attribute, value):
    grid = open_grid()
    setattr(grid, attribute, value)
    with pytest.raises(ValueError):
        diagnose_grid(grid, (0.5, 0.5, 0.0))


def test_saved_map_cli_roundtrip_preserves_input_and_writes_finite_json(tmp_path, capsys):
    source = tmp_path / "map.json"
    output = tmp_path / "reports" / "diagnosis.json"
    save_map_payload(open_grid(), source)
    before = source.read_bytes()
    assert main([str(source), "--pose", "3.5", "3.5", "0", "--inflate-m", "0.3", "--out", str(output)]) == 0
    assert source.read_bytes() == before
    report = json.loads(output.read_text(encoding="utf-8"))
    assert json.loads(capsys.readouterr().out) == report
    assert report["source"]["path"] == str(source.resolve())
    assert len(report["source"]["file_sha256"]) == 64
    assert report["connectivity"]["reachable_known_free_cells"] == 49
    assert diagnose_file(source, (3.5, 3.5, 0.0))["map"]["grid_data_sha256"] == report["map"]["grid_data_sha256"]


def test_cli_refuses_to_overwrite_source(tmp_path, capsys):
    source = tmp_path / "map.json"
    save_map_payload(open_grid(), source)
    before = source.read_bytes()
    assert main([str(source), "--pose", "0", "0", "0", "--out", str(source)]) == 2
    assert source.read_bytes() == before
    assert "overwrite" in json.loads(capsys.readouterr().err)["error"]


def test_cli_missing_map_is_a_json_error(tmp_path, capsys):
    assert main([str(tmp_path / "missing.json"), "--pose", "0", "0", "0"]) == 2
    assert "error" in json.loads(capsys.readouterr().err)
