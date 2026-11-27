import math
import pytest
from host_ui.app.types import GridMap
from navigation_benchmark.acceptance.p3_1_geometry import rectangle, polygons_contact, synthetic_cases


@pytest.mark.parametrize('yaw',[0,30,90,-45])
def test_map_center_roundtrip_with_rotated_origin(yaw):
    grid=GridMap(30,40,.05,(-2,3,yaw))
    for column,row in ((0,0),(15,20),(29,39)):
        point=grid.cell_center(column,row)
        assert grid.world_to_index(*point)==(column,row)
        assert grid.world_to_cell(*point)==pytest.approx((column+.5,row+.5),abs=1e-10)


def test_polygon_contact_includes_exact_touch_and_excludes_positive_gap():
    body=rectangle((0,0),(.3,.22),0)
    assert polygons_contact(body,rectangle((.305,0),(.005,.005),0))
    assert not polygons_contact(body,rectangle((.306,0),(.005,.005),0))


def test_synthetic_maps_expose_circle_rectangle_model_difference():
    cases={row['name']:row for row in synthetic_cases()}
    assert cases['inside_body']['footprint_contact'] and not cases['inside_body']['planner_ok']
    assert not cases['outside_body']['footprint_contact'] and cases['outside_body']['planner_ok']
    assert cases['rotated_corner_contact']['footprint_contact']
    assert cases['rotated_corner_contact']['planner_ok']
    assert cases['rotated_map_inside']['footprint_contact']
    assert not cases['rotated_map_inside']['planner_ok']
    assert math.hypot(.30,.22)>.30
