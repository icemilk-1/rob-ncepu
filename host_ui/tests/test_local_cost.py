"""Local cost map: inflation, expiry, low obstacles and person observations."""
from host_ui.app.local_cost import LocalCostMap


def test_observation_inflates_and_expires():
    layer = LocalCostMap(resolution=.05, inflation_m=.45, default_ttl_s=6.)
    assert layer.ingest({"points": [{"x": 1., "y": 1., "height_m": .4}]}, now=10.) == 1
    assert layer.blocked(1., 1., 10.)
    assert layer.blocked(1.44, 1., 10.)
    assert not layer.blocked(1.5, 1., 10.)
    assert layer.active(10.)
    assert not layer.active(17.)
    assert not layer.blocked(1., 1., 17.)


def test_low_obstacles_are_kept_and_floor_noise_ignored():
    layer = LocalCostMap(inflation_m=.2, default_ttl_s=6.)
    assert layer.ingest({"points": [{"x": 0., "y": 0., "height_m": .20}]}, now=0.) == 1
    assert layer.blocked(0., 0., 0.)
    assert layer.ingest({"points": [{"x": 2., "y": 0., "height_m": .02}]}, now=0.) == 0
    assert not layer.blocked(2., 0., 0.)


def test_person_is_reported_in_front_only():
    layer = LocalCostMap(inflation_m=.3, person_ttl_s=3.)
    layer.ingest({"points": [{"x": .8, "y": 0., "height_m": 1.7,
                              "kind": "person"}]}, now=5.)
    assert layer.person_near((0., 0., 0.), 5.) is not None
    assert layer.person_near((0., 0., 180.), 5.) is None
    assert layer.person_near((0., 0., 0.), 9.) is None


def test_invalid_observations_are_counted_not_raised():
    layer = LocalCostMap()
    assert layer.ingest(None, 0.) == 0
    assert layer.ingest({"points": "x"}, 0.) == 0
    assert layer.ingest({"points": [{"x": "bad"}, {},
                                    {"x": float("nan"), "y": 0.}]}, 0.) == 0
    snapshot = layer.snapshot(0.)
    assert snapshot["invalid"] >= 5
    assert snapshot["cells"] == 0