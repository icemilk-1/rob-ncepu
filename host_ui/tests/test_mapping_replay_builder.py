from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from host_ui.tools.build_mapping_replay import SOURCE, build


@pytest.mark.parametrize("profile", ["baseline", "turns"])
def test_replay_changes_only_declared_parameters_and_removes_driver(tmp_path, profile):
    original = SOURCE.read_bytes()
    target = tmp_path / "replay.launch"
    report = build(SOURCE, target, profile)
    before = ET.fromstring(original)
    after = ET.parse(target).getroot()
    assert SOURCE.read_bytes() == original
    assert after.find("param[@name='/use_sim_time']").get("value") == "true"
    assert not after.findall("include")
    differences = []
    for node in before.findall("node"):
        actual = after.find(f"node[@name='{node.get('name')}']")
        assert actual is not None
        assert actual.attrib == node.attrib
        for param in node.findall("param"):
            updated = actual.find(f"param[@name='{param.get('name')}']")
            if updated.attrib != param.attrib:
                differences.append((node.get("name"), param.get("name"),
                                    param.get("value"), updated.get("value")))
    node_changes = [c for c in report["changes"]
                    if "node" in c and c.get("parameter") != "external_process"]
    assert differences == [(c["node"], c["parameter"], c["before"], c["after"])
                           for c in node_changes]
    arg_changes = [c for c in report["changes"] if "node" not in c]
    if profile == "baseline":
        # The launch default is indoor_ground; replaying baseline must pin it
        # back explicitly and say so in the report, never silently inherit it.
        assert arg_changes == [{"parameter": "occupancy_profile",
                                "before": "indoor_ground", "after": "baseline"}]
        assert after.find("arg[@name='occupancy_profile']").get("default") == "baseline"
    else:
        assert arg_changes == []
    assert len(differences) == (3 if profile == "turns" else 0)
    assert report["real_robot_validated"] is False
    assert report["production_unchanged"] is True


def test_cannot_overwrite_source_or_use_unknown_profile(tmp_path):
    with pytest.raises(ValueError):
        build(SOURCE, SOURCE, "turns")
    with pytest.raises(ValueError):
        build(SOURCE, tmp_path / "out.launch", "unknown")
