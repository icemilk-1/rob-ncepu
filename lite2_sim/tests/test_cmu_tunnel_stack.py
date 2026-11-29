"""Offline contract and adapter tests for the CMU DARPA SubT tunnel stack."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HW_DIR = ROOT / "lite2_sim/hardware"
if str(HW_DIR) not in sys.path:
    sys.path.insert(0, str(HW_DIR))

from cmu_cmd_vel_adapter import CmuGoalController  # noqa: E402
from teb_cmd_vel_adapter import TebRelayCore  # noqa: E402


class _FakeAdapter:
    def __init__(self, core):
        self.core = core
        self.cmd_vels = []
        self.statuses = []
        self.results = []

    def send_cmd_vel(self, linear, angular, goal_id=None):
        payload, _ = self.core.build_cmd_vel(linear, angular)
        if payload is None:
            return False
        payload["goal_id"] = goal_id
        self.cmd_vels.append(payload)
        return True

    def send_status(self, state, goal_id=None, age_s=None, cmd_frames=None):
        self.statuses.append((state, goal_id, cmd_frames))

    def send_result(self, status, goal_id=None, detail=""):
        self.results.append((status, goal_id, detail))


def test_cmu_goal_controller_lifecycle_isolates_and_completes_goals():
    core = TebRelayCore(max_linear_m_s=0.35, min_linear_m_s=-0.10, max_angular_rad_s=0.35)
    adapter = _FakeAdapter(core)
    waypoints = []
    stops = []
    subs = []
    unsubs = [0]

    ctrl = CmuGoalController(
        adapter=adapter,
        publish_waypoint=lambda x, y, z: waypoints.append((x, y, z)),
        publish_stop=lambda lvl: stops.append(lvl),
        subscribe_cmd_vel=lambda tok, gid: subs.append((tok, gid)),
        unsubscribe_cmd_vel=lambda: unsubs.__setitem__(0, unsubs[0] + 1),
        goal_tolerance_m=0.25,
    )

    ctrl.update_pose(0.0, 0.0, 0.2)
    ctrl.on_goal(2.0, 0.0, 0.0, goal_id="g1")
    assert stops[-1] == 0
    assert waypoints[-1] == (2.0, 0.0, 0.2)
    assert len(subs) == 1
    tok = subs[0][0]

    # Clamped cmd_vel relay works for active token only
    assert ctrl.on_twist(tok, "g1", 0.9, -0.8) is True
    assert adapter.cmd_vels[-1]["linear"] == 0.35
    assert adapter.cmd_vels[-1]["angular"] == -0.35
    assert ctrl.on_twist(object(), "stale", 0.2, 0.0) is False

    # Pose arrival stops vehicle and emits STATUS_SUCCEEDED
    assert ctrl.update_pose(1.9, 0.05, 0.2) is True
    assert stops[-1] == 2
    assert adapter.results[-1][0] == "STATUS_SUCCEEDED"
    assert adapter.results[-1][1] == "g1"
    assert unsubs[0] >= 2

    # Subsequent cancel keeps stop=2 without spurious cancel error
    ctrl.on_cancel()
    assert stops[-1] == 2


def test_cmu_launch_safety_remaps_and_navigation_mapping_switches():
    local_root = ET.parse(HW_DIR / "cmu/cmu_local_planner.launch").getroot()
    follower = local_root.find("node[@name='pathFollower']")
    assert follower is not None
    remaps = {r.attrib["from"]: r.attrib["to"] for r in follower.findall("remap")}
    assert remaps["/cmd_vel"] == "/airace/cmu/cmd_vel"

    map_root = ET.parse(HW_DIR / "cmu/cmu_tunnel_mapping.launch").getroot()
    node_names = {n.attrib["name"] for n in map_root.findall("node")}
    assert {"cmu_lite2_bridge", "terrainAnalysis", "terrainAnalysisExt"} <= node_names

    nav_map_root = ET.parse(HW_DIR / "navigation_mapping.launch").getroot()
    args = {a.attrib["name"]: a.attrib.get("default") for a in nav_map_root.findall("arg")}
    assert args["mapping_backend"] == "octomap"
    octo = nav_map_root.find("node[@name='octomap_server']")
    assert octo.attrib["if"] == "$(eval arg('mapping_backend') == 'octomap')"
    inc = nav_map_root.find("include[@if=\"$(eval arg('mapping_backend') == 'cmu')\"]")
    assert inc is not None

    run_nav = (ROOT / "deploy/lite2_autostart/run_nav_stack.sh").read_text(encoding="utf-8")
    assert "LITE2_MAPPING_BACKEND" in run_nav
    assert "LITE2_PLANNER_BACKEND" in run_nav
    assert "run_cmu_navigation.sh" in run_nav
