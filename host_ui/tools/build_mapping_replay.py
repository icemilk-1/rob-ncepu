"""Build isolated-ROS replay launch files; never deploy or contact a robot.

The turn profile assumes upstream hdl_graph_slam angle semantics. Check the
installed vendor source before interpreting its results. Replay raw clouds
and TF on a separate ROS master, never alongside the live robot ROS master.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "lite2_sim/hardware/navigation_mapping.launch"
PROFILES = ("baseline", "turns", "ground", "ray_origin", "indoor_ground", "navigation_height", "fast_pipeline")
OBSTACLE_NODE = ROOT / "lite2_sim/hardware/obstacle_cloud_node.py"


def _set_param(node: ET.Element, name: str, value: str, changes: list) -> None:
    param = node.find(f"param[@name='{name}']")
    if param is None:
        raise ValueError(f"missing parameter: {node.get('name')}/{name}")
    changes.append({"node": node.get("name"), "parameter": name,
                    "before": param.get("value"), "after": value})
    param.set("value", value)


def _set_remap(node: ET.Element, frm: str, to: str, changes: list) -> None:
    remap = node.find(f"remap[@from='{frm}']")
    if remap is None:
        raise ValueError(f"missing remap: {node.get('name')}/{frm}")
    changes.append({"node": node.get("name"), "remap_from": frm,
                    "before": remap.get("to"), "after": to})
    remap.set("to", to)


def build(source: Path, output: Path, profile: str) -> dict:
    if profile not in PROFILES:
        raise ValueError(f"unsupported replay profile: {profile}")
    if source.resolve() == output.resolve():
        raise ValueError("output must differ from source")
    raw = source.read_bytes()
    tree = ET.ElementTree(ET.fromstring(raw))
    root = tree.getroot()
    root.find("param[@name='/use_sim_time']").set("value", "true")
    # Remove driver startup altogether: recorded raw clouds provide the input.
    for include in list(root.findall("include")):
        root.remove(include)
    changes = []
    if profile in ("baseline", "ray_origin", "indoor_ground", "navigation_height"):
        arg = root.find("arg[@name='occupancy_profile']")
        previous = arg.get("default")
        arg.set("default", profile)
        changes.append({"parameter": "occupancy_profile", "before": previous, "after": profile})
    if profile == "turns":
        # Frontend uses acos(q.w), backend uses AngleAxis.angle upstream.
        # Both correspond to about 17.2 degrees of physical rotation here.
        candidates = {
            "scan_matching_odometry_nodelet": {
                "keyframe_delta_angle": "0.15",
                "keyframe_delta_time": "1.0",
            },
            "hdl_graph_slam_nodelet": {"keyframe_delta_angle": "0.30"},
        }
        for name, parameters in candidates.items():
            node = root.find(f"node[@name='{name}']")
            if node is None:
                raise ValueError(f"missing node: {name}")
            for key, value in parameters.items():
                _set_param(node, key, value, changes)
    elif profile == "ground":
        # Localization keeps /filtered_points; occupancy consumes relative-height
        # /obstacle_points. Map Z windows become passthrough after relative split.
        # Start obstacle_cloud_node.py on the replay host before this launch.
        octomap = root.find("node[@name='octomap_server']")
        if octomap is None:
            raise ValueError("missing node: octomap_server")
        _set_remap(octomap, "cloud_in", "/obstacle_points", changes)
        _set_param(octomap, "pointcloud_min_z", "-2.0", changes)
        _set_param(octomap, "pointcloud_max_z", "3.0", changes)
        changes.append({
            "node": "obstacle_cloud_filter",
            "parameter": "external_process",
            "before": None,
            "after": str(OBSTACLE_NODE.as_posix()),
        })
    elif profile == "fast_pipeline":
        arg_overrides = {
            "self_filter_shared_manager": "true",
            "odom_reg_threads": "2",
            "graph_reg_threads": "2",
            "odom_downsample_method": "VOXELGRID",
        }
        for key, value in arg_overrides.items():
            arg_el = root.find(f"arg[@name='{key}']")
            if arg_el is None:
                raise ValueError(f"missing arg: {key}")
            changes.append({"parameter": key, "before": arg_el.get("default"), "after": value})
            arg_el.set("default", value)
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(output, encoding="utf-8", xml_declaration=True)
    return {"profile": profile, "source": str(source.resolve()),
            "source_sha256": hashlib.sha256(raw).hexdigest(),
            "output": str(output.resolve()), "changes": changes,
            "scope": "offline_replay_only", "real_robot_validated": False,
            "production_unchanged": True,
            "external_nodes": (
                [{"name": "obstacle_cloud_filter", "script": str(OBSTACLE_NODE)}]
                if profile == "ground" else [])}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=SOURCE)
    parser.add_argument("--profile", choices=PROFILES, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(build(args.source, args.out, args.profile),
                     ensure_ascii=False, indent=2))
