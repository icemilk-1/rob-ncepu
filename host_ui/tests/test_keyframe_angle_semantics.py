"""Offline keyframe angle-semantics inspection; never contacts a robot."""
import importlib.util
import json
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "lite2_sim/hardware/inspect_keyframe_angle_semantics.py"
SPEC = importlib.util.spec_from_file_location("keyframe_angle_semantics", SOURCE)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


def test_backend_angle_axis_and_frontend_acos_align_turns(tmp_path):
    root = tmp_path / "hdl_graph_slam"
    front = root / "apps/scan_matching_odometry_nodelet.cpp"
    back = root / "include/hdl_graph_slam/keyframe_updater.hpp"
    front.parent.mkdir(parents=True)
    back.parent.mkdir(parents=True)
    front.write_text(
        "double da = acos(delta.w);\n"
        "if (dx < keyframe_delta_trans && da < keyframe_delta_angle) {}\n",
        encoding="utf-8")
    back.write_text(
        "keyframe_delta_angle = pnh.param<double>(\"keyframe_delta_angle\", 2.0);\n"
        "double da = Eigen::AngleAxisd(delta.linear()).angle();\n"
        "if(dx < keyframe_delta_trans && da < keyframe_delta_angle) {}\n",
        encoding="utf-8")
    report = module.inspect_tree(str(root))
    assert report["frontend"]["angle_kind"] == "half_angle_acos_qw"
    assert report["backend"]["angle_kind"] == "full_angle_axis"
    assert report["turns_candidate"]["params_physically_aligned"] is True
    assert report["turns_candidate"]["safe_to_interpret_as_upstream"] is True
    assert abs(report["turns_candidate"]["frontend_physical_deg"] - 17.189) < 0.02


def test_captured_evidence_without_frontend_is_not_safe():
    payload = {
        "source_files": {
            "include/hdl_graph_slam/keyframe_updater.hpp": {
                "sha256": "abc",
                "angle_lines": [
                    "double da = Eigen::AngleAxisd(delta.linear()).angle();",
                    "if(dx < keyframe_delta_trans && da < keyframe_delta_angle) {",
                ],
            }
        }
    }
    report = module.inspect_captured_evidence(payload)
    assert report["backend"]["angle_kind"] == "full_angle_axis"
    assert report["frontend"]["status"] == "missing"
    assert report["turns_candidate"]["safe_to_interpret_as_upstream"] is False


def test_cli_from_acceptance_writes_json(tmp_path):
    acceptance = tmp_path / "live.json"
    acceptance.write_text(json.dumps({
        "result": {
            "source_files": {
                "include/hdl_graph_slam/keyframe_updater.hpp": {
                    "sha256": "c69",
                    "angle_lines": [
                        "double da = Eigen::AngleAxisd(delta.linear()).angle();",
                    ],
                }
            }
        }
    }), encoding="utf-8")
    out = tmp_path / "out.json"
    assert module.main(["--from-acceptance", str(acceptance), "--out", str(out)]) == 0
    report = json.loads(out.read_text(encoding="utf-8"))
    assert report["backend"]["angle_kind"] == "full_angle_axis"
    assert report["real_robot_validated"] is False
