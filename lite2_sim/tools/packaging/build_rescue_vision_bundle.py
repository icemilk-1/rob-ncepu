"""Package the rescue vision ROS1 worker, shared code and checkpoint."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


ROOT = Path(__file__).resolve().parents[3]
CORE = ROOT / "lite2_sim/controllers/sensor_capture/navigation_core"
FILES = (
    "host_ui/app/nav.py",
    "host_ui/app/local_cost.py",
    "lite2_sim/package.xml",
    "lite2_sim/CMakeLists.txt",
    "lite2_sim/scripts/run_onboard_navigation.py",
    "lite2_sim/scripts/run_rescue_vision.py",
    "lite2_sim/scripts/run_finish_marker.py",
    "lite2_sim/launch/rescue_vision.launch",
    "lite2_sim/launch/finish_marker.launch",
    "lite2_sim/launch/onboard_navigation.launch",
    "lite2_sim/hardware/onboard_ros_ingress.py",
    "lite2_sim/hardware/map_ipc.py",
    "lite2_sim/hardware/perception_config.py",
    "lite2_sim/config/perception.json",
    "lite2_sim/requirements-onboard.txt",
    "lite2_sim/requirements-onboard-lock.txt",
    "research/rescue_vision/weights/yolov8n_hslvision.pt",
    "research/rescue_vision/weights/yolov8n_ball_h_public1k_20261127.onnx",
    "research/rescue_vision/README.md",
    "research/rescue_vision/ONBOARD_DEPLOYMENT_CHECKLIST.md",
)


def build(destination):
    sources = ([ROOT / name for name in FILES] + sorted(CORE.rglob("*.py"))
               + sorted((ROOT / "lite2_sim/onboard").glob("*.py")))
    manifest = {}
    with zipfile.ZipFile(destination, "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for source in sources:
            name = source.relative_to(ROOT).as_posix()
            data = source.read_bytes()
            manifest[name] = hashlib.sha256(data).hexdigest()
            entry = zipfile.ZipInfo(name)
            entry.create_system = 3
            entry.external_attr = (0o100755 if name.startswith("lite2_sim/scripts/") else 0o100644) << 16
            archive.writestr(entry, data, compress_type=zipfile.ZIP_DEFLATED)
        archive.writestr("vision_manifest.json", json.dumps({
            "scope": "ROS1 rescue vision overlay for an existing onboard source checkout",
            "motion_output_enabled": False, "files_sha256": manifest,
        }, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    build(args.output)
    print(args.output.resolve())
