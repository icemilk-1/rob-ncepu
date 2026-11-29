"""Build a narrow onboard Shadow candidate from the existing source tree.

This is separate from build_lite2_deployment.py: that exporter is for a
portable navigation/bridge bundle and includes vendor-bridge preparation
materials. This candidate contains the onboard Runtime/API import closure,
web resources, ROS ingress, configuration and service templates only.
"""
import argparse
from datetime import datetime, timezone
import ast
import hashlib
import json
import os
from pathlib import Path
import stat
import sys
import zipfile


ROOT = Path(__file__).resolve().parents[3]
CORE_ROOT = Path("lite2_sim/controllers/sensor_capture/navigation_core")

# Support direct execution: resolve bundle_closure next to this script.
_TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from bundle_closure import navigation_core_closure  # noqa: E402


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def selected_files():
    files = set()
    fixed = (
        "lite2_sim/package.xml",
        "lite2_sim/requirements-onboard.txt",
        "lite2_sim/requirements-onboard-lock.txt",
        "lite2_sim/config/onboard_shadow_wsl.example.json",
        "lite2_sim/__main__.py",
        "lite2_sim/config/perception.json",
        "host_ui/THIRD_PARTY_NOTICES.md",
        "lite2_sim/hardware/execution_guard.py",
        "lite2_sim/hardware/perception_config.py",
        "lite2_sim/hardware/pose_gate.py",
        "lite2_sim/hardware/keyframe_occupancy_rebuild.py",
        "lite2_sim/hardware/online_keyframe_rebuild_node.py",
        "lite2_sim/hardware/onboard_ros_ingress.py",
        "lite2_sim/hardware/map_ipc.py",
        "lite2_sim/hardware/run_onboard_navigation.sh",
        "lite2_sim/hardware/run_onboard_ros_ingress.sh",
        "lite2_sim/hardware/run_onboard_shadow_wsl.sh",
        # TEB 迁移第一批（2026-11-25）：适配器、手动启动脚本与栈配置。
        "lite2_sim/hardware/teb_cmd_vel_adapter.py",
        "lite2_sim/hardware/run_teb_navigation.sh",
        "lite2_sim/hardware/airace-onboard-navigation.service",
        "lite2_sim/hardware/airace-onboard-ingress.service",
        "lite2_sim/scripts/run_onboard_navigation.py",
    )
    files.update(Path(name) for name in fixed)
    # The onboard runtime and host UI are collected by directory, so a new
    # module (planner_suggestion.py, local_cost.py, ...) cannot be forgotten by a
    # hand-maintained tuple again.
    for base in (Path("host_ui/app"), Path("host_ui/web"), Path("lite2_sim/onboard"),
                 Path("lite2_sim/hardware/teb"), CORE_ROOT):
        files.update(path.relative_to(ROOT) for path in (ROOT / base).rglob("*")
                     if path.is_file() and "__pycache__" not in path.parts
                     and path.suffix not in (".pyc", ".pyo"))
    files.update((Path("host_ui/__init__.py"), Path("host_ui/app/__init__.py"),
                  Path("host_ui/app/transports/__init__.py"),
                  Path("lite2_sim/__init__.py"),
                  Path("lite2_sim/hardware/__init__.py")))
    return sorted(files, key=lambda path: path.as_posix())


def build(output_dir):
    output_dir = Path(output_dir).resolve()
    if not output_dir.is_relative_to(ROOT):
        raise ValueError("bundle output must remain inside the project folder")
    files = selected_files()
    missing = [relative.as_posix() for relative in files if not (ROOT / relative).is_file()]
    if missing:
        raise FileNotFoundError("required bundle source is missing: " + ", ".join(missing))

    py36_checked = []
    for relative_text in navigation_core_closure(ROOT / CORE_ROOT):
        relative = CORE_ROOT / relative_text
        source = ROOT / relative
        ast.parse(source.read_text(encoding="utf-8"), filename=relative.as_posix(),
                  feature_version=(3, 6))
        py36_checked.append(relative.as_posix())

    if output_dir.exists():
        raise FileExistsError("refusing to overwrite bundle output: " + str(output_dir))
    output_dir.mkdir(parents=True)
    stage = output_dir / "lite2_onboard_shadow_m25"
    stage.mkdir()
    for relative in files:
        destination = stage / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes((ROOT / relative).read_bytes())
        if relative.suffix == ".sh":
            destination.chmod((destination.stat().st_mode & 0o777) | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)

    readme = stage / "M25_SHADOW_DEPLOYMENT.md"
    readme.write_text(
        "# M2.5 onboard Shadow candidate\n\n"
        "Runtime/API requires Python 3.10 or newer. The ROS Melodic ingress is a separate "
        "system Python/ROS process. The WSL validation ran on Ubuntu 22.04 x86_64; this does "
        "not establish Xavier/aarch64 compatibility.\n\n"
        "The candidate is Shadow-only: `OnboardNode` uses `ShadowRosTransport`, reports "
        "`motion_output_enabled=false`, and has no SDK publisher. The supplied systemd units "
        "still contain site-specific `/home/ysc/airace_p6_onboard/source` paths and must be "
        "reviewed and edited for a deployment site. Do not start them as part of this build.\n\n"
        "For WSL development, run `bash lite2_sim/hardware/run_onboard_shadow_wsl.sh`. "
        "For an onsite deployment, first follow `docs/subsystems/onboard/reports/M25_ONBOARD_INTEGRATION_REPORT.md` "
        "and its read-only checklist.\n",
        encoding="utf-8")

    hashes = {relative.as_posix(): sha256(stage / relative) for relative in files}
    hashes["M25_SHADOW_DEPLOYMENT.md"] = sha256(readme)
    manifest = {
        "schema": "lite2-onboard-shadow-bundle-v1",
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "runtime": "Python >=3.10; FastAPI HTTP/WS and one OnboardNode/tick loop",
        "ros_ingress": "separate ROS Melodic system Python process",
        "validated_platform": "WSL Ubuntu 22.04 x86_64 only",
        "xavier_aarch64_validated": False,
        "motion_output_enabled": False,
        "portable_navigation_core_python36_ast_files": py36_checked,
        # The directory ships every navigation_core module (including optional
        # competition/rescue modules), but only this eager subset is claimed as
        # Python 3.6 compatible; the onboard runtime itself requires 3.10.
        "python36_scope": "eager portable subset only; onboard runtime requires >=3.10",
        "files_sha256": hashes,
    }
    manifest_path = stage / "MANIFEST.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
                             encoding="utf-8")
    sum_lines = ["{}  {}".format(sha256(stage / relative), relative)
                 for relative in sorted(stage.rglob("*")) if relative.is_file()]
    sums_path = stage / "SHA256SUMS"
    sums_path.write_text("\n".join(sum_lines) + "\n", encoding="utf-8")

    archive = output_dir / "lite2_onboard_shadow_m25.zip"
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as bundle:
        for path in sorted(stage.rglob("*")):
            if path.is_file():
                bundle.write(path, path.relative_to(stage).as_posix())
    (output_dir / "lite2_onboard_shadow_m25.zip.sha256").write_text(
        "{}  {}\n".format(sha256(archive), archive.name), encoding="utf-8")
    return archive, manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=ROOT / "dist" / "onboard-shadow-m25-20261119")
    args = parser.parse_args()
    archive, manifest = build(args.output)
    print(json.dumps({"archive": str(archive), "files": len(manifest["files_sha256"]),
                      "python36_checked": len(manifest["portable_navigation_core_python36_ast_files"]),
                      "sha256": sha256(archive)}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
