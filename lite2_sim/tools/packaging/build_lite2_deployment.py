"""Export the portable navigation core, offline tests and hardware preparation files."""

import argparse
import ast
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import sys
import zipfile


PROJECT = Path(__file__).resolve().parents[2]
CORE = Path("controllers/sensor_capture/navigation_core")

#: Everything the archive ships besides the navigation_core closure. Any Python
#: entry listed here that imports navigation_core automatically seeds the
#: closure, so adding a shipped entry does not require updating a second list.
EXTRA_FILES = (
    "tools/replay_navigation.py", "tools/collect_lite2_environment.py",
    "tests/test_navigation_core.py", "tests/test_vendor_protocol.py",
    "hardware/README.md", "hardware/profile.example.json",
    "hardware/lite2_live.py", "hardware/perception_config.py",
    "hardware/replay_lite2_trial.py",
    "hardware/vendor_protocol.py", "hardware/run_lite2_trial.py",
    "hardware/execution_guard.py", "hardware/bridge_runtime.py",
    "hardware/velocity_mux.py",
    "hardware/obstacle_guard.py", "hardware/obstacle_observation.py",
    "hardware/obstacle_sensor_node.py", "hardware/dynamic_obstacle_layer.py",
    "hardware/dynamic_map_layer_node.py",
    "hardware/run_bridge_service.sh", "hardware/airace-vendor-bridge.service",
    "hardware/persistent_bridge.md", "hardware/navigation_mapping.launch",
    "config/perception.json",
    "ros1_dynamic_mapping/package.xml", "ros1_dynamic_mapping/CMakeLists.txt",
    "ros1_dynamic_mapping/README.md",
)

# Support both direct execution and importlib loading by file path (no parent
# package available in either case), so bundle_closure is resolved next to us.
_TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from bundle_closure import navigation_core_closure  # noqa: E402


def references_navigation_core(path):
    """True when a shipped entry imports the core (statically or by literal)."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "navigation_core" or alias.name.startswith("navigation_core."):
                    return True
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            module = node.module or ""
            if module == "navigation_core" or module.startswith("navigation_core."):
                return True
        elif isinstance(node, ast.Call) and node.args:
            func = node.func
            name = func.id if isinstance(func, ast.Name) else (
                func.attr if isinstance(func, ast.Attribute) else ""
            )
            if name in ("import_module", "__import__"):
                arg = node.args[0]
                if (isinstance(arg, ast.Constant) and isinstance(arg.value, str)
                        and arg.value.startswith("navigation_core")):
                    return True
    return False


def build(output):
    seeds = [PROJECT / name for name in EXTRA_FILES
             if name.endswith(".py") and references_navigation_core(PROJECT / name)]
    closure = navigation_core_closure(PROJECT / CORE, include_lazy=True, seeds=seeds)
    files = [CORE / module for module in closure]
    files.extend(Path(name) for name in EXTRA_FILES)
    hashes = {}
    for relative in files:
        data = (PROJECT / relative).read_bytes()
        if relative.suffix == ".py":
            ast.parse(data.decode("utf-8"), filename=str(relative), feature_version=(3, 6))
        hashes[relative.as_posix()] = hashlib.sha256(data).hexdigest()
    manifest = {"created_at_utc": datetime.now(timezone.utc).isoformat(),
                "python_syntax_minimum": "3.6", "runtime_dependency": "numpy>=1.19.5",
                # The archive stores paths relative to lite2_sim/; the vendor
                # bridge service references <deploy_root>/lite2_sim/hardware/...
                "unpack_into": "<deploy_root>/lite2_sim/",
                "files_sha256": hashes, "hardware_interface_status": "awaiting_actual_sensor_and_control_configuration"}
    layout = (
        "lite2_navigation_core.zip layout\n"
        "================================\n\n"
        "All paths are relative to lite2_sim/. Unpack the archive into\n"
        "<deploy_root>/lite2_sim/ so that the service unit's ExecStart resolves:\n"
        "  <deploy_root>/lite2_sim/hardware/run_bridge_service.sh\n\n"
        "The archive is a bridge/navigation fragment, not a full deployment root:\n"
        "it does not contain deploy/lite2_autostart or host_ui/config.json.\n"
        "Use deploy/lite2_autostart/install.sh or deploy_xavier.ps1 for a full tree.\n"
    )
    output.mkdir(parents=True, exist_ok=True)
    archive = output / "lite2_navigation_core.zip"
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as bundle:
        for relative in files:
            bundle.write(PROJECT / relative, relative.as_posix())
        bundle.writestr("manifest.json", json.dumps(manifest, indent=2))
        bundle.writestr("DEPLOY_LAYOUT.txt", layout)
        bundle.writestr("requirements.txt", "numpy>=1.19.5\n")
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return archive


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PROJECT / "runs" /
                        ("lite2_deployment_" + datetime.now().strftime("%Y%m%d_%H%M%S")))
    args = parser.parse_args()
    print(build(args.output))


if __name__ == "__main__":
    main()
