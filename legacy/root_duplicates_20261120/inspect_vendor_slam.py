"""Read-only vendor SLAM file inventory; Python 2.7/3, standard library only.

Run on the perception host, or pass --root to inspect an offline copy. No shell
script is executed or printed. --ros enables only a fixed set of read commands.
File presence is not proof of localization, navigation, or hardware readiness.
"""
from __future__ import print_function

import argparse
import glob
import hashlib
import json
import math
import os
import signal
import subprocess
import threading


WORKSPACE = "jueying_mapping_localization_ws"
ROS_PACKAGES = ("hdl_graph_slam", "hdl_localization", "rslidar_pointcloud",
                "navigation", "nav", "move_base", "teb_local_planner", "map_server")
ROS_COMMANDS = (("nodes", ("rosnode", "list")),
                ("topics", ("rostopic", "list"))) + tuple(
                    ("package:" + name, ("rospack", "find", name))
                    for name in ROS_PACKAGES)
MAP_EXTENSIONS = (".pcd", ".pgm", ".yaml")


def _inside(path, root):
    path = os.path.normcase(os.path.realpath(path))
    root = os.path.normcase(os.path.realpath(root))
    return path == root or path.startswith(root.rstrip(os.sep) + os.sep)


def file_info(path, root):
    """Hash files as binary streams; never parse or emit script/config contents."""
    row = {"path": os.path.abspath(path), "exists": os.path.lexists(path),
           "status": "missing", "size_bytes": None, "sha256": None}
    if not row["exists"]:
        return row
    if not _inside(path, root):
        row["status"] = "outside_root"
        return row
    if not os.path.isfile(path):
        row["status"] = "not_regular_file"
        return row
    try:
        row["size_bytes"] = os.path.getsize(path)
        digest = hashlib.sha256()
        with open(path, "rb") as source:
            while True:
                block = source.read(65536)
                if not block:
                    break
                digest.update(block)
        row["sha256"] = digest.hexdigest()
        row["status"] = "present" if row["size_bytes"] else "empty"
    except (IOError, OSError) as error:
        row["status"] = "unreadable"
        row["error_type"] = type(error).__name__
    return row


def inspect_files(root):
    root = os.path.abspath(os.path.expanduser(root))
    config = os.path.join(root, WORKSPACE, "src", "navigation", "nav", "config")
    expected = {
        "mapping_script": os.path.join(root, "mapping_nav_sh", "mapping_rslidar.sh"),
        "localization_launch": os.path.join(root, WORKSPACE, "src", "hdl_localization",
                                             "launch", "local_rslidar_imu.launch"),
        "teb_config": os.path.join(config, "teb_local_planner_params.yaml"),
        "global_planner_config": os.path.join(config, "global_planner_params.yaml"),
    }
    files = dict((key, file_info(path, root)) for key, path in expected.items())
    map_directory = os.path.join(root, "map")
    sets = {}
    # Inventory only the documented map directory, never an entire home tree.
    if _inside(map_directory, root) and os.path.isdir(map_directory):
        for path in sorted(glob.glob(os.path.join(map_directory, "*"))):
            stem, extension = os.path.splitext(os.path.basename(path))
            extension = extension.lower()
            if extension in MAP_EXTENSIONS:
                sets.setdefault(stem, {})[extension] = file_info(path, root)
    map_sets = []
    for stem, present in sorted(sets.items()):
        missing = [extension for extension in MAP_EXTENSIONS if extension not in present]
        invalid = [extension for extension, row in present.items()
                   if row["status"] != "present"]
        map_sets.append({"name": stem, "files": present,
                         "missing_extensions": missing, "invalid_extensions": sorted(invalid),
                         "complete_nonempty_set": not missing and not invalid})
    return {
        "schema": "lite2-vendor-slam-inspection-v1", "read_only": True,
        "root": root, "root_exists": os.path.isdir(root),
        "files": files,
        "missing_file_entries": sorted(key for key, row in files.items()
                                       if row["status"] != "present"),
        "missing_file_paths": sorted(row["path"] for row in files.values()
                                     if row["status"] != "present"),
        "maps": {"directory": map_directory, "directory_exists": os.path.isdir(map_directory),
                 "required_extensions": list(MAP_EXTENSIONS), "sets": map_sets,
                 "complete_sets": sum(row["complete_nonempty_set"] for row in map_sets)},
        "evidence_scope": "file_inventory_only",
        "package_presence_inferred_from_files": False,
        "content_semantics_checked": False,
        "real_robot_validated": False,
    }


def run_read_command(arguments, timeout_s):
    """Execute only exact allowlisted commands; kill them on a bounded timeout."""
    arguments = tuple(arguments)
    if arguments not in dict(ROS_COMMANDS).values():
        raise ValueError("Command is not in the read-only ROS allowlist")
    if not (timeout_s > 0 and not math.isinf(timeout_s) and not math.isnan(timeout_s)):
        raise ValueError("timeout_s must be finite and positive")
    row = {"command": list(arguments), "status": "error", "returncode": None}
    options = {"stdout": subprocess.PIPE, "stderr": subprocess.PIPE}
    if os.name == "posix":
        options["preexec_fn"] = os.setsid
    try:
        process = subprocess.Popen(list(arguments), **options)
    except OSError as error:
        row["status"] = "executable_unavailable"
        row["error_type"] = type(error).__name__
        return row
    result = {}

    def collect():
        stdout, stderr = process.communicate()
        result.update(stdout=stdout, stderr=stderr)

    worker = threading.Thread(target=collect)
    worker.daemon = True
    worker.start()
    worker.join(timeout_s)
    timed_out = worker.is_alive()
    if timed_out:
        try:
            if os.name == "posix":
                os.killpg(process.pid, signal.SIGKILL)
            else:
                process.kill()
        except OSError:
            pass
        worker.join(1.0)
    row["returncode"] = process.poll()
    row["status"] = "timeout" if timed_out else (
        "ok" if row["returncode"] == 0 else "command_failed")
    # Standard output of the fixed read commands contains only names/paths.
    # Omit stderr: environment hooks may include unrelated sensitive diagnostics.
    stdout = result.get("stdout", b"").decode("utf-8", "replace")
    row["values"] = stdout[:20000].splitlines() if row["status"] == "ok" else []
    row["output_truncated"] = len(stdout) > 20000
    row["stderr_present"] = bool(result.get("stderr"))
    return row


def inspect(root="/home/ysc", ros=False, timeout_s=3.0, runner=None):
    report = inspect_files(root)
    report["ros"] = {"requested": bool(ros), "checks": {}}
    if ros:
        execute = runner or run_read_command
        for name, arguments in ROS_COMMANDS:
            report["ros"]["checks"][name] = execute(arguments, timeout_s)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", default="/home/ysc", help="Home directory or offline copy")
    parser.add_argument("--ros", action="store_true", help="Run only fixed ROS read commands")
    parser.add_argument("--timeout-s", type=float, default=3.0,
                        help="Timeout per ROS read command (0 < value <= 30)")
    args = parser.parse_args(argv)
    if not (0 < args.timeout_s <= 30):
        parser.error("--timeout-s must be finite, greater than zero and at most 30")
    print(json.dumps(inspect(args.root, args.ros, args.timeout_s), ensure_ascii=True,
                     sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
