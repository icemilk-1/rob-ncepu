"""Stable fingerprint of the host-UI source that must match a reused backend.

Desktop launchers must refuse to attach to a leftover process whose fingerprint
differs from the files on disk; a marketing version string alone is not enough.
"""
from __future__ import annotations

import hashlib
from pathlib import Path

from .paths import resource_root

# Modules that affect live recovery, mapping control, and API behaviour.
# Keep the list short and ordered; changing it intentionally changes the stamp.
IDENTITY_FILES = (
    "host_ui/app/server.py",
    "host_ui/app/node.py",
    "host_ui/app/config.py",
    "host_ui/app/paths.py",
    "host_ui/app/build_identity.py",
    "host_ui/app/map_identity.py",
    "host_ui/app/nav.py",
    "host_ui/app/explore.py",
    "host_ui/app/navigation_shadow.py",
    "host_ui/app/recorder.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/pure_pursuit.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/planner.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/sim_frontier_port.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/frontier_clusters.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/exploration_grid.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/unified_frontier.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/coverage_sweeps.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/exploration_adapters.py",
    "lite2_sim/controllers/sensor_capture/navigation_core/contracts.py",
    "host_ui/app/transports/ssh_ros.py",
    "host_ui/app/transports/ssh_ros_stream.py",
    "host_ui/app/transports/base.py",
    "host_ui/web/index.html",
    "host_ui/web/app.js",
    "host_ui/web/map.js",
    "host_ui/web/style.css",
    "host_ui/web/workspace.css",
    "host_ui/web/workspace.js",
    "lite2_sim/hardware/navigation_mapping.launch",
    "lite2_sim/hardware/lite2_live.py",
)


def source_fingerprint(root: Path | None = None) -> str:
    """Return a short SHA-256 over the identity file set under ``root``."""
    base = Path(root) if root is not None else resource_root()
    digest = hashlib.sha256()
    for relative in IDENTITY_FILES:
        path = base / relative
        digest.update(relative.encode("utf-8"))
        digest.update(b"\0")
        if path.is_file():
            digest.update(path.read_bytes())
        else:
            digest.update(b"missing")
        digest.update(b"\0")
    return digest.hexdigest()[:32]
