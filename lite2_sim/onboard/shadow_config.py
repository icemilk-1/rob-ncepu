"""Fail-closed validation for the isolated WSL Shadow Runtime config."""
from __future__ import annotations

import json
from pathlib import Path


def render_shadow_config(template_path, data_dir, port=8720):
    """Validate a checked-in shadow template and write its isolated paths.

    Only the loopback HTTP port and ledger/socket locations are materialized.
    This helper never turns a real, mock, or unspecified config into shadow.
    """
    root = Path(data_dir).resolve(strict=True)
    if root.parent != Path("/tmp") or not root.name.startswith("airace-onboard-shadow."):
        raise ValueError("runtime data must be in the isolated /tmp shadow directory")
    if not root.is_dir():
        raise ValueError("runtime data path must be a directory")
    port = int(port)
    if not 1 <= port <= 65535:
        raise ValueError("port must be between 1 and 65535")

    with Path(template_path).open("r", encoding="utf-8") as source:
        config = json.load(source)
    link = config.get("link") or {}
    onboard = config.get("onboard") or {}
    if link.get("kind") != "onboard":
        raise ValueError("link.kind must explicitly be 'onboard'")
    if onboard.get("shadow") is not True:
        raise ValueError("onboard.shadow must explicitly be true")
    if onboard.get("motion_output_enabled") is not False:
        raise ValueError("motion_output_enabled must explicitly be false")
    forbidden = {"sdk", "vendor_udp", "actuator", "real_mode"} & set(onboard)
    if forbidden:
        raise ValueError("actuator or real-mode settings are forbidden: " + ", ".join(sorted(forbidden)))

    config.setdefault("web", {}).update(host="127.0.0.1", port=port)
    onboard.update(socket_path=str(root / "ingress.sock"),
                   ledger_path=str(root / "tasks.json"))
    config["onboard"] = onboard
    output_path = root / "config.json"
    with output_path.open("x", encoding="utf-8") as output:
        json.dump(config, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write("\n")
    output_path.chmod(0o600)
    return output_path
