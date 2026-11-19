import json
import os
from pathlib import Path
import shutil
import tempfile

import pytest

from lite2_sim.onboard.shadow_config import render_shadow_config


pytestmark = pytest.mark.skipif(os.name != "posix", reason="the WSL launcher requires Linux ext4 paths")


@pytest.fixture
def runtime_dir():
    path = Path(tempfile.mkdtemp(prefix="airace-onboard-shadow."))
    try:
        yield path
    finally:
        shutil.rmtree(path)


def safe_config():
    return {
        "link": {"kind": "onboard", "options": {}},
        "web": {"host": "127.0.0.1", "port": 8720},
        "onboard": {
            "shadow": True,
            "motion_output_enabled": False,
            "socket_path": "managed-by-runner",
            "ledger_path": "managed-by-runner",
        },
    }


@pytest.mark.parametrize("mutate, message", [
    (lambda c: c["link"].update(kind="vendor_udp"), "link.kind"),
    (lambda c: c["onboard"].update(shadow=False), "shadow"),
    (lambda c: c["onboard"].update(motion_output_enabled=True), "motion_output_enabled"),
    (lambda c: c["onboard"].update(sdk={"enabled": True}), "forbidden"),
])
def test_refuses_real_or_non_shadow_config_without_rewriting_it(tmp_path, runtime_dir, mutate, message):
    config = safe_config()
    mutate(config)
    source = tmp_path / "unsafe.json"
    source.write_text(json.dumps(config), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        render_shadow_config(source, runtime_dir)

    assert not (runtime_dir / "config.json").exists()
    assert json.loads(source.read_text(encoding="utf-8")) == config


def test_materializes_only_isolated_paths_and_loopback_binding(tmp_path, runtime_dir):
    source = tmp_path / "safe.json"
    source.write_text(json.dumps(safe_config()), encoding="utf-8")
    output = render_shadow_config(source, runtime_dir, port=18720)
    config = json.loads(output.read_text(encoding="utf-8"))
    assert config["link"]["kind"] == "onboard"
    assert config["onboard"]["shadow"] is True
    assert config["onboard"]["motion_output_enabled"] is False
    assert config["onboard"]["ledger_path"] == str(runtime_dir / "tasks.json")
    assert config["onboard"]["socket_path"] == str(runtime_dir / "ingress.sock")
    assert config["web"] == {"host": "127.0.0.1", "port": 18720}
