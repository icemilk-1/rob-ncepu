import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
DEPLOY = ROOT / "deploy/lite2_autostart"


@pytest.mark.skipif(os.name != "posix" or not shutil.which("bash"), reason="requires Linux Bash")
def test_autostart_shell_syntax_and_unit_rendering(tmp_path):
    for script in DEPLOY.glob("*.sh"):
        subprocess.run(["bash", "-n", str(script)], check=True)
    destination = tmp_path / "units"
    env = {**os.environ, "LITE2_PYTHON": sys.executable}
    subprocess.run(["bash", str(DEPLOY / "install.sh"), "--deploy-root", str(ROOT),
                    "--user", "airace-test", "--render-dir", str(destination)],
                   env=env, check=True)
    assert {path.name for path in destination.iterdir()} == {
        "airace-vendor-bridge.service", "airace-nav-stack.service",
        "airace-web-console.service", "airace-vendor-perception-off.service",
    }
    for path in destination.iterdir():
        unit = path.read_text()
        assert "@DEPLOY_" not in unit and "@CONTROL_SOCKET@" not in unit and "@LITE2_PYTHON@" not in unit
        assert "[Service]" in unit and "ExecStart=" in unit
    web = (destination / "airace-web-console.service").read_text()
    assert "BindsTo=airace-nav-stack.service" in web
    assert "Environment=LITE2_REQUIRE_OBSTACLE_GUARD=0" in web
    assert f"Environment=LITE2_PYTHON={sys.executable}" in web
