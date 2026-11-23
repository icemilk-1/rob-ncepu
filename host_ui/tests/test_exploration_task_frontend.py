"""Frontend checks for onboard free-exploration task submission."""
from pathlib import Path
import shutil
import subprocess

import pytest


def test_frontend_submits_start_and_translates_safety_reasons():
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node.js is required for frontend exploration checks")
    script = Path(__file__).with_name("exploration_task_frontend.cjs")
    result = subprocess.run([node, str(script)], capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr