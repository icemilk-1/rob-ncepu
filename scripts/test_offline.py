"""Run the same offline regressions locally and in CI."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def run(*command):
    subprocess.run(command, cwd=ROOT, check=True)


def main():
    python = sys.executable
    run(python, "-m", "ruff", "check", "host_ui", "lite2_sim", "scripts")
    run(python, "-m", "coverage", "erase")
    scratch = ROOT / "tmp"
    scratch.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="offline-tests-", dir=scratch) as temporary:
        for suite in ("host_ui/tests", "lite2_sim/tests"):
            basetemp = Path(temporary) / Path(suite).parent.name
            run(python, "-m", "coverage", "run", "--append", "-m", "pytest", "-q",
                "--basetemp", str(basetemp), "-m", "not performance", suite)
        run(python, "-m", "pytest", "-q", "-m", "performance", "host_ui/tests")
    for path in sorted((ROOT / "host_ui/tests").glob("*_frontend.cjs")):
        run("node", str(path))
    run(python, "-m", "coverage", "report")


if __name__ == "__main__":
    main()
