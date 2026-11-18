#!/usr/bin/env python3
"""Environment check for the clean Lite2 workspace (official-only simulation)."""
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "lite2_sim"
HOST = ROOT / "host_ui"
MJB = ROOT / "resources/training-package-v8/robotics-bench-go2-competition-training-resources/scene/mujoco/competition-course.mjb"


def main():
    rows = []

    def check(name, ok, detail=""):
        rows.append((name, bool(ok), detail))

    check("python>=3.10", sys.version_info >= (3, 10), sys.version.split()[0])
    check("git", shutil.which("git") is not None)
    check("uv", shutil.which("uv") is not None)
    check("lite2_sim package.xml", (PKG / "package.xml").exists())
    check("host_ui sibling config", (HOST / "config.json").exists(),
          "onboard_navigation.launch default ../host_ui/config.json")
    check("official_course config", (PKG / "config" / "official_course.json").exists())
    check("official competition-course.mjb", MJB.exists())
    check("run_mujoco entry", (PKG / "run_mujoco.py").exists())
    check("rescue_vision weights", (ROOT / "research/rescue_vision/weights/yolov8n_hslvision.pt").exists())
    check("onboard launch", (PKG / "launch/onboard_navigation.launch").exists())
    check("rescue_vision launch", (PKG / "launch/rescue_vision.launch").exists())
    check("dynamic_mapping nested pkg", (PKG / "ros1_dynamic_mapping/CMakeLists.txt").exists())
    venv_py = PKG / ".venv-mujoco/Scripts/python.exe"
    if not venv_py.exists():
        venv_py = PKG / ".venv-mujoco/bin/python"
    check("mujoco venv (3.12)", venv_py.exists(), str(venv_py))
    check("custom maps excluded", not (PKG / "config/sensor_lab.json").exists()
          and not (PKG / "worlds").exists())

    width = max(len(n) for n, _, _ in rows)
    missing = 0
    for name, ok, detail in rows:
        status = "PASS" if ok else "MISSING"
        if not ok:
            missing += 1
        print(f"[{status:7}] {name:<{width}}  {detail}")
    print(f"\n{len(rows) - missing}/{len(rows)} checks passed.")
    return 0 if missing == 0 else 1


if __name__ == "__main__":
    sys.exit(main())