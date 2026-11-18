#!/usr/bin/env python3
"""Official-course acceptance wrapper (simulation only).

Runs official_course check / navigate / explore headless via the locked
.venv-mujoco interpreter and records a summary under docs/acceptance/.
This is SIMULATION acceptance; it does not establish real-robot readiness.
The original dual-scene tools/build_navigation_acceptance.py is unchanged and
still requires the old workspace's custom scenes.
"""
import datetime
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "lite2_sim"


def venv_python():
    for rel in (".venv-mujoco/Scripts/python.exe", ".venv-mujoco/bin/python"):
        p = PKG / rel
        if p.exists():
            return p
    raise SystemExit("Missing .venv-mujoco; create it per simulation/README.md")


def latest_run():
    runs = sorted((PKG / "runs").glob("mujoco_*"))
    return runs[-1] if runs else None


def run_step(py, label, extra):
    cmd = [str(py), str(PKG / "run_mujoco.py"), "--scene", "official_course",
           "--headless"] + extra
    proc = subprocess.run(cmd, cwd=str(ROOT))
    run_dir = latest_run()
    verification = {}
    if run_dir and (run_dir / "navigation_verification.json").exists():
        verification = json.loads(
            (run_dir / "navigation_verification.json").read_text(encoding="utf-8"))
    return {
        "step": label,
        "command": cmd,
        "exit_code": proc.returncode,
        "run_dir": str(run_dir) if run_dir else None,
        "result": verification.get("result"),
        "verification": verification,
    }


def main():
    py = venv_python()
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    steps = [
        run_step(py, "check", ["--check"]),
        run_step(py, "navigate", ["--navigate", "--goal-x", "1.5", "--goal-y", "1"]),
        run_step(py, "explore", ["--explore"]),
    ]
    summary = {
        "kind": "official_course_simulation_acceptance",
        "timestamp": ts,
        "workspace": str(ROOT),
        "note": "Simulation only; real-robot motion acceptance is NOT established.",
        "all_passed": all(s["exit_code"] == 0 for s in steps),
        "steps": steps,
    }
    out_dir = ROOT / "docs" / "acceptance"
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"official_migration_{ts}.json"
    out.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: summary[k] for k in ("all_passed", "timestamp")}, indent=2))
    for s in steps:
        print(f"  {s['step']:9} exit={s['exit_code']} result={s['result']} run={s['run_dir']}")
    print(f"Summary: {out}")
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())