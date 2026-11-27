"""Windows entry point for the onboard terminal and legacy host."""
from pathlib import Path
import sys

if not getattr(sys, "frozen", False):
    _root = Path(__file__).resolve().parents[1]
    for _entry in (str(_root / "lite2_sim" / "controllers" / "sensor_capture"), str(_root)):
        if _entry not in sys.path:
            sys.path.insert(0, _entry)

from host_ui import desktop, onboard_terminal

if __name__ == "__main__":
    args = sys.argv[1:]
    if "--windows-host" in args:
        args.remove("--windows-host")
        raise SystemExit(desktop.main(args))
    if "--backend-url" in args:
        raise SystemExit(desktop.main(args))
    raise SystemExit(onboard_terminal.main(args))
