"""Windows entry point for the onboard terminal and legacy host."""
import sys
from host_ui import desktop, onboard_terminal

if __name__ == "__main__":
    args = sys.argv[1:]
    if "--windows-host" in args:
        args.remove("--windows-host")
        raise SystemExit(desktop.main(args))
    if "--backend-url" in args:
        raise SystemExit(desktop.main(args))
    raise SystemExit(onboard_terminal.main(args))
