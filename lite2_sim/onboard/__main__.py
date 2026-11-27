"""Start the single owner for the onboard Runtime and existing HTTP/WS API."""
import argparse
import json
import logging
import os
from pathlib import Path
import sys
import time

_REPO_ROOT = Path(__file__).resolve().parents[2]
for _entry in (str(_REPO_ROOT / "lite2_sim" / "controllers" / "sensor_capture"), str(_REPO_ROOT)):
    if _entry not in sys.path:
        sys.path.insert(0, _entry)

from host_ui.app.config import Config
from host_ui.app.server import create_app
from lite2_sim.hardware.perception_config import load as load_perception_config

from .runtime import OnboardNode


def resolve_runtime_lock_path() -> Path:
    """Return the one lock path shared by all onboard Runtime entry points."""
    override = os.getenv("LITE2_RUNTIME_LOCK", "").strip()
    if override:
        return Path(override).expanduser()
    state_home = os.getenv("XDG_STATE_HOME", "").strip()
    root = Path(state_home).expanduser() if state_home else Path.home() / ".local" / "state"
    return root / "airace" / "onboard-runtime.lock"


def resolve_mode(mode_arg, control_socket, config):
    """Resolve and validate shadow/execute mode without changing legacy defaults."""
    has_socket = bool(control_socket)
    inferred = "execute" if has_socket else "shadow"
    mode = str(mode_arg).strip().lower() if mode_arg else inferred
    if mode not in ("execute", "shadow"):
        raise ValueError("mode must be execute or shadow")
    if mode == "execute" and not has_socket:
        raise ValueError("execute mode requires --control-socket")
    if mode == "shadow" and has_socket:
        raise ValueError("shadow mode cannot use --control-socket")
    configured_shadow = config.get("onboard.shadow", None)
    configured_output = config.get("onboard.motion_output_enabled", None)
    if configured_shadow is not None and bool(configured_shadow) != (mode == "shadow"):
        raise ValueError("onboard.shadow conflicts with resolved mode")
    if configured_output is not None and bool(configured_output) != (mode == "execute"):
        raise ValueError("onboard.motion_output_enabled conflicts with resolved mode")
    return mode


def _acquire_runtime_lock(path, mode, config_path):
    import fcntl

    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    try:
        path.parent.chmod(0o700)
    except OSError:
        pass
    handle = path.open("a+")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        raise RuntimeError("Another onboard runtime owns this robot: %s" % path)
    handle.seek(0)
    handle.truncate()
    json.dump(dict(pid=os.getpid(), started_at=time.time(), mode=mode,
                   config_path=str(Path(config_path).expanduser().resolve())), handle)
    handle.write("\n")
    handle.flush()
    return handle


def load_onboard_config(config_path):
    """Load the Host-compatible config and preserve the selected planner."""
    config = Config.load(Path(config_path))
    perception = load_perception_config()
    # Config.normalize() materializes built-in perception defaults, so read
    # only an explicitly supplied file section here; otherwise it would mask
    # values from the shared perception.json.
    explicit_perception = {}
    try:
        raw = json.loads(Path(config_path).read_text(encoding="utf-8"))
        if isinstance(raw, dict) and isinstance(raw.get("perception"), dict):
            explicit_perception = raw["perception"]
    except (OSError, ValueError, TypeError):
        pass
    perception.update(explicit_perception)
    for key, env_name in (("map_topic", "AIRACE_MAP_TOPIC"),
                          ("depth_topic", "AIRACE_ONBOARD_DEPTH_TOPIC"),
                          ("lidar_topic", "AIRACE_LIDAR_TOPIC"),
                          ("obstacle_topic", "AIRACE_OBSTACLE_TOPIC")):
        value = os.getenv(env_name, "").strip()
        if value:
            perception[key] = value
    for key, env_name in (("depth_max_age_s", "AIRACE_DEPTH_MAX_AGE_S"),
                          ("lidar_max_age_s", "AIRACE_LIDAR_MAX_AGE_S"),
                          ("map_correction_max_age_s", "AIRACE_MAP_CORRECTION_MAX_AGE_S")):
        value = os.getenv(env_name, "").strip()
        if value:
            perception[key] = value
    config.update({"perception": perception})
    return config


def _web_env_overrides(port):
    """LAN exposure knobs: bind host, token, Origin allow-list, auth bypass.

    The defaults are the safe ones: loopback bind, no anonymous network access.
    A deployment that binds a non-loopback address must also supply
    ``LITE2_WEB_TOKEN`` (the server refuses to start otherwise).
    """
    overrides = {
        "host": os.getenv("LITE2_WEB_HOST", "127.0.0.1"),
        "port": int(port),
        "allow_unauthenticated_network":
            os.getenv("LITE2_WEB_ALLOW_UNAUTH", "false").lower() == "true",
    }
    token = os.getenv("LITE2_WEB_TOKEN", "").strip()
    if token:
        overrides["token"] = token
    origins = os.getenv("LITE2_WEB_ALLOWED_ORIGINS", "")
    if origins.strip():
        overrides["allowed_origins"] = [item.strip() for item in origins.split(",") if item.strip()]
    return overrides


def build_app(config_path, ledger_path, socket_path, port=8720, node_factory=None,
              control_socket=None, mode=None):
    """Build the existing API with one lazily-created OnboardNode.

    ``create_app`` owns the Runtime instance and the only tick loop in its
    lifespan. The legacy ``runtime_node`` module delegates here instead of
    constructing a parallel node.
    """
    config = load_onboard_config(config_path)
    resolve_mode(mode, control_socket, config)
    config.update({"web": _web_env_overrides(port)})
    factory = node_factory or (
        lambda cfg: OnboardNode(cfg, str(ledger_path), str(socket_path), control_socket=control_socket))
    web_dir = os.getenv("LITE2_CONSOLE_DIR")
    app = create_app(config, node_factory=factory,
                     web_dir=Path(web_dir) if web_dir else None)

    @app.get("/api/onboard/latency")
    def latency():
        return app.state.node.latency_snapshot()

    return app


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Single-process onboard Runtime HTTP/WS service")
    parser.add_argument("--config", required=True)
    parser.add_argument("--port", type=int, default=8720)
    parser.add_argument("--socket", default="/tmp/airace-p6-ingress.sock")
    parser.add_argument("--control-socket", help="Explicitly use the local execution bridge")
    parser.add_argument("--mode", choices=("execute", "shadow"), default=None)
    parser.add_argument("--ledger", default="onboard_data/tasks.json")
    parser.add_argument("--rate", type=float, default=25.0,
                        help="the shared API Runtime loop is fixed at 25 Hz")
    args = parser.parse_args(argv)
    if args.rate != 25.0:
        parser.error("the shared HTTP/WS Runtime loop is fixed at 25 Hz")
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    if args.control_socket and (not Path(args.control_socket).is_absolute()
                                or Path(args.control_socket).resolve() == Path(args.socket).resolve()):
        parser.error("the control socket must be an absolute path separate from ROS ingress")

    config = load_onboard_config(args.config)
    try:
        mode = resolve_mode(args.mode, args.control_socket, config)
    except ValueError as error:
        parser.error(str(error))

    runtime_lock = None
    try:
        runtime_lock = _acquire_runtime_lock(resolve_runtime_lock_path(), mode, args.config)
    except RuntimeError:
        raise

    ledger = Path(args.ledger).expanduser().resolve()
    ledger.parent.mkdir(parents=True, exist_ok=True)
    process_lock = ledger.with_suffix(ledger.suffix + ".lock").open("a+")
    try:
        import fcntl
        fcntl.flock(process_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        process_lock.close()
        if runtime_lock is not None:
            runtime_lock.close()
        raise RuntimeError("Another onboard runtime owns this mission ledger")

    try:
        import uvicorn
        app = build_app(args.config, str(ledger), args.socket, args.port,
                        control_socket=args.control_socket, mode=mode)
        obstacle_mode = ("motion_guard" if mode == "execute" and os.getenv("LITE2_REQUIRE_OBSTACLE_GUARD", "1") != "0"
                         else "diagnostic_only")
        logging.getLogger(__name__).info(
            "onboard runtime: mode=%s pid=%s config=%s host=%s port=%s ledger=%s ingress_socket=%s "
            "control_socket=%s runtime_lock=%s rate=25.0 depth_topic=%s obstacle_mode=%s",
            mode, os.getpid(),
            Path(args.config).expanduser().resolve(), os.getenv("LITE2_WEB_HOST", "127.0.0.1"), args.port,
            ledger, args.socket, args.control_socket or "-", resolve_runtime_lock_path(),
            config.get("perception.depth_topic", ""),
            obstacle_mode)
        uvicorn.run(app, host=os.getenv("LITE2_WEB_HOST", "127.0.0.1"),
                    port=args.port, log_level="info")
    finally:
        process_lock.close()
        if runtime_lock is not None:
            runtime_lock.close()


if __name__ == "__main__":
    main()
