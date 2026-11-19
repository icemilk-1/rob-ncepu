"""Start the single owner for the onboard Runtime and existing HTTP/WS API."""
import argparse
from pathlib import Path

from host_ui.app.config import Config
from host_ui.app.server import create_app

from .runtime import OnboardNode


def load_onboard_config(config_path):
    """Load the Host-compatible config and select the shared planner path."""
    config = Config.load(Path(config_path))
    config.update({"explore": {"shared_core_enabled": True,
                               "exploration_controller": "legacy"}})
    return config


def build_app(config_path, ledger_path, socket_path, port=8720, node_factory=None):
    """Build the existing API with one lazily-created OnboardNode.

    ``create_app`` owns the Runtime instance and the only tick loop in its
    lifespan. The legacy ``runtime_node`` module delegates here instead of
    constructing a parallel node.
    """
    config = load_onboard_config(config_path)
    config.update({"web": {"host": "127.0.0.1", "port": int(port)}})
    factory = node_factory or (
        lambda cfg: OnboardNode(cfg, str(ledger_path), str(socket_path)))
    app = create_app(config, node_factory=factory)

    @app.get("/api/onboard/latency")
    def latency():
        return app.state.node.latency_snapshot()

    return app


def main(argv=None):
    import fcntl

    parser = argparse.ArgumentParser(
        description="Single-process onboard Runtime HTTP/WS service (shadow)")
    parser.add_argument("--config", required=True)
    parser.add_argument("--port", type=int, default=8720)
    parser.add_argument("--socket", default="/tmp/airace-p6-ingress.sock")
    parser.add_argument("--ledger", default="onboard_data/tasks.json")
    parser.add_argument("--rate", type=float, default=25.0,
                        help="the shared API Runtime loop is fixed at 25 Hz")
    args = parser.parse_args(argv)
    if args.rate != 25.0:
        parser.error("the shared HTTP/WS Runtime loop is fixed at 25 Hz")
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")

    ledger = Path(args.ledger).expanduser().resolve()
    ledger.parent.mkdir(parents=True, exist_ok=True)
    process_lock = ledger.with_suffix(ledger.suffix + ".lock").open("a+")
    try:
        fcntl.flock(process_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        process_lock.close()
        raise RuntimeError("Another onboard runtime owns this mission ledger")

    try:
        import uvicorn
        app = build_app(args.config, str(ledger), args.socket, args.port)
        uvicorn.run(app, host="127.0.0.1", port=args.port, log_level="info")
    finally:
        process_lock.close()


if __name__ == "__main__":
    main()
