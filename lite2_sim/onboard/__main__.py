"""Start the original UI server around the onboard navigation adapter."""
import argparse
import fcntl
from pathlib import Path

from host_ui.app.config import Config
from host_ui.app.server import create_app

from .runtime import OnboardNode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--port", type=int, default=8720)
    parser.add_argument("--socket", default="/tmp/airace-p6-ingress.sock")
    parser.add_argument("--ledger", default="onboard_data/tasks.json")
    args = parser.parse_args()
    ledger = Path(args.ledger).resolve()
    ledger.parent.mkdir(parents=True, exist_ok=True)
    process_lock = ledger.with_suffix(ledger.suffix + ".lock").open("a+")
    try:
        fcntl.flock(process_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        process_lock.close()
        raise RuntimeError("Another onboard runtime owns this mission ledger")
    config = Config.load(Path(args.config))
    config.update({"web": {"host": "127.0.0.1", "port": args.port}})
    app = create_app(config, node_factory=lambda cfg: OnboardNode(cfg, args.ledger, args.socket))
    @app.get("/api/onboard/latency")
    def latency():
        return app.state.node.latency_snapshot()

    import uvicorn

    try:
        uvicorn.run(app, host="127.0.0.1", port=args.port, log_level="info")
    finally:
        process_lock.close()


if __name__ == "__main__":
    main()
