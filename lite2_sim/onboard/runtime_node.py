"""Standalone Python 3 control loop; ROS1 transport is the local ingress process."""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

from host_ui.app.config import Config
from .runtime import OnboardNode
from .transport import finite_payload


def load_onboard_config(path):
    config = Config.load(path)
    # The Host file may contain its own controller selection.
    config.update({"explore": {"shared_core_enabled": True, "exploration_controller": "legacy"}})
    return config


def main():
    import fcntl
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--socket", default="/tmp/airace-p6-ingress.sock")
    parser.add_argument("--ledger", default="onboard_data/tasks.json")
    parser.add_argument("--rate", type=float, default=20.0)
    args = parser.parse_args()
    if not math.isfinite(args.rate) or not 1.0 <= args.rate <= 50.0:
        raise ValueError("rate must be between 1 and 50 Hz")

    ledger_path = Path(args.ledger).resolve()
    ledger_path.parent.mkdir(parents=True, exist_ok=True)
    lock = ledger_path.with_suffix(ledger_path.suffix + ".lock").open("a+")
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise RuntimeError("Another onboard UI/runtime owns this mission ledger")

    config = load_onboard_config(Path(args.config))
    node = OnboardNode(config, str(ledger_path), args.socket)
    ok, message = node.connect("onboard")
    if not ok:
        lock.close()
        raise RuntimeError(message)
    node.transport.detection_callback = node.receive_detection
    period = 1.0 / args.rate
    next_tick = next_status = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            node.tick(now)
            if now >= next_status:
                next_status = now + .2
                task = node.transport
                grid = node.map
                status = dict(node.task_snapshot(), nav=node.nav.snapshot().as_dict(),
                              pose=node.map_pose(), map=grid.describe() if grid else None,
                              candidate=dict(task.candidate), last_task_response=node.last_task_response,
                              control_samples=node._latency[-10:], motion_output_enabled=False)
                task.publish_diagnostic("navigation_status", finite_payload(status))
                task.publish_diagnostic("navigation_path", dict(
                    frame_id=grid.name if grid is not None else "map", points=node.plan_preview()))
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all("onboard_navigation_shutdown")
        node.shutdown()
        lock.close()


if __name__ == "__main__":
    main()
