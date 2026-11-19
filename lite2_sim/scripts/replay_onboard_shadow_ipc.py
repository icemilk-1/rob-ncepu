#!/usr/bin/env python3
"""Feed deterministic inputs to the production OnboardNode Unix IPC socket.

Run this next to ``run_onboard_shadow_wsl.sh`` in WSL. It does not implement a
planner: maps, state, execution, localization, sensors, heartbeat and detection
events enter through the real ShadowRosTransport used by OnboardNode.
"""
import argparse
import base64
import json
import os
from pathlib import Path
import select
import signal
import socket
import sys
import time


ROOT = Path(__file__).resolve().parents[2]
SCHEMA = "lite2-onboard-ipc-v1"


class Replay:
    def __init__(self, args):
        self.args = args
        self.channel = None
        self.sequence = 0
        self.buffer = b""
        self.stopping = False
        self.counts = {"sent": {}, "received": {}}
        self.started = time.monotonic()
        self.last_report = self.started
        self.next_map_update = self.started
        self.task_sent = False
        self.output = self._open_output(args.output)

    @staticmethod
    def _open_output(value):
        if value == "-":
            return sys.stdout
        path = (ROOT / value).resolve() if not Path(value).is_absolute() else Path(value).resolve()
        if not path.is_relative_to(ROOT):
            raise ValueError("replay output must remain inside the project folder")
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            raise FileExistsError("refusing to overwrite replay evidence: " + str(path))
        return path.open("x", encoding="utf-8", buffering=1)

    def emit(self, event, **data):
        row = dict(event=event, scenario=self.args.fault,
                   monotonic_s=time.monotonic(), **data)
        self.output.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
        self.output.flush()

    def connect(self):
        channel = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        channel.setblocking(False)
        try:
            channel.connect(self.args.socket)
        except BlockingIOError:
            pass
        except OSError:
            channel.close()
            return False
        _, writable, exceptional = select.select([], [channel], [channel], .5)
        if exceptional or not writable:
            channel.close()
            return False
        error = channel.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
        if error:
            channel.close()
            return False
        self.channel = channel
        self.sequence = 0
        self.buffer = b""
        self.emit("ipc_connected", socket=self.args.socket)
        self.send("map", self.map_payload())
        self.next_map_update = time.monotonic() + self.args.map_period
        self.send("detection", {"detections": [], "source_age_at_ingress_s": 0.0})
        return True

    def send(self, kind, data):
        if self.channel is None:
            return
        now = time.monotonic()
        self.sequence += 1
        envelope = {"schema": SCHEMA, "type": kind, "data": data,
                    "sequence": self.sequence, "received_monotonic_s": now}
        encoded = (json.dumps(envelope, allow_nan=False, separators=(",", ":")) + "\n").encode()
        try:
            self.channel.sendall(encoded)
        except (BlockingIOError, OSError) as error:
            self.emit("ipc_send_error", type=kind, error=str(error))
            self.disconnect("send_error")
            return
        self.counts["sent"][kind] = self.counts["sent"].get(kind, 0) + 1

    def map_payload(self):
        width, height = 60, 40
        occupancy = bytearray(width * height)
        if self.args.map_shape == "blocked":
            for row in range(height):
                occupancy[row * width + 35] = 100
        return {"schema": "lite2-grid-v1", "name": "map", "width": width,
                "height": height, "resolution": .1,
                "origin": {"x": -3.0, "y": -2.0, "yaw_deg": 0.0},
                "row_order": "bottom",
                "data": base64.b64encode(occupancy).decode("ascii"),
                "session_id": 1, "content_revision": 1,
                "map_identity": "m25-shadow-" + self.args.map_shape,
                "source_stamp_s": time.monotonic(), "age_s": 0.0}

    def live_inputs(self, invalid_localization=False):
        now = time.monotonic()
        sample = {"valid": True, "age_s": 0.0, "received_monotonic_s": now}
        state = {"position": [0.0, 0.0, 0.0], "rpy_deg": [0.0, 0.0, 0.0],
                 "velocity_body": [0.0, 0.0, 0.0], "velocity_world": [0.0, 0.0, 0.0],
                 "joystick": [0.0, 0.0, 0.0], "goal_velocity": [0.0, 0.0, 0.0],
                 "basic": 6, "received": now}
        localization = {"valid": not invalid_localization, "exact_tf": not invalid_localization,
                        "x": 0.0, "y": 0.0, "yaw_deg": 0.0, "frame": "map",
                        "age_s": 0.0, "map_correction_valid": not invalid_localization,
                        "map_correction_age_s": 0.0, "graph_active": not invalid_localization,
                        "reason": "replay_injected_invalid_localization" if invalid_localization else ""}
        execution = {"control": {"armed": True, "mode_confirmed": True},
                     "state": {"received": now, "command_received": now, "basic": 6,
                               "rpy_deg": [0.0, 0.0, 0.0], "joystick": [0.0, 0.0, 0.0]}}
        sensors = {"lidar": dict(sample), "depth": dict(sample)}
        for kind, payload in (("state", state), ("localization", localization),
                              ("execution", execution), ("sensors", sensors),
                              ("heartbeat", {"source": "m25_deterministic_replay"})):
            self.send(kind, payload)

    def read_diagnostics(self):
        if self.channel is None:
            return
        readable, _, exceptional = select.select([self.channel], [], [self.channel], 0)
        if exceptional:
            self.disconnect("socket_exception")
            return
        if not readable:
            return
        try:
            chunk = self.channel.recv(65536)
        except (BlockingIOError, OSError):
            return
        if not chunk:
            self.disconnect("peer_closed")
            return
        self.buffer += chunk
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            try:
                envelope = json.loads(line)
            except (ValueError, UnicodeDecodeError):
                self.emit("invalid_diagnostic_json")
                continue
            kind = envelope.get("type", "unknown")
            self.counts["received"][kind] = self.counts["received"].get(kind, 0) + 1
            payload = envelope.get("data") or {}
            if kind == "candidate":
                compact = {key: payload.get(key) for key in
                           ("task_id", "task_state", "linear_m_s", "angular_rad_s",
                            "shadow", "motion_output_enabled", "zero_reason", "authority",
                            "created_monotonic_s", "valid_until_monotonic_s")}
                self.emit("candidate", **compact)
            elif kind == "navigation_path":
                self.emit("navigation_path", frame_id=payload.get("frame_id"),
                          path=payload.get("points", []))
            elif kind == "navigation_status":
                self.emit("navigation_status", active_task_id=payload.get("active_task_id"),
                          tasks=payload.get("tasks", []),
                          last_task_response=payload.get("last_task_response"),
                          motion_output_enabled=payload.get("motion_output_enabled"))
            else:
                self.emit("diagnostic", diagnostic_type=kind, data=payload)

    def disconnect(self, reason):
        if self.channel is not None:
            try:
                self.channel.close()
            finally:
                self.channel = None
            self.emit("ipc_disconnected", reason=reason)

    def stop(self, *_):
        self.stopping = True

    def run(self):
        signal.signal(signal.SIGINT, self.stop)
        signal.signal(signal.SIGTERM, self.stop)
        self.emit("replay_started", duration_s=self.args.duration, fault_after_s=self.args.fault_after,
                  fault_duration_s=self.args.fault_duration, map_shape=self.args.map_shape)
        try:
            next_send = self.started
            while not self.stopping:
                now = time.monotonic()
                elapsed = now - self.started
                if elapsed >= self.args.duration:
                    break
                fault_start = (self.args.fault_after if self.args.fault_after is not None
                               else float("inf"))
                fault_end = fault_start + self.args.fault_duration
                in_fault = fault_start <= elapsed < fault_end
                reconnect_fault = self.args.fault == "disconnect-reconnect" and in_fault
                if reconnect_fault:
                    self.disconnect("injected_disconnect")
                elif self.channel is None:
                    self.connect()
                if self.channel is not None:
                    if now >= self.next_map_update:
                        self.send("map", self.map_payload())
                        self.next_map_update = now + self.args.map_period
                    if self.args.fault == "stop-input" and in_fault:
                        pass
                    elif now >= next_send:
                        invalid = self.args.fault == "invalid-localization" and in_fault
                        self.live_inputs(invalid_localization=invalid)
                        next_send = now + self.args.interval
                    if (self.args.task_id and not self.task_sent
                            and elapsed >= self.args.task_after and not in_fault):
                        self.send("task", {"command": "GOTO", "task_id": self.args.task_id,
                                            "command_id": self.args.command_id,
                                            "x": self.args.task_x, "y": self.args.task_y})
                        self.task_sent = True
                        self.emit("task_submitted", task_id=self.args.task_id,
                                  command_id=self.args.command_id, x=self.args.task_x, y=self.args.task_y)
                self.read_diagnostics()
                if now - self.last_report >= 1.0:
                    self.last_report = now
                    self.emit("replay_progress", elapsed_s=round(elapsed, 3),
                              sent=dict(self.counts["sent"]), received=dict(self.counts["received"]),
                              connected=self.channel is not None, fault_active=in_fault)
                time.sleep(.01)
        finally:
            self.disconnect("replay_stopped")
            self.emit("replay_finished", sent=self.counts["sent"], received=self.counts["received"])
            if self.output is not sys.stdout:
                self.output.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--interval", type=float, default=.1)
    parser.add_argument("--map-period", type=float, default=2.0)
    parser.add_argument("--map-shape", choices=("free", "blocked"), default="free")
    parser.add_argument("--task-id", default=None,
                        help="optionally send one GOTO through the ROS IPC task channel")
    parser.add_argument("--command-id", default="m25-ipc-command")
    parser.add_argument("--task-x", type=float, default=1.0)
    parser.add_argument("--task-y", type=float, default=0.0)
    parser.add_argument("--task-after", type=float, default=1.0)
    parser.add_argument("--fault", choices=("none", "invalid-localization", "stop-input",
                                               "disconnect-reconnect"), default="none")
    parser.add_argument("--fault-after", type=float, default=10.0)
    parser.add_argument("--fault-duration", type=float, default=3.0)
    parser.add_argument("--output", default="-", help="JSONL path within the project, or - for stdout")
    args = parser.parse_args(argv)
    if (args.duration <= 0 or args.interval <= 0 or args.map_period <= 0
            or args.fault_after < 0 or args.fault_duration < 0):
        parser.error("duration/interval must be positive and fault times non-negative")
    if args.fault == "none":
        args.fault_after = None
    if args.task_after < 0:
        parser.error("task-after must be non-negative")
    if not args.task_id and args.command_id != "m25-ipc-command":
        parser.error("command-id requires task-id")
    Replay(args).run()


if __name__ == "__main__":
    main()
