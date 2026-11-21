"""Local ROS ingress and shadow candidate transport with bounded queues."""
from __future__ import annotations

import copy
import json
import math
import os
import socket
import threading
import time
from pathlib import Path

from host_ui.app.transports.base import Transport
from host_ui.app.transports.ros1 import frame_from_state_payload
from host_ui.app.types import GridMap
from lite2_sim.hardware.execution_guard import (
    ONBOARD_MAX_FORWARD_M_S, ONBOARD_MAX_YAW_RAD_S, guarded_velocity,
)


IPC_SCHEMA = "lite2-onboard-ipc-v1"
MAX_LINE_BYTES = 25 * 1024 * 1024


def sample_age(sample, now):
    """Advance a ROS source age using the same robot's monotonic clock."""
    try:
        received = float(sample["received_monotonic_s"])
        age = float(sample["age_s"])
    except (KeyError, TypeError, ValueError):
        return math.inf
    if not all(math.isfinite(value) for value in (received, age, now)) or now < received or age < 0:
        return math.inf
    return age + now - received


def finite_payload(value):
    """Keep absent ages JSON-compatible for the existing HTTP status endpoints."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: finite_payload(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_payload(item) for item in value]
    return value


class ShadowRosTransport(Transport):
    """Expose local ROS data without opening a velocity publisher or SDK socket."""

    kind = "onboard"
    label = "机载 ROS1 · 影子运行"
    capabilities = {"arm": False, "posture": False, "vendor_estop": False,
                    "sensors": False, "mapping": False, "reconnect": True}

    def __init__(self, options, callbacks):
        super().__init__(options, callbacks)
        self.socket_path = str(self.options.get("socket_path", "/tmp/airace-p6-ingress.sock"))
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._connected = False
        self._server = None
        self._peer = None
        self._thread = None
        self._maps = threading.Condition()
        self._pending_map = None
        self._candidate_ready = threading.Condition()
        self._pending_candidate = None
        self._candidate_sequence = 0
        self._pending_diagnostic = {}
        self._diagnostic_cursor = 0
        self._data = {}
        self._state_stamp = 0.
        self._last_sequence = -1
        self._generation = 0
        self.candidate = {}
        self.input_error = ""

    def start(self):
        if not hasattr(socket, "AF_UNIX"):
            raise RuntimeError("Onboard local transport requires Unix domain sockets")
        path = Path(self.socket_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                probe.connect(self.socket_path)
            except ConnectionRefusedError:
                path.unlink()
            else:
                raise RuntimeError("Another onboard runtime owns this socket")
            finally:
                probe.close()
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._server.bind(self.socket_path)
        os.chmod(self.socket_path, 0o600)
        self._server.listen(1)
        self._server.settimeout(.2)
        self._stop.clear()
        self._thread = threading.Thread(target=self._serve, name="onboard-ros-ingress", daemon=True)
        self._thread.start()
        threading.Thread(target=self._map_worker, name="onboard-map-ingress", daemon=True).start()
        threading.Thread(target=self._candidate_worker, name="onboard-candidate", daemon=True).start()

    def _serve(self):
        while not self._stop.is_set():
            try:
                peer, _ = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(.1)
                continue
            peer.settimeout(.2)
            with self._lock:
                self._generation += 1
                self._peer = peer
                self._connected = True
                self._data.clear()
                self._state_stamp = 0.
                self._last_sequence = -1
            buffer = b""
            try:
                while not self._stop.is_set():
                    try:
                        chunk = peer.recv(65536)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buffer += chunk
                    if len(buffer) > MAX_LINE_BYTES:
                        raise ValueError("Oversized local ingress message")
                    while b"\n" in buffer:
                        line, buffer = buffer.split(b"\n", 1)
                        try:
                            self.ingest(json.loads(line))
                        except Exception as error:
                            with self._lock:
                                self.input_error = str(error)
                                self._data["localization"] = {"valid": False, "reason": "invalid_ingress"}
            except Exception as error:
                self.input_error = str(error)
            finally:
                peer.close()
                with self._lock:
                    self._generation += 1
                    self._peer = None
                    self._connected = False
                    self._data.clear()
                    self._state_stamp = 0.

    def ingest(self, envelope):
        if not isinstance(envelope, dict):
            raise ValueError("Invalid onboard ingress envelope")
        if envelope.get("schema") != IPC_SCHEMA:
            raise ValueError("Unsupported onboard ingress schema")
        sequence = envelope["sequence"]
        if not isinstance(sequence, int):
            raise ValueError("Invalid ingress sequence")
        kind, data = envelope["type"], copy.deepcopy(envelope["data"])
        if kind not in ("state", "execution", "map", "localization", "sensors", "heartbeat", "status", "task", "detection"):
            raise ValueError("Unsupported onboard ingress message type")
        if not isinstance(data, dict):
            raise ValueError("Invalid ingress data")
        received = float(envelope["received_monotonic_s"])
        now = time.monotonic()
        if not math.isfinite(received) or not 0 <= now - received <= 10.:
            raise ValueError("Ingress timestamp is outside the robot monotonic clock")
        data.setdefault("received_monotonic_s", received)
        with self._lock:
            if sequence <= self._last_sequence:
                raise ValueError("Reordered or duplicated ingress frame")
            self._last_sequence = sequence
            self.input_error = ""
            if kind != "map":
                self._data[kind] = data
        if kind == "state":
            stamp = float(data.get("received", received))
            if not math.isfinite(stamp) or not 0 <= now - stamp <= 1.5:
                raise ValueError("Invalid vendor state source time")
            frame = frame_from_state_payload(data, stamp, source="onboard_ros")
            if frame is None:
                raise ValueError("Invalid vendor state")
            with self._lock:
                self._state_stamp = stamp
            self.callbacks.on_frame(frame)
        elif kind == "map":
            with self._lock:
                generation = self._generation
            with self._maps:
                self._pending_map = (generation, data)
                self._maps.notify()
        elif kind == "task":
            callback = getattr(self, "task_callback", None)
            if callable(callback):
                callback(data)
        elif kind == "detection":
            callback = getattr(self, "detection_callback", None)
            if callable(callback):
                callback(data)
        elif kind == "heartbeat":
            callback = getattr(self, "heartbeat_callback", None)
            if callable(callback):
                callback()

    def _map_worker(self):
        while not self._stop.is_set():
            with self._maps:
                self._maps.wait_for(lambda: self._pending_map is not None or self._stop.is_set(), timeout=.2)
                pending, self._pending_map = self._pending_map, None
            if pending is None:
                continue
            generation, data = pending
            try:
                grid = GridMap.from_payload(data)
                grid.source_stamp = data.get("source_stamp_s")
                grid.source_age_s = data.get("age_s")
                grid.received_monotonic_s = data["received_monotonic_s"]
                with self._lock:
                    current = self._generation
                if generation != current:
                    continue
                if self.callbacks.on_map:
                    self.callbacks.on_map(grid)
                with self._lock:
                    if generation == self._generation:
                        self._data["map"] = data
            except (ValueError, TypeError, KeyError) as error:
                with self._lock:
                    self._data.pop("map", None)
                    self.input_error = str(error)

    def status(self):
        now = time.monotonic()
        with self._lock:
            # Never copy large grid bytes on a control tick.
            localization = copy.deepcopy(self._data.get("localization", {}))
            sensors = copy.deepcopy(self._data.get("sensors", {}))
            execution = copy.deepcopy(self._data.get("execution", {}))
            status = copy.deepcopy(self._data.get("status", {}))
            grid = self._data.get("map", {})
            map_age = sample_age(grid, now)
            state_age = now - self._state_stamp if self._state_stamp else math.inf
            connected = self._connected and 0 <= state_age <= .3
            candidate = dict(self.candidate)
            error = self.input_error
        localization["age_s"] = sample_age(localization, now)
        correction_age = localization.get("map_correction_age_s")
        received = localization.get("received_monotonic_s")
        if isinstance(correction_age, (int, float)) and isinstance(received, (int, float)):
            correction_age += now - received
        else:
            correction_age = math.inf
        localization["map_correction_age_s"] = correction_age
        localization["valid"] = (localization.get("valid") is True and localization.get("exact_tf") is True
                                  and localization.get("map_correction_valid") is True
                                  and localization.get("graph_active") is True
                                  and localization["age_s"] <= float(
                                      self.options.get("localization_max_age_s", 0.6)))
        if not localization["valid"]:
            localization.setdefault("reason", "stale_or_unmatched_pose")
        for name in ("lidar", "depth"):
            sample = sensors.setdefault(name, {})
            sample["age_s"] = sample_age(sample, now)
            sample["valid"] = sample.get("valid", True) is True and sample["age_s"] <= (.36 if name == "lidar" else .5)
        map_valid = map_age <= float(self.options.get("map_timeout_s", 8.)) and bool(grid)
        return finite_payload(dict(kind=self.kind, label=self.label, connected=connected,
            detail="机载 ROS 数据" if connected else "等待新鲜机载状态", last_frame_age_s=state_age,
            localization=localization, map_health=dict(valid=map_valid, age_s=map_age,
                source_stamp=grid.get("source_stamp_s"), reason="" if map_valid else "stale_map"),
            sensors=sensors, execution=execution, ingress=status, input_error=error,
            candidate=candidate, motion_output_enabled=False, authority="shadow_no_sdk"))

    def input_fault(self, status=None):
        status = status or self.status()
        if not status["connected"]:
            return "stale_state"
        if not status["map_health"]["valid"]:
            return "map_invalid"
        if not status["localization"]["valid"]:
            return "localization_invalid"
        received = status["execution"].get("received_monotonic_s")
        if not isinstance(received, (int, float)) or not 0 <= time.monotonic() - received <= .5:
            return "stale_execution"
        if self.options.get("require_obstacle_guard"):
            guard = status["execution"].get("obstacle_guard") or {}
            if guard.get("calibrated") is not True:
                return "obstacle_calibration_missing"
            if guard.get("input_error"):
                return "obstacle_input_" + str(guard["input_error"])
            if guard.get("reason") in ("stale_observation", "no_observation"):
                return "obstacle_" + str(guard["reason"])
            # "not_evaluated" is expected before the first non-zero command: the
            # bridge evaluates the obstacle gate on every command and fails
            # closed there, so treating it as a pre-arm fault deadlocks arming.
        for sensor in ("lidar", "depth"):
            if not status["sensors"][sensor]["valid"]:
                return "stale_" + sensor
        return ""

    def send_velocity(self, linear_m_s, angular_rad_s):
        now = time.monotonic()
        status = self.status()
        execution = status["execution"]
        control = execution.get("control", {})
        depth = status["sensors"]["depth"]
        depth_time = now - (depth["age_s"] if depth["age_s"] is not None else math.inf)
        linear, angular, bridge_reason = guarded_velocity((linear_m_s, angular_rad_s, now), now,
            execution.get("state", {}), control.get("armed") is True,
            control.get("mode_confirmed") is True, depth_time, self.options.get("limits"))
        reason = self.input_fault(status)
        if reason:
            linear = angular = 0.
        elif bridge_reason != "enabled":
            reason = bridge_reason
        with self._lock:
            self._candidate_sequence += 1
            self.candidate = dict(linear_m_s=linear, angular_rad_s=angular,
                safety_core_suggestion=[float(linear_m_s), float(angular_rad_s)],
                created_monotonic_s=now, valid_until_monotonic_s=now + .2,
                sequence=self._candidate_sequence, shadow=True, motion_output_enabled=False,
                zero_reason=reason, authority="shadow_no_sdk")
            if reason == "localization_invalid":
                localization = status["localization"]
                self.candidate["localization_rejection"] = {
                    key: localization.get(key) for key in
                    ("reason", "detail", "age_s", "exact_tf", "cloud_stamp_s",
                     "map_correction_reason", "graph_activity_age_s")
                }
            context = getattr(self, "candidate_context", None)
            if callable(context):
                details = context()
                self.candidate.update(details)
                if not reason and linear == angular == 0.:
                    self.candidate["zero_reason"] = details.get("safety_core_zero_reason", "zero_suggestion")
            candidate = dict(self.candidate)
        with self._candidate_ready:
            self._pending_diagnostic["candidate"] = candidate
            self._candidate_ready.notify()

    def publish_diagnostic(self, kind, payload):
        if kind not in ("navigation_status", "navigation_path"):
            raise ValueError("unsupported onboard diagnostic type")
        with self._candidate_ready:
            self._pending_diagnostic[kind] = copy.deepcopy(payload)
            self._candidate_ready.notify()

    def _candidate_worker(self):
        while not self._stop.is_set():
            with self._candidate_ready:
                self._candidate_ready.wait_for(lambda: bool(self._pending_diagnostic) or self._stop.is_set(), timeout=.2)
                order = ("candidate", "navigation_status", "navigation_path")
                kind = next((order[(self._diagnostic_cursor + offset) % len(order)]
                             for offset in range(len(order))
                             if order[(self._diagnostic_cursor + offset) % len(order)] in self._pending_diagnostic), None)
                if kind is not None:
                    self._diagnostic_cursor = (order.index(kind) + 1) % len(order)
                candidate = self._pending_diagnostic.pop(kind) if kind else None
            if kind is None:
                continue
            with self._lock:
                peer = self._peer
            if peer is None:
                continue
            envelope = dict(schema=IPC_SCHEMA, type=kind, data=candidate,
                            sequence=candidate.get("sequence", int(time.monotonic()*1e6)),
                            received_monotonic_s=time.monotonic())
            try:
                peer.sendall((json.dumps(envelope, allow_nan=False) + "\n").encode("utf-8"))
            except (OSError, ValueError):
                # Candidate loss cannot block the planner or obtain control authority.
                continue

    def stop(self):
        self.send_velocity(0., 0.)
        self._stop.set()
        with self._lock:
            self._generation += 1
            self._connected = False
            for channel in (self._peer, self._server):
                if channel is not None:
                    channel.close()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.)
        path = Path(self.socket_path)
        if path.exists() and self._server is not None:
            path.unlink()


class OnboardExecutionTransport(ShadowRosTransport):
    """Use the existing ROS inputs and send authorized velocities to the local bridge."""

    label = "机载 ROS1 · 独占控制桥"
    capabilities = dict(ShadowRosTransport.capabilities, arm=True, posture=True, vendor_estop=True)

    def __init__(self, options, callbacks, control_socket):
        super().__init__(options, callbacks)
        self.control_socket = control_socket
        self._control_lock = threading.RLock()
        self._token = None
        self._sequence = 0
        self.last_stop_id = None
        self.control_error = ""
        self.authorization = lambda: False

    #: Control-plane actions may take milliseconds to seconds (disk persistence,
    #: mode handshakes, recovery kickoff). Only velocity keeps the 35 ms budget.
    _CONTROL_TIMEOUTS = {"estop": .5, "reset_estop": 5., "posture": 5.,
                         "recover_motion_host": 5., "status": 1.,
                         "acquire": 2., "prepare": 2., "stop": 1.}

    def _request(self, action, allow_failure=False, **payload):
        message = json.dumps(dict(action=action, **payload), allow_nan=False).encode() + b"\n"
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as channel:
            channel.settimeout(self._CONTROL_TIMEOUTS.get(action, .035))
            channel.connect(self.control_socket)
            channel.sendall(message)
            with channel.makefile("rb") as stream:
                reply = json.loads(stream.readline(4097))
        if not isinstance(reply, dict):
            raise ValueError("invalid_bridge_reply")
        if reply.get("ok") is not True and not allow_failure:
            raise ValueError(str(reply.get("error") or reply.get("message")
                                 or "bridge_rejected"))
        return reply

    def _authorized_request(self, action, **payload):
        self._sequence += 1
        return self._request(action, token=self._token, sequence=self._sequence, **payload)

    def arm(self, timeout_s=None):
        with self._control_lock:
            if self._token is not None:
                return False, "机载控制租约已存在"
            try:
                token = self._request("acquire").get("token")
                if not isinstance(token, str) or len(token) != 48:
                    raise ValueError("invalid_bridge_lease")
                self._token, self._sequence = token, 0
                self.last_stop_id = None
                self._authorized_request("prepare")
                self.control_error = ""
                return True, "已请求机载使能，等待厂商自动模式回执"
            except (OSError, ValueError) as error:
                self.revoke()
                self.control_error = str(error)
                return False, "机载使能被拒绝：" + self.control_error

    def owns_control(self):
        with self._control_lock:
            return self._token is not None

    def bridge_armed(self, status=None):
        status = self.status() if status is None else status
        execution = status["execution"]
        flags = execution.get("control") or {}
        return (self.owns_control() and execution.get("command_source") == "onboard_local"
                and flags.get("armed") is True and flags.get("mode_confirmed") is True)

    def revoke(self):
        with self._control_lock:
            if self._token is None:
                return False
            try:
                self.last_stop_id = self._authorized_request("stop").get("stop_id")
                return True
            except (OSError, ValueError) as error:
                self.control_error = str(error)
                return False
            finally:
                self._token = None

    def emergency_stop(self):
        # Emergency stop remains reachable after local lease cancellation.
        with self._control_lock:
            self._token = None
            try:
                reply = self._request("estop")
                return True, str(reply.get("message", "已请求厂商急停"))
            except (OSError, ValueError) as error:
                return False, str(error)

    def reset_estop(self):
        """Clear the bridge-side estop latch from the console (no active lease)."""
        try:
            reply = self._request("reset_estop", allow_failure=True)
            ok = bool(reply.get("ok"))
            message = str(reply.get("message") or reply.get("error") or "机载急停复位")
            if reply.get("recovery"):
                message += "；检测到固件保护，正在自动恢复运动主机（约 20 秒，期间保持静止）"
            elif ok and reply.get("recovery_reason") not in (
                    "", None, "not_in_protection", "recovery_disabled"):
                message += f"；运动主机恢复未启动：{reply['recovery_reason']}"
            return ok, message
        except (OSError, ValueError) as error:
            return False, str(error)

    def recover_motion_host(self):
        """Explicitly recover a firmware-latched motion host (disarmed only)."""
        try:
            reply = self._request("recover_motion_host", allow_failure=True)
            return bool(reply.get("ok")), str(reply.get("message") or reply.get("error")
                                              or "运动主机恢复")
        except (OSError, ValueError) as error:
            return False, str(error)

    def set_posture(self, action):
        """Ask the bridge for a stand/lie posture change while disarmed."""
        if action not in ("stand", "lie"):
            return False, "姿态动作必须是 stand 或 lie"
        try:
            reply = self._request("posture", target=action, allow_failure=True)
            return bool(reply.get("ok")), str(reply.get("message") or reply.get("error")
                                              or "姿态指令已提交")
        except (OSError, ValueError) as error:
            return False, str(error)

    def status(self):
        status = super().status()
        status.update(motion_output_enabled=True, authority="onboard_bridge", control_error=self.control_error)
        return status

    def send_velocity(self, linear_m_s, angular_rad_s):
        # The ROS ingress still consumes a diagnostic-only candidate. Physical
        # commands travel separately and only during an authorized mission.
        super().send_velocity(linear_m_s, angular_rad_s)
        with self._control_lock:
            if self._token is None:
                return
            status = self.status()
            if self.input_fault(status):
                self.revoke()
                return
            candidate = status["candidate"]
            can_move = self.authorization() and self.bridge_armed(status)
            linear = max(0.0, min(ONBOARD_MAX_FORWARD_M_S, candidate["linear_m_s"])) if can_move else 0.0
            angular = max(-ONBOARD_MAX_YAW_RAD_S, min(ONBOARD_MAX_YAW_RAD_S,
                candidate["angular_rad_s"])) if can_move else 0.0
            try:
                self._authorized_request("velocity", created_monotonic_s=candidate["created_monotonic_s"],
                                         linear_m_s=linear, angular_rad_s=angular)
            except (OSError, ValueError) as error:
                self.revoke()
                self.control_error = str(error)

    def stop(self):
        self.revoke()
        super().stop()
