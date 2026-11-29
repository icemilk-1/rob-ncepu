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
from lite2_sim.hardware import map_ipc
from lite2_sim.hardware.perception_config import LOCALIZATION_MAX_AGE_S
from lite2_sim.hardware.execution_guard import (
    MAX_FORWARD_ACCEL_M_S2, MAX_YAW_ACCEL_RAD_S2,
    ONBOARD_MAX_FORWARD_M_S, ONBOARD_MAX_YAW_RAD_S, guarded_velocity,
)


IPC_SCHEMA = "lite2-onboard-ipc-v1"
MAX_LINE_BYTES = 25 * 1024 * 1024
# Every input fault holds zero velocity while retaining the operator's control
# lease; only a human disarm or e-stop releases it.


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
                # A closed listener is a terminal transport condition.  The
                # shutdown path already sets _stop; returning here also keeps
                # a failed/replaced Unix socket from spinning forever.
                return
            peer.settimeout(.2)
            buffer = b""
            map_buffer = None
            try:
                if hasattr(os, "posix_fallocate"):
                    try:
                        map_buffer = map_ipc.GridBuffer.create()
                    except OSError:
                        pass  # /dev/shm missing, full or unavailable
                if map_buffer is not None:
                    hello = dict(type=map_ipc.CAPABILITY, data=map_buffer.token)
                    peer.sendall((json.dumps(hello) + "\n").encode("utf-8"))
                with self._lock:
                    self._generation += 1
                    self._peer = peer
                    self._connected = True
                    self._data.clear()
                    self._state_stamp = 0.
                    self._last_sequence = -1
                while not self._stop.is_set():
                    try:
                        chunk = peer.recv(65536)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buffer += chunk
                    while b"\n" in buffer:
                        line, buffer = buffer.split(b"\n", 1)
                        if len(line) > MAX_LINE_BYTES:
                            raise ValueError("Oversized local ingress message")
                        try:
                            self.ingest(json.loads(line), _owned=True, _map_buffer=map_buffer)
                        except Exception as error:
                            with self._lock:
                                self.input_error = str(error)
                                self._data["localization"] = {"valid": False, "reason": "invalid_ingress"}
                    # The cap applies to one frame: complete frames were drained
                    # above, so only an unterminated oversized tail trips it.
                    if len(buffer) > MAX_LINE_BYTES:
                        raise ValueError("Oversized local ingress message")
            except Exception as error:
                self.input_error = str(error)
            finally:
                peer.close()
                if map_buffer is not None:
                    map_buffer.close()
                with self._lock:
                    self._generation += 1
                    self._peer = None
                    self._connected = False
                    self._data.clear()
                    self._state_stamp = 0.

    def ingest(self, envelope, *, _owned=False, _map_buffer=None):
        if not isinstance(envelope, dict):
            raise ValueError("Invalid onboard ingress envelope")
        if envelope.get("schema") != IPC_SCHEMA:
            raise ValueError("Unsupported onboard ingress schema")
        sequence = envelope["sequence"]
        if not isinstance(sequence, int):
            raise ValueError("Invalid ingress sequence")
        kind = envelope["type"]
        data = envelope["data"] if _owned else copy.deepcopy(envelope["data"])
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
            raw = None
            if "shared_map_bytes" in data:
                size = data["shared_map_bytes"]
                if (_map_buffer is None or type(size) is not int or "data" in data
                        or size != int(data["width"]) * int(data["height"])):
                    raise ValueError("Invalid shared map metadata")
                raw = _map_buffer.read_latest(sequence, size)
                if raw is None:
                    return  # a newer map has replaced this snapshot
                _map_buffer.unlink()  # both peers now hold open descriptors
            with self._lock:
                generation = self._generation
            with self._maps:
                self._pending_map = (generation, data, raw)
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
            generation, data, raw = pending
            try:
                grid = GridMap.from_payload(data, raw_data=raw)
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
        with self._lock:
            # Read time after locking so a new sample cannot be newer than now.
            now = time.monotonic()
            # Never deep-copy nested dicts or large grid bytes under _lock:
            # only top-level localization/sensor dicts are mutated below, and
            # finite_payload() constructs fresh dicts/lists on return.
            raw_loc = self._data.get("localization")
            localization = dict(raw_loc) if isinstance(raw_loc, dict) else {}
            raw_sensors = self._data.get("sensors")
            sensors = ({key: (dict(item) if isinstance(item, dict) else item)
                        for key, item in raw_sensors.items()}
                       if isinstance(raw_sensors, dict) else {})
            execution = self._data.get("execution", {})
            status = self._data.get("status", {})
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
        if localization.get("valid") is not True or localization.get("exact_tf") is not True:
            localization["valid"] = False
            localization.setdefault("reason", "no_fresh_timestamp_matched_tf")
        elif localization.get("map_correction_valid") is not True:
            # 位姿有效性只看这一份 map→odom 校正样本自身的质量（接收时新鲜、
            # 无 ROS 时钟跳变）与 TF 年龄。`graph_active` 是建图输入活动的慢
            # 诊断：旧白名单不含现场 frame_id 时它恒为 False，曾被串进 valid，
            # 相当于把定位/运动绑在一个未校准的诊断信号上；现已解耦。
            localization["valid"] = False
            localization["reason"] = localization.get("map_correction_reason") or "map_correction_invalid"
        elif localization["age_s"] > float(
                self.options.get("localization_max_age_s", LOCALIZATION_MAX_AGE_S)):
            localization["valid"] = False
            localization["reason"] = "matched_pose_expired"
        for name in ("lidar", "depth"):
            sample = sensors.setdefault(name, {})
            sample["age_s"] = sample_age(sample, now)
            default_age = .36 if name == "lidar" else .5
            age_limit = float(self.options.get(name + "_max_age_s", default_age))
            sample["valid"] = sample.get("valid", True) is True and sample["age_s"] <= age_limit
        map_valid = map_age <= float(self.options.get("map_timeout_s", 8.)) and bool(grid)
        return finite_payload(dict(kind=self.kind, label=self.label, connected=connected,
            detail="机载 ROS 数据" if connected else "等待新鲜机载状态", last_frame_age_s=state_age,
            localization=localization, map_health=dict(valid=map_valid, age_s=map_age,
                source_stamp=grid.get("source_stamp_s"), reason="" if map_valid else "stale_map"),
            sensors=sensors, execution=execution, ingress=status, input_error=error,
            candidate=candidate, motion_output_enabled=False, authority="shadow_no_sdk"))

    def input_fault(self, status=None, include_motion_guard=False):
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
        if include_motion_guard and self.options.get("require_obstacle_guard"):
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

    def owns_control(self):
        """Shadow transport holds no bridge lease; call sites can ask directly.

        OnboardExecutionTransport overrides this with the real lease check.
        """
        return False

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
        nonzero_request = abs(float(linear_m_s)) > 1e-9 or abs(float(angular_rad_s)) > 1e-9
        reason = self.input_fault(status, include_motion_guard=nonzero_request)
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
                wire = (json.dumps(envelope, allow_nan=False, separators=(",", ":"))
                        + "\n").encode("utf-8")
                # The runtime bounds each diagnostic to 48 KiB. This guard is
                # for mixed rollouts with an ingress that still checks the
                # accumulated buffer against 128 KiB before splitting; such a
                # reader would close the link on a bigger single frame.
                if len(wire) > 64 * 1024:
                    continue
                peer.sendall(wire)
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
        self.reverse_authorization = lambda: False
        self._last_request_s = 0.0
        self._last_loop_request_s = 0.0
        # UI 端到端可调的加速度上限：随每条 velocity 帧下发给桥，桥侧再按硬
        # 上限钳制。默认取桥的硬常量，保证旧行为不变。
        self._motion_limits = {"max_accel_m_s2": float(MAX_FORWARD_ACCEL_M_S2),
                               "max_yaw_accel_rad_s2": float(MAX_YAW_ACCEL_RAD_S2)}
        #: 最近一条真正下发的速度帧（keepalive 零帧不覆盖），供
        #: planner_feedback 上报 sent_*；写点在控制锁内。
        self.last_sent = None
        self._keepalive_stop = threading.Event()
        threading.Thread(target=self._keepalive_loop, name="onboard-lease-keepalive",
                         daemon=True).start()

    #: The bridge holds a 0.75 s control lease and drops back to manual mode when
    #: it expires. A control tick can take longer than that while the exploration
    #: planner recomputes a large map, so a keepalive thread refreshes the lease
    #: with a zero command instead of letting the bridge revoke control. Zero is
    #: also the fail-safe value: it replaces the bridge's stored command, so a
    #: stalled control loop stops the robot instead of leaving the last velocity
    #: running.
    KEEPALIVE_PERIOD_S = 0.05
    KEEPALIVE_GAP_S = 0.12
    #: A keepalive only covers a slow tick, never a dead control loop: once the
    #: loop has been silent for this long the lease is left to expire so the
    #: bridge still drops to manual mode on a real loss of control.
    KEEPALIVE_MAX_HOLD_S = 2.0

    def _keepalive_loop(self):
        while not self._keepalive_stop.wait(self.KEEPALIVE_PERIOD_S):
            self._keepalive_once()

    def _keepalive_once(self):
        with self._control_lock:
            if self._token is None:
                return
            now = time.monotonic()
            if now - self._last_loop_request_s > self.KEEPALIVE_MAX_HOLD_S:
                return
            if now - self._last_request_s < self.KEEPALIVE_GAP_S:
                return
            self._send_control_velocity(0.0, 0.0, now, keepalive=True)

    #: Control-plane actions may take milliseconds to seconds (disk persistence,
    #: mode handshakes, recovery kickoff). Only velocity keeps the 35 ms budget.
    _CONTROL_TIMEOUTS = {"estop": .5, "reset_estop": 5., "posture": 25.,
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

    def _authorized_request(self, action, keepalive=False, **payload):
        self._sequence += 1
        reply = self._request(action, token=self._token, sequence=self._sequence, **payload)
        now = time.monotonic()
        self._last_request_s = now
        if not keepalive:
            self._last_loop_request_s = now
        return reply

    def set_motion_limits(self, limits):
        """Accept host-configured acceleration limits for the next velocity frames.

        Values are clamped to the bridge's hard range; non-finite or non-positive
        input keeps the previous value (never widens a limit by accident).
        """
        def number(value):
            return (isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value))
        with self._control_lock:
            forward = limits.get("max_accel_m_s2", None) if isinstance(limits, dict) else None
            yaw = (limits.get("max_yaw_accel_rad_s2", None)
                   if isinstance(limits, dict) else None)
            if number(forward) and forward > 0:
                self._motion_limits["max_accel_m_s2"] = min(
                    max(float(forward), 0.05), float(MAX_FORWARD_ACCEL_M_S2))
            if number(yaw) and yaw > 0:
                self._motion_limits["max_yaw_accel_rad_s2"] = min(
                    max(float(yaw), 0.10), float(MAX_YAW_ACCEL_RAD_S2))
            return dict(self._motion_limits)

    def _send_control_velocity(self, linear, angular, created, *, keepalive=False):
        def send(v, w, stamp):
            response = self._authorized_request("velocity", keepalive=keepalive,
                                                keepalive_frame=bool(keepalive),
                                                created_monotonic_s=stamp,
                                                linear_m_s=v, angular_rad_s=w,
                                                max_accel_m_s2=self._motion_limits["max_accel_m_s2"],
                                                max_yaw_accel_rad_s2=self._motion_limits[
                                                    "max_yaw_accel_rad_s2"])
            if not keepalive:
                # 只记录真实命令；keepalive 零帧是租约刷新，不是停车。
                self.last_sent = dict(linear_m_s=float(v), angular_rad_s=float(w),
                                      created_monotonic_s=float(stamp),
                                      sent_monotonic_s=time.monotonic())
            return response

        try:
            send(linear, angular, created)
            return
        except (OSError, ValueError) as error:
            detail = str(error)
            if isinstance(error, TimeoutError) or detail == "stale_local_command":
                try:
                    # The first command might have arrived despite the missing
                    # ACK. Supersede it with fresh zero, never replay motion.
                    send(0.0, 0.0, time.monotonic())
                except (OSError, ValueError) as retry_error:
                    detail += "; zero retry: " + str(retry_error)
                else:
                    self.control_error = "velocity_zero_recovered: " + detail
                    return
        self.revoke()
        self.control_error = ("lease_keepalive: " if keepalive else "velocity: ") + detail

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
            candidate = status["candidate"]
            nonzero_request = (abs(float(candidate.get("linear_m_s", 0.0))) > 1e-9 or
                               abs(float(candidate.get("angular_rad_s", 0.0))) > 1e-9)
            input_reason = self.input_fault(status, include_motion_guard=nonzero_request)
            if input_reason:
                # Sticky arming: any input fault zeroes the command but keeps
                # the control lease. Only a human disarm or e-stop releases it;
                # the bridge still fails closed on its own inputs, and the
                # task/operator gates above decide whether motion may resume.
                candidate = dict(candidate, linear_m_s=0.0, angular_rad_s=0.0)
            can_move = self.authorization() and self.bridge_armed(status)
            linear = min(ONBOARD_MAX_FORWARD_M_S, candidate["linear_m_s"]) if can_move else 0.0
            angular = max(-ONBOARD_MAX_YAW_RAD_S, min(ONBOARD_MAX_YAW_RAD_S,
                candidate["angular_rad_s"])) if can_move else 0.0
            if linear < 0.0 and not self.reverse_authorization():
                linear = angular = 0.0
            self._send_control_velocity(linear, angular, candidate["created_monotonic_s"])

    def stop(self):
        self.revoke()
        super().stop()
