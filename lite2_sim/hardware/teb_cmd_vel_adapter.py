"""TEB `cmd_vel` relay: the onboard-side half of the move_base/TEB migration.

The adapter is a Unix-socket *server*. The onboard runtime (the single client)
sends goals and cancels; the adapter forwards them to `move_base` through an
action client and streams `Twist` frames published by TEB back as JSON lines.
The wire protocol mirrors :mod:`lite2_sim.onboard.planner_suggestion` -- one JSON
object per line, same message names -- so the runtime side stays uniform.

Safety contract:

* The adapter only *subscribes* ``/airace/teb/cmd_vel``. It never publishes a velocity
  topic, never opens the bridge control socket and never talks to the SDK.
  The runtime still owns SafetyCore, the lease and the bridge watchdog.
* Velocity frames are clamped and non-finite frames are dropped. Heartbeats
  report socket liveness only. Missing Twist frames still expire in the runtime.
* One client at a time (``listen(1)``). A reconnect gets a fresh sequence
  baseline, so a restarted runtime never collides with old sequence numbers.

The protocol/validation core below is ROS-free and uses only Python 2.7/3
compatible syntax so Windows Python 3 tests can import it; every ``rospy`` /
``actionlib`` import lives inside :func:`main`.
"""
import errno
import json
import math
import os
import socket
import threading
import time
from collections import deque

#: move_base action-goal states (actionlib GoalStatus codes, kept here so the
#: mapping is testable without importing actionlib).
GOAL_STATUS_NAMES = {
    0: "PENDING",
    1: "ACTIVE",
    2: "PREEMPTED",
    3: "SUCCEEDED",
    4: "ABORTED",
    5: "REJECTED",
    6: "PREEMPTING",
    7: "RECALLING",
    8: "RECALLED",
    9: "LOST",
}

REJECT_NOTES_MAX = 8
MAX_LINE_BYTES = 1024 * 1024
HEARTBEAT_INTERVAL_S = 1.0


def _now():
    """Monotonic seconds where available; wall clock on Python 2.7.

    Only ages for diagnostics are derived from this clock -- the runtime owns
    the authoritative stale decision -- so the wall-clock fallback cannot
    weaken a safety gate.
    """
    func = getattr(time, "monotonic", None)
    return func() if func is not None else time.time()


def _daemon_thread(target, name):
    thread = threading.Thread(target=target, name=name)
    thread.daemon = True  # Thread(daemon=...) only exists on Python 3.3+
    return thread


def goal_status_name(code):
    """Map an actionlib GoalStatus code to the wire ``STATUS_*`` string."""
    try:
        code = int(code)
    except (TypeError, ValueError):
        return "STATUS_UNKNOWN"
    return "STATUS_" + GOAL_STATUS_NAMES.get(code, "UNKNOWN_%d" % code)


def _finite(value):
    # Python 2.7 lacks math.isfinite; isinf/isnan exist on both runtimes.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    value = float(value)
    return not (math.isinf(value) or math.isnan(value))


def quaternion_from_yaw(yaw):
    """Return ``(x, y, z, w)`` for a planar yaw rotation (testable, ROS-free)."""
    half = float(yaw) * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


class TebRelayCore(object):
    """Wire protocol and validation for the TEB relay, without ROS or sockets.

    The server calls :meth:`parse_request` for every line the runtime sends
    and :meth:`build_cmd_vel` / :meth:`build_result` for every frame going the
    other way. Sequence numbers belong to one client connection and restart
    from 0 on reconnect (:meth:`reset_stream`).
    """

    def __init__(self, max_linear_m_s=0.35, min_linear_m_s=-0.10,
                 max_angular_rad_s=0.25, monotonic=None):
        self.max_linear_m_s = abs(float(max_linear_m_s))
        self.min_linear_m_s = min(0.0, float(min_linear_m_s))
        self.max_angular_rad_s = abs(float(max_angular_rad_s))
        self._monotonic = monotonic if callable(monotonic) else _now
        self._lock = threading.RLock()
        self._next_seq = 0
        self._last_sent_cmd_vel = 0.0
        self._sent = 0
        self._dropped = 0
        self._clamped = 0
        self._rejected_requests = 0
        self._notes = deque(maxlen=REJECT_NOTES_MAX)

    # ------------------------------------------------------------ runtime -> adapter
    def reset_stream(self):
        """New client connection: restart the outgoing sequence from 0."""
        with self._lock:
            self._next_seq = 0

    def _reject(self, reason):
        with self._lock:
            self._rejected_requests += 1
            self._notes.append({"source": "request", "status": reason,
                                "stamp_monotonic": self._monotonic()})
        return {"action": "reject", "reason": reason}

    def parse_request(self, line):
        """Parse one request line into ``goal`` / ``cancel`` / ``reject``."""
        try:
            message = json.loads(line.decode("utf-8") if isinstance(line, bytes) else line)
        except (UnicodeDecodeError, ValueError):
            return self._reject("bad_json")
        if not isinstance(message, dict):
            return self._reject("not_an_object")
        kind = message.get("type")
        if kind == "cancel":
            return {"action": "cancel"}
        if kind != "goal":
            return self._reject("unsupported_type")
        x, y = message.get("x"), message.get("y")
        if not (_finite(x) and _finite(y)):
            return self._reject("goal_fields_invalid")
        yaw = message.get("yaw")
        if yaw is not None and not _finite(yaw):
            return self._reject("goal_yaw_invalid")
        request = {"action": "goal", "x": float(x), "y": float(y),
                   "yaw": None if yaw is None else float(yaw)}
        if "goal_id" in message:
            goal_id = message["goal_id"]
            if not isinstance(goal_id, type(u"")) or not 0 < len(goal_id) <= 64:
                return self._reject("goal_id_invalid")
            request["goal_id"] = goal_id
        return request

    # ------------------------------------------------------------ adapter -> runtime
    def _clamp(self, value, low, high):
        if value < low:
            return low, True
        if value > high:
            return high, True
        return value, False

    def build_cmd_vel(self, linear, angular):
        """Clamp one Twist into a wire frame.

        Returns ``(payload, reason)``: ``payload`` is ``None`` when the frame
        is dropped (non-finite input), otherwise it carries the next sequence
        number. Out-of-envelope values are clamped, never passed through, and
        counted so field logs can show how often TEB exceeded the envelope.
        """
        if not (_finite(linear) and _finite(angular)):
            with self._lock:
                self._dropped += 1
                self._notes.append({"source": "cmd_vel", "status": "nonfinite",
                                    "stamp_monotonic": self._monotonic()})
            return None, "nonfinite"
        linear, linear_clamped = self._clamp(
            float(linear), self.min_linear_m_s, self.max_linear_m_s)
        angular, angular_clamped = self._clamp(
            float(angular), -self.max_angular_rad_s, self.max_angular_rad_s)
        with self._lock:
            if linear_clamped or angular_clamped:
                self._clamped += 1
            payload = {"type": "cmd_vel", "linear": linear,
                       "angular": angular, "seq": self._next_seq}
            self._next_seq += 1
            self._sent += 1
            self._last_sent_cmd_vel = self._monotonic()
        return payload, ""

    def build_result(self, status):
        return {"type": "result", "status": str(status or "unknown")}

    def build_status(self, state, goal_id=None, age_s=None, cmd_frames=None,
                     cmd_vel_age_s=None, goal_age_s=None, final=None):
        """Diagnostic frame: move_base action state, goal age and cmd_vel count.

        Deliberately separate from ``cmd_vel``/``result``: it never arms or
        disarms the runtime watchdog and never carries a velocity. The optional
        fields are only written when the caller supplies them, so frames built
        without them keep the historical shape byte for byte.
        """
        payload = {"type": "status", "state": str(state or "unknown"),
                   "age_s": (None if age_s is None else round(float(age_s), 3)),
                   "cmd_frames": cmd_frames}
        if goal_id is not None:
            payload["goal_id"] = goal_id
        if cmd_vel_age_s is not None:
            payload["cmd_vel_age_s"] = round(float(cmd_vel_age_s), 3)
        if goal_age_s is not None:
            payload["goal_age_s"] = round(float(goal_age_s), 3)
        if final is not None:
            payload["final"] = bool(final)
        return payload

    def take_notes(self):
        with self._lock:
            notes = list(self._notes)
            self._notes.clear()
            return notes

    def status(self):
        with self._lock:
            age = (self._monotonic() - self._last_sent_cmd_vel
                   if self._last_sent_cmd_vel > 0.0 else None)
            return {"sent": self._sent, "dropped": self._dropped,
                    "clamped": self._clamped,
                    "rejected_requests": self._rejected_requests,
                    "next_seq": self._next_seq,
                    "cmd_vel_age_s": None if age is None else round(age, 3),
                    "limits": {"max_linear_m_s": self.max_linear_m_s,
                               "min_linear_m_s": self.min_linear_m_s,
                               "max_angular_rad_s": self.max_angular_rad_s}}


class TebRelayServer(object):
    """Unix-socket relay server: runtime in, ``/airace/teb/cmd_vel`` frames out.

    ``on_goal(x, y, yaw_or_none[, goal_id])`` and ``on_cancel()`` are invoked from the
    reader thread when the runtime requests a move_base action; they must not
    publish velocity. ``listener_factory`` is a test seam that returns an
    object with ``settimeout``/``listen``/``accept``/``close``.
    """

    def __init__(self, socket_path, core=None, on_goal=None, on_cancel=None,
                 listener_factory=None, monotonic=None):
        self.socket_path = str(socket_path)
        self.core = core if core is not None else TebRelayCore()
        self.on_goal = on_goal
        self.on_cancel = on_cancel
        self._listener_factory = listener_factory
        self._monotonic = monotonic if callable(monotonic) else _now
        self._lock = threading.RLock()
        self._listener = None
        self._client = None
        self._thread = None
        self._stop = threading.Event()
        self._owns_path = listener_factory is None
        self._connections = 0
        self._dropped_no_client = 0
        self._last_error = ""

    # ------------------------------------------------------------------ lifecycle
    def _open_listener(self):
        path = self.socket_path
        if os.path.exists(path):
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                probe.connect(path)
            except (IOError, OSError) as error:
                # Py2 socket.error is an IOError, not an OSError, so both must
                # be listed. Only a stale path may be removed.
                if getattr(error, "errno", None) in (errno.ECONNREFUSED,
                                                     errno.ENOENT):
                    os.unlink(path)
                else:
                    raise RuntimeError("Another TEB relay owns %s: %s"
                                       % (path, error))
            else:
                raise RuntimeError("Another TEB relay owns %s" % path)
            finally:
                probe.close()
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        listener.bind(path)
        if hasattr(os, "chmod"):
            os.chmod(path, 0o600)
        listener.listen(1)
        return listener

    def start(self):
        with self._lock:
            if self._thread is not None:
                return
            listener = (self._listener_factory() if self._listener_factory
                        else self._open_listener())
            listener.settimeout(0.2)
            self._listener = listener
            self._stop.clear()
            self._thread = _daemon_thread(self._accept_loop, "teb-cmd-vel-accept")
            self._thread.start()

    def stop(self):
        self._stop.set()
        with self._lock:
            client, self._client = self._client, None
            listener, self._listener = self._listener, None
        for handle in (client, listener):
            if handle is not None:
                try:
                    handle.close()
                except (IOError, OSError):
                    pass
        if self._owns_path:
            try:
                if os.path.exists(self.socket_path):
                    os.unlink(self.socket_path)
            except (IOError, OSError):
                pass
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    # ------------------------------------------------------------------ serving
    def _accept_loop(self):
        while not self._stop.is_set():
            with self._lock:
                listener = self._listener
            if listener is None:
                return
            try:
                client, _ = listener.accept()
            except socket.timeout:
                continue
            except (IOError, OSError) as error:
                if not self._stop.is_set():
                    self._last_error = "accept:%s" % error
                return
            try:
                client.settimeout(0.2)
            except (IOError, OSError):
                pass
            with self._lock:
                # One client owns the line at a time; a reconnect restarts the
                # outgoing sequence so the runtime can treat it as a new stream.
                self._client = client
                self._connections += 1
                self.core.reset_stream()
            self._serve_client(client)

    def _serve_client(self, client):
        buffer = b""
        next_heartbeat = 0.0
        try:
            while not self._stop.is_set():
                now = _now()
                if now >= next_heartbeat:
                    # Transport liveness has no goal ID, velocity or sequence.
                    if not self.send({"type": "heartbeat"}):
                        break
                    next_heartbeat = now + HEARTBEAT_INTERVAL_S
                try:
                    chunk = client.recv(4096)
                except socket.timeout:
                    continue
                except (IOError, OSError) as error:
                    self._last_error = "recv:%s" % error
                    break
                if not chunk:
                    break
                buffer += chunk
                if len(buffer) > MAX_LINE_BYTES:
                    self._last_error = "oversized_line"
                    break
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    self._dispatch(line)
        finally:
            with self._lock:
                if self._client is client:
                    self._client = None
            try:
                client.close()
            except (IOError, OSError):
                pass

            self._cancel_goal()

    def _cancel_goal(self):
        if self.on_cancel is not None:
            try:
                self.on_cancel()
            except Exception as error:  # noqa: BLE001
                self._last_error = "cancel_callback:%s" % error

    def _dispatch(self, line):
        action = self.core.parse_request(line)
        kind = action.get("action")
        if kind == "goal":
            callback = self.on_goal
            if callback is None:
                self.core._reject("goal_handler_missing")
                return
            try:
                args = (action["x"], action["y"], action["yaw"])
                if "goal_id" in action:
                    args += (action["goal_id"],)
                callback(*args)
            except Exception as error:  # noqa: BLE001 - never kill the reader
                self._last_error = "goal_callback:%s" % error
                self.send_result("goal_handler_error", action.get("goal_id"))
        elif kind == "cancel":
            self._cancel_goal()

    def send(self, payload):
        data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self._lock:
            client = self._client
            if client is None:
                self._dropped_no_client += 1
                return False
            try:
                client.sendall(data)
                return True
            except (IOError, OSError) as error:
                self._last_error = "send:%s" % error
                if self._client is client:
                    self._client = None
                try:
                    client.close()
                except (IOError, OSError):
                    pass
                self._dropped_no_client += 1
                return False

    def send_cmd_vel(self, linear, angular, goal_id=None):
        """Publish one ``/airace/teb/cmd_vel`` frame to the runtime; False when dropped."""
        payload, _ = self.core.build_cmd_vel(linear, angular)
        if payload is None:
            return False
        if goal_id is not None:
            payload["goal_id"] = goal_id
        return self.send(payload)

    def send_result(self, status, goal_id=None):
        payload = self.core.build_result(status)
        if goal_id is not None:
            payload["goal_id"] = goal_id
        return self.send(payload)

    def send_status(self, state, goal_id=None, age_s=None, cmd_frames=None,
                    cmd_vel_age_s=None, goal_age_s=None, final=None):
        return self.send(self.core.build_status(
            state, goal_id=goal_id, age_s=age_s, cmd_frames=cmd_frames,
            cmd_vel_age_s=cmd_vel_age_s, goal_age_s=goal_age_s, final=final))

    def status(self):
        with self._lock:
            state = {"connected": self._client is not None,
                     "socket_path": self.socket_path,
                     "connections": self._connections,
                     "dropped_no_client": self._dropped_no_client,
                     "last_error": self._last_error}
        state.update(self.core.status())
        return state


# ---------------------------------------------------------------------------- ROS side
def main(argv=None):
    """ROS Melodic entry point (Python 2.7). ROS imports stay in here."""
    import rospy  # noqa: F401 - lazy so the core is testable off-robot
    import actionlib
    from actionlib_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

    rospy.init_node("teb_cmd_vel_adapter")

    socket_path = rospy.get_param("~socket_path", "/dev/shm/airace-teb.sock")
    max_linear = float(rospy.get_param("~max_linear_m_s", 0.35))
    min_linear = max(-0.10, float(rospy.get_param("~min_linear_m_s", -0.10)))
    max_angular = float(rospy.get_param("~max_angular_rad_s", 0.25))
    action_wait_s = float(rospy.get_param("~action_wait_s", 2.0))
    action_name = rospy.get_param("~action_name", "move_base")

    import tf
    holder = {"adapter": None, "client": None, "tf": tf.TransformListener()}

    def current_yaw():
        """Best-effort map->base_link yaw; the contract says fall back to 0."""
        try:
            stamp = rospy.Time(0)
            holder["tf"].waitForTransform("map", "base_link", stamp,
                                          rospy.Duration(0.2))
            _, rotation = holder["tf"].lookupTransform(
                "map", "base_link", stamp)
            yaw = tf.transformations.euler_from_quaternion(rotation)[2]
            return yaw, ""
        except Exception as error:  # noqa: BLE001 - TF failure must not block goals
            rospy.logwarn("teb_cmd_vel_adapter: yaw fallback to 0 (%s)", error)
            return 0.0, "yaw_default_zero"

    goal_lock = threading.RLock()
    current_goal = [None]
    subscriber = [None]
    goal_meta = {"goal_id": None, "sent_at": 0.0, "cmd_frames": 0,
                 "last_twist_at": 0.0}

    def publish_status(state, meta=None, final=None):
        with goal_lock:
            meta = dict(goal_meta) if meta is None else dict(meta)
        if meta.get("goal_id") is None:
            return
        age = None
        if meta.get("sent_at"):
            age = max(0.0, rospy.get_time() - float(meta["sent_at"]))
        adapter = holder["adapter"]
        adapter.send_status(state, goal_id=meta["goal_id"],
                            age_s=age,
                            cmd_frames=meta.get("cmd_frames", 0),
                            cmd_vel_age_s=adapter.core.status()["cmd_vel_age_s"],
                            goal_age_s=age,
                            final=final)

    def clear_velocity_subscription():
        if subscriber[0] is not None:
            subscriber[0].unregister()
            subscriber[0] = None

    def on_twist(token, goal_id, msg):
        with goal_lock:
            if current_goal[0] is not token:
                return
            goal_meta["cmd_frames"] += 1
            goal_meta["last_twist_at"] = _now()
            frames = goal_meta["cmd_frames"]
        holder["adapter"].send_cmd_vel(msg.linear.x, msg.angular.z, goal_id)
        if frames == 1:
            # First frame of this goal: make the transition visible to the
            # runtime even if move_base never reaches a terminal state.
            publish_status("ACTIVE")

    def action_active(token, goal_id):
        with goal_lock:
            current = current_goal[0] is token
            if current:
                subscriber[0] = rospy.Subscriber(
                    "/airace/teb/cmd_vel", Twist,
                    lambda msg: on_twist(token, goal_id, msg), queue_size=1)
        if current:
            publish_status("ACTIVE")

    def action_done(token, goal_id, state):
        with goal_lock:
            current = current_goal[0] is token
            meta = dict(goal_meta)
            if current:
                current_goal[0] = None
                goal_meta.update(goal_id=None, sent_at=0.0, cmd_frames=0,
                                 last_twist_at=0.0)
                clear_velocity_subscription()
        name = goal_status_name(state)
        # 先 result 后终态 status：运行时按终态 status 武装完成宽限，
        # result 必须已在线上，否则宽限窗内仍会先看到"无结果"。
        # 只为该 result 所属的 goal 报告；旧 goal_id 由运行时过滤。
        holder["adapter"].send_result(name, goal_id)
        if current:
            publish_status(name, meta=meta, final=True)

    def ensure_client():
        client = holder["client"]
        if client is not None:
            return client
        client = actionlib.SimpleActionClient(action_name, MoveBaseAction)
        if not client.wait_for_server(rospy.Duration(action_wait_s)):
            return None
        holder["client"] = client
        return client

    def on_goal(x, y, yaw, goal_id=None):
        client = ensure_client()
        if client is None:
            holder["adapter"].send_result("action_server_unavailable", goal_id)
            return
        on_cancel()
        # Finish preempting the previous action before subscribing for the next
        # goal. Twist has no goal ID, and queued callbacks retain their old token.
        previous_running = client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE,
                                                   GoalStatus.PREEMPTING, GoalStatus.RECALLING)
        if previous_running and not client.wait_for_result(rospy.Duration(action_wait_s)):
            holder["adapter"].send_result("goal_rejected", goal_id)
            return
        if yaw is None:
            yaw, _note = current_yaw()
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = float(x)
        goal.target_pose.pose.position.y = float(y)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.target_pose.pose.orientation.x = qx
        goal.target_pose.pose.orientation.y = qy
        goal.target_pose.pose.orientation.z = qz
        goal.target_pose.pose.orientation.w = qw
        token = object()
        with goal_lock:
            current_goal[0] = token
            goal_meta.update(goal_id=goal_id, sent_at=rospy.get_time(),
                             cmd_frames=0, last_twist_at=0.0)
        try:
            client.send_goal(goal,
                             done_cb=lambda state, _: action_done(token, goal_id, state),
                             active_cb=lambda: action_active(token, goal_id))
        except Exception as error:  # noqa: BLE001 - report instead of dying
            rospy.logwarn("teb_cmd_vel_adapter: send_goal failed (%s)", error)
            on_cancel()
            holder["adapter"].send_result("goal_rejected", goal_id)
            return
        publish_status("SENT")

    def on_cancel():
        with goal_lock:
            meta = dict(goal_meta)
            current_goal[0] = None
            goal_meta.update(goal_id=None, sent_at=0.0, cmd_frames=0,
                             last_twist_at=0.0)
            clear_velocity_subscription()
        if meta.get("goal_id") is not None:
            publish_status("CANCELLED", meta=meta, final=True)
        client = holder["client"]
        if client is not None:
            client.cancel_goal()

    def status_tick(_event):
        client = holder["client"]
        state = (goal_status_name(client.get_state())
                 if client is not None else "NO_CLIENT")
        publish_status(state)

    core = TebRelayCore(max_linear_m_s=max_linear, min_linear_m_s=min_linear,
                        max_angular_rad_s=max_angular)
    adapter = TebRelayServer(socket_path, core=core,
                             on_goal=on_goal, on_cancel=on_cancel)
    holder["adapter"] = adapter
    adapter.start()
    rospy.Timer(rospy.Duration(1.0), status_tick)

    rospy.on_shutdown(adapter.stop)
    rospy.loginfo("teb_cmd_vel_adapter: listening on %s (limits linear [%.2f, %.2f]"
                  " angular [%.2f, %.2f])", socket_path, min_linear, max_linear,
                  -max_angular, max_angular)
    rospy.spin()


if __name__ == "__main__":
    main()
