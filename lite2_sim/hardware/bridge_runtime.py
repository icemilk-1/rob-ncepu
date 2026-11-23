"""Process ownership and durable control handoff for the ROS vendor bridge (Python 3.6)."""
import errno
import json
import math
import os
import secrets
import socket
import socketserver
import stat
import tempfile


class ControlOwnerStore:
    """Preserve explicit handoff across bridge restarts; a new installation owns standby."""

    MODES = ("host", "release", "estop", "remote_takeover")

    def __init__(self, path=None):
        self.path = path or os.environ.get(
            "AIRACE_CONTROL_OWNER_FILE",
            os.path.expanduser("~/.local/state/airace/control_owner.json"))

    def load(self):
        try:
            with open(self.path, "r") as source:
                mode = json.load(source)["mode"]
        except OSError as error:
            if error.errno == errno.ENOENT:
                return "host"
            raise
        except (ValueError, KeyError, TypeError) as error:
            raise RuntimeError("Invalid control owner state: %s" % error)
        if mode not in self.MODES:
            raise RuntimeError("Unknown control owner: %s" % mode)
        return mode

    def save(self, mode):
        if mode not in self.MODES:
            raise ValueError("Unknown control owner: %s" % mode)
        directory = os.path.dirname(os.path.abspath(self.path))
        os.makedirs(directory, mode=0o700, exist_ok=True)
        descriptor, temporary = tempfile.mkstemp(prefix=".control_owner_", dir=directory)
        try:
            with os.fdopen(descriptor, "w") as target:
                json.dump({"mode": mode}, target)
                target.flush()
                os.fsync(target.fileno())
            os.replace(temporary, self.path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)


def open_bridge_sockets(receive_port=43898, source_port=43893):
    """Own both UDP ports before the fixed ROS node name can replace an existing node."""
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        receiver.bind(("127.0.0.1", receive_port))
        receiver.settimeout(0.05)
        # No SO_REUSEADDR and no ephemeral fallback: conflicts must fail closed.
        sender.bind(("0.0.0.0", source_port))
        return receiver, sender
    except Exception:
        receiver.close()
        sender.close()
        raise


class OnboardCommandLease:
    """Single short-lived local command lease. The bridge holds its control lock."""

    # Ownership tolerates scheduling jitter. The independent velocity watchdog
    # still expires each motion command after 0.25 s.
    timeout_s = 0.75

    def __init__(self):
        self.revoke()

    def revoke(self):
        self.token = None
        self.expires = 0.0
        self.sequence = -1

    def valid(self, now):
        return self.token is not None and now < self.expires

    def acquire(self, now):
        if self.token is not None:
            raise ValueError("lease_already_owned")
        self.token = secrets.token_hex(24)
        self.expires = now + self.timeout_s
        return self.token

    def accept(self, request, now):
        token = request.get("token")
        sequence = request.get("sequence")
        if (not self.valid(now) or not isinstance(token, str)
                or not secrets.compare_digest(token.encode("utf-8"), self.token.encode("ascii"))):
            raise ValueError("invalid_or_expired_lease")
        if type(sequence) is not int or not self.sequence < sequence <= 2 ** 53 - 1:
            raise ValueError("invalid_or_replayed_sequence")
        self.sequence = sequence
        self.expires = now + self.timeout_s

    @staticmethod
    def velocity(request):
        linear, angular = request.get("linear_m_s"), request.get("angular_rad_s")
        if (type(linear) not in (int, float) or type(angular) not in (int, float)
                or not math.isfinite(linear) or not math.isfinite(angular)):
            raise ValueError("invalid_velocity")
        return linear, angular


class OnboardStopFeedback:
    """Associate sustained vendor zero-speed feedback with one actual zero send."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.stop_id = None
        self.sent_at = None
        self.confirmed_at = None
        self._first = None
        self._last_state = 0.0
        self._last_command = 0.0
        self._samples = 0

    def sent(self, now):
        self.clear()
        self.stop_id = secrets.token_hex(12)
        self.sent_at = now
        return self.stop_id

    def observe(self, now, state, feedback):
        if self.sent_at is None or self.confirmed_at is not None:
            return
        state_at = state.get("received", 0.0)
        command_at = feedback.get("command_received", 0.0)
        body, angular = state.get("velocity_body", ()), state.get("angular", ())
        target = feedback.get("goal_velocity", ())
        newer = (self.sent_at < min(state_at, command_at)
                 and 0 <= now - state_at <= 0.3 and 0 <= now - command_at <= 0.3)
        stopped = (len(body) == 3 and len(angular) == 3 and len(target) == 3
                   and all(math.isfinite(v) and abs(v) <= 0.02 for v in list(body) + [angular[2]])
                   and all(math.isfinite(v) and abs(v) <= 0.005 for v in target))
        if not newer or not stopped:
            self._first, self._samples = None, 0
            return
        if state_at <= self._last_state or command_at <= self._last_command:
            return
        if self._first is None:
            self._first = max(state_at, command_at)
        self._last_state, self._last_command = state_at, command_at
        self._samples += 1
        if self._samples >= 3 and min(state_at, command_at) - self._first >= 0.2:
            self.confirmed_at = now

    def snapshot(self, now=None):
        """Return auditable stop state, including an explicit feedback class."""
        if self.sent_at is None:
            status = "not_requested"
        elif self.confirmed_at is not None:
            status = "vendor_zero_confirmed"
        elif now is not None and now - self.sent_at > 0.5:
            status = "feedback_insufficient"
        else:
            status = "zero_sent"
        return dict(stop_id=self.stop_id, zero_sent_monotonic_s=self.sent_at,
                    vendor_zero_confirmed_monotonic_s=self.confirmed_at,
                    status=status)


class OnboardControlServer(getattr(socketserver, "UnixStreamServer", socketserver.BaseServer)):
    """One bounded JSON request per connection on a protected filesystem socket."""

    def __init__(self, path, dispatch):
        parent = os.path.dirname(path)
        if not os.path.isabs(path) or os.path.realpath(parent) != parent:
            raise ValueError("control socket requires an absolute path in a real private directory")
        attributes = os.stat(parent)
        if attributes.st_uid != os.getuid() or stat.S_IMODE(attributes.st_mode) != 0o700:
            raise ValueError("control socket directory must be owned by the bridge user with mode 0700")
        self.dispatch = dispatch
        super().__init__(path, _OnboardRequest)
        try:
            os.chmod(path, 0o600)
        except OSError:
            self.server_close()
            raise

    def server_close(self):
        super().server_close()
        if getattr(self, "_owns_path", False):
            os.unlink(self.server_address)
            self._owns_path = False

    def server_bind(self):
        super().server_bind()
        self._owns_path = True


class _OnboardRequest(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(0.05)
        try:
            line = self.rfile.readline(4097)
            if not line.endswith(b"\n") or len(line) > 4096:
                return
            request = json.loads(line)
            if not isinstance(request, dict):
                raise ValueError("invalid_request")
            result = self.server.dispatch(request)
        except (UnicodeError, ValueError, OverflowError) as error:
            result = {"ok": False, "error": str(error)}
        except socket.timeout:
            return
        self.wfile.write(json.dumps(result, allow_nan=False).encode("utf-8") + b"\n")
