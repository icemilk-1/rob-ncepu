"""Pure twist_mux-style priority velocity arbiter for the onboard execution bridge.

Zero ROS and zero host_ui dependencies, Python 2.7 / 3.6+ compatible so it can
be imported directly by ``lite2_live.py`` on Xavier ROS Melodic and tested
offline on Python 3.10+. Uses an injected monotonic timestamp ``now``.

Priority order (higher number wins):
- Locks (any active lock forces zero velocity and blocks lower-or-equal channels):
    estop (255) > obstacle_stop (200) > posture_lock (180) > remote_takeover (150)
- Velocity channels:
    teleop (100) > recovery (60) > onboard_nav (40)
"""
from collections import namedtuple
import math


DEFAULT_CHANNEL_PRIORITIES = {
    "teleop": 100,
    "recovery": 60,
    "onboard_nav": 40,
}

DEFAULT_CHANNEL_TIMEOUTS_S = {
    "teleop": 0.30,
    "recovery": 0.25,
    "onboard_nav": 0.25,
}

DEFAULT_LOCK_PRIORITIES = {
    "estop": 255,
    "obstacle_stop": 200,
    "posture_lock": 180,
    "remote_takeover": 150,
}

ChannelCommand = namedtuple("ChannelCommand", ("linear", "angular", "timestamp"))
LockState = namedtuple("LockState", ("active", "timestamp", "timeout_s", "reason"))
MuxDecision = namedtuple(
    "MuxDecision",
    ("linear", "angular", "source", "reason", "active_locks", "channel_ages_s"),
)


def _is_finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and not math.isnan(value) and not math.isinf(value))


class VelocityMux(object):
    """Deterministic priority velocity multiplexer with safety locks and per-channel timeouts."""

    def __init__(self, channel_priorities=None, channel_timeouts_s=None,
                 lock_priorities=None):
        self._channel_priorities = dict(
            DEFAULT_CHANNEL_PRIORITIES if channel_priorities is None else channel_priorities
        )
        self._channel_timeouts_s = dict(
            DEFAULT_CHANNEL_TIMEOUTS_S if channel_timeouts_s is None else channel_timeouts_s
        )
        self._lock_priorities = dict(
            DEFAULT_LOCK_PRIORITIES if lock_priorities is None else lock_priorities
        )
        self._commands = {}
        self._locks = {}

    def submit(self, channel, linear, angular, now):
        """Record a velocity command for ``channel`` at monotonic time ``now``."""
        if channel not in self._channel_priorities:
            raise ValueError("unknown velocity channel: %s" % channel)
        if not (_is_finite(linear) and _is_finite(angular) and _is_finite(now)):
            raise ValueError("velocity command and timestamp must be finite")
        self._commands[channel] = ChannelCommand(float(linear), float(angular), float(now))

    def clear_channel(self, channel):
        self._commands.pop(channel, None)

    def clear_all(self):
        self._commands.clear()

    def set_lock(self, name, active, now, timeout_s=None, reason=""):
        """Activate or clear a named safety lock (e.g. estop, obstacle_stop)."""
        if name not in self._lock_priorities:
            raise ValueError("unknown lock: %s" % name)
        if not _is_finite(now):
            raise ValueError("lock timestamp must be finite")
        if timeout_s is not None and (not _is_finite(timeout_s) or timeout_s <= 0.0):
            raise ValueError("lock timeout_s must be positive and finite")
        self._locks[name] = LockState(
            active=bool(active),
            timestamp=float(now),
            timeout_s=timeout_s,
            reason=reason or name,
        )

    @staticmethod
    def _is_fresh(stamp, now, timeout_s):
        age = now - stamp
        return 0.0 <= age <= timeout_s

    def _active_locks(self, now):
        active = []
        for name, state in self._locks.items():
            if not state.active:
                continue
            if state.timeout_s is not None and not self._is_fresh(state.timestamp, now, state.timeout_s):
                continue
            active.append((name, self._lock_priorities[name], state.reason))
        active.sort(key=lambda item: (-item[1], item[0]))
        return tuple(active)

    def _channel_ages(self, now):
        ages = {}
        for name in self._channel_priorities:
            cmd = self._commands.get(name)
            ages[name] = None if cmd is None else round(now - cmd.timestamp, 4)
        return ages

    def select(self, now):
        """Select the highest-priority fresh velocity command not blocked by an active lock."""
        if not _is_finite(now):
            raise ValueError("now must be finite")
        locks = self._active_locks(now)
        lock_names = tuple(item[0] for item in locks)
        ages = self._channel_ages(now)
        top_lock_priority = locks[0][1] if locks else -1

        candidates = []
        for name, priority in self._channel_priorities.items():
            cmd = self._commands.get(name)
            if cmd is None:
                continue
            timeout_s = self._channel_timeouts_s.get(name, 0.25)
            if self._is_fresh(cmd.timestamp, now, timeout_s):
                candidates.append((priority, name, cmd))
        candidates.sort(key=lambda item: (-item[0], item[1]))

        if candidates:
            top_prio, top_name, top_cmd = candidates[0]
            if top_prio > top_lock_priority:
                return MuxDecision(
                    linear=top_cmd.linear,
                    angular=top_cmd.angular,
                    source=top_name,
                    reason="selected",
                    active_locks=lock_names,
                    channel_ages_s=ages,
                )
            return MuxDecision(
                linear=0.0,
                angular=0.0,
                source="locked",
                reason="blocked_by:%s" % locks[0][2],
                active_locks=lock_names,
                channel_ages_s=ages,
            )

        if locks:
            return MuxDecision(
                linear=0.0,
                angular=0.0,
                source="locked",
                reason="blocked_by:%s" % locks[0][2],
                active_locks=lock_names,
                channel_ages_s=ages,
            )
        return MuxDecision(
            linear=0.0,
            angular=0.0,
            source="idle",
            reason="no_fresh_command",
            active_locks=(),
            channel_ages_s=ages,
        )

    def status(self, now):
        decision = self.select(now)
        return {
            "source": decision.source,
            "reason": decision.reason,
            "linear": decision.linear,
            "angular": decision.angular,
            "active_locks": list(decision.active_locks),
            "channel_ages_s": decision.channel_ages_s,
        }
