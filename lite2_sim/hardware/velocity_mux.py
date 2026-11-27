"""Pure twist_mux-style priority velocity arbiter for the onboard execution bridge.

Zero ROS and zero host_ui dependencies so it can be shared by the bridge runtime
and pure offline unit tests. Uses an injected monotonic timestamp ``now`` rather
than wall-clock sleeps.

Priority order (higher number wins):
- Locks (any active lock forces zero velocity and blocks lower-or-equal channels):
    estop (255) > obstacle_stop (200) > posture_lock (180) > remote_takeover (150)
- Velocity channels:
    teleop (100) > recovery (60) > onboard_nav (40)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Mapping, Optional, Tuple


DEFAULT_CHANNEL_PRIORITIES: Mapping[str, int] = {
    "teleop": 100,
    "recovery": 60,
    "onboard_nav": 40,
}

DEFAULT_CHANNEL_TIMEOUTS_S: Mapping[str, float] = {
    "teleop": 0.30,
    "recovery": 0.25,
    "onboard_nav": 0.25,
}

DEFAULT_LOCK_PRIORITIES: Mapping[str, int] = {
    "estop": 255,
    "obstacle_stop": 200,
    "posture_lock": 180,
    "remote_takeover": 150,
}


@dataclass(frozen=True)
class ChannelCommand:
    linear: float
    angular: float
    timestamp: float


@dataclass(frozen=True)
class LockState:
    active: bool
    timestamp: float
    timeout_s: Optional[float] = None
    reason: str = ""


@dataclass(frozen=True)
class MuxDecision:
    linear: float
    angular: float
    source: str
    reason: str
    active_locks: Tuple[str, ...]
    channel_ages_s: Dict[str, Optional[float]]


class VelocityMux:
    """Deterministic priority velocity multiplexer with safety locks and per-channel timeouts."""

    def __init__(
        self,
        channel_priorities: Optional[Mapping[str, int]] = None,
        channel_timeouts_s: Optional[Mapping[str, float]] = None,
        lock_priorities: Optional[Mapping[str, int]] = None,
    ) -> None:
        self._channel_priorities = dict(
            DEFAULT_CHANNEL_PRIORITIES if channel_priorities is None else channel_priorities
        )
        self._channel_timeouts_s = dict(
            DEFAULT_CHANNEL_TIMEOUTS_S if channel_timeouts_s is None else channel_timeouts_s
        )
        self._lock_priorities = dict(
            DEFAULT_LOCK_PRIORITIES if lock_priorities is None else lock_priorities
        )
        self._commands: Dict[str, ChannelCommand] = {}
        self._locks: Dict[str, LockState] = {}

    def submit(self, channel: str, linear: float, angular: float, now: float) -> None:
        """Record a velocity command for ``channel`` at monotonic time ``now``."""
        if channel not in self._channel_priorities:
            raise ValueError(f"unknown velocity channel: {channel}")
        if not (math.isfinite(linear) and math.isfinite(angular) and math.isfinite(now)):
            raise ValueError("velocity command and timestamp must be finite")
        self._commands[channel] = ChannelCommand(float(linear), float(angular), float(now))

    def clear_channel(self, channel: str) -> None:
        self._commands.pop(channel, None)

    def set_lock(
        self,
        name: str,
        active: bool,
        now: float,
        *,
        timeout_s: Optional[float] = None,
        reason: str = "",
    ) -> None:
        """Activate or clear a named safety lock (e.g. estop, obstacle_stop)."""
        if name not in self._lock_priorities:
            raise ValueError(f"unknown lock: {name}")
        if not math.isfinite(now):
            raise ValueError("lock timestamp must be finite")
        if timeout_s is not None and (not math.isfinite(timeout_s) or timeout_s <= 0.0):
            raise ValueError("lock timeout_s must be positive and finite")
        self._locks[name] = LockState(
            active=bool(active),
            timestamp=float(now),
            timeout_s=timeout_s,
            reason=reason or name,
        )

    def _is_fresh(self, stamp: float, now: float, timeout_s: float) -> bool:
        age = now - stamp
        return 0.0 <= age <= timeout_s

    def _active_locks(self, now: float) -> Tuple[Tuple[str, int, str], ...]:
        active = []
        for name, state in self._locks.items():
            if not state.active:
                continue
            if state.timeout_s is not None and not self._is_fresh(state.timestamp, now, state.timeout_s):
                continue
            active.append((name, self._lock_priorities[name], state.reason))
        active.sort(key=lambda item: (-item[1], item[0]))
        return tuple(active)

    def _channel_ages(self, now: float) -> Dict[str, Optional[float]]:
        ages: Dict[str, Optional[float]] = {}
        for name in self._channel_priorities:
            cmd = self._commands.get(name)
            ages[name] = None if cmd is None else round(now - cmd.timestamp, 4)
        return ages

    def select(self, now: float) -> MuxDecision:
        """Select the highest-priority fresh velocity command not blocked by an active lock."""
        if not math.isfinite(now):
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
                reason=f"blocked_by:{locks[0][2]}",
                active_locks=lock_names,
                channel_ages_s=ages,
            )

        if locks:
            return MuxDecision(
                linear=0.0,
                angular=0.0,
                source="locked",
                reason=f"blocked_by:{locks[0][2]}",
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

    def status(self, now: float) -> dict:
        decision = self.select(now)
        return {
            "source": decision.source,
            "reason": decision.reason,
            "linear": decision.linear,
            "angular": decision.angular,
            "active_locks": list(decision.active_locks),
            "channel_ages_s": decision.channel_ages_s,
        }
