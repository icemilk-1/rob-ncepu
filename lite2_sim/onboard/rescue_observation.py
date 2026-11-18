"""Bounded stationary reobservation protocol for mission executors."""
from dataclasses import dataclass
import math


@dataclass
class StationaryObservation:
    """Advance only on explicit, fresh stop feedback from the executor."""

    requested_s: float
    stop_timeout_s: float = 1.
    observation_timeout_s: float = 2.
    feedback_max_age_s: float = .25
    state: str = "waiting_for_stop"
    reason: str = ""
    started_s: float | None = None

    def advance(self, now, *, approved, stationary, feedback_s=None, evidence_s=None):
        if self.state == "finished":
            return self.state
        fresh_stop = (stationary is True and feedback_s is not None
                      and math.isfinite(feedback_s) and feedback_s > self.requested_s
                      and 0 <= now - feedback_s <= self.feedback_max_age_s)
        if approved is not True:
            self.state, self.reason = "finished", "observation_approval_missing"
        elif self.state == "waiting_for_stop":
            if now - self.requested_s >= self.stop_timeout_s:
                self.state, self.reason = "finished", "stop_ack_timeout"
            elif fresh_stop:
                self.state, self.started_s = "observing", now
        elif not fresh_stop:
            self.state, self.reason = "finished", "stationary_feedback_lost"
        elif now - self.started_s >= self.observation_timeout_s:
            self.state, self.reason = "finished", "observation_timeout"
        elif evidence_s is not None and self.started_s <= evidence_s <= now:
            self.state, self.reason = "finished", "target_reobserved"
        return self.state
