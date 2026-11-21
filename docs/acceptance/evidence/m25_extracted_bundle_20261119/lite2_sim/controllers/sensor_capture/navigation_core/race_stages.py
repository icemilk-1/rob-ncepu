"""Bounded, observed-state race scheduling for shadow and simulation adapters."""

import math


class RaceStageManager(object):
    """Blocked paths stop and request replanning. Exhaustion requests an operator.

    Reversing requires a separately validated trajectory through the same guard.
    Completion requires an explicit evaluator verdict for the current stage.
    """
    def __init__(self, stage_ids, timeout_s=90.0, retry_limit=3):
        self.stage_ids = tuple(stage_ids)
        self.timeout_s = float(timeout_s)
        self.retry_limit = int(retry_limit)
        if (not self.stage_ids or len(set(self.stage_ids)) != len(self.stage_ids)
                or not math.isfinite(self.timeout_s) or self.timeout_s <= 0 or self.retry_limit < 1):
            raise ValueError("unique stages, timeout and retry limit required")
        self.index = 0
        self.state = "ready"
        self.started_at_s = None
        self.last_time_s = None
        self.attempts = 0
        self.path_version = None
        self.events = []

    @property
    def stage_id(self):
        return self.stage_ids[min(self.index, len(self.stage_ids)-1)]

    def update(self, now_s, inputs_valid, path_version=None, path_safe=False,
               stage_passed=False, replan_failed=False, cancelled=False):
        now = float(now_s)
        if not math.isfinite(now) or (self.last_time_s is not None and now < self.last_time_s):
            raise ValueError("monotonic stage clock required")
        self.last_time_s = now
        previous = self.state
        if self.state in ("complete", "cancelled", "operator_required"):
            return self._decision()
        if self.started_at_s is None:
            self.started_at_s = now
        if cancelled:
            self.state = "cancelled"
        elif now-self.started_at_s >= self.timeout_s:
            self.state = "operator_required"
        elif not inputs_valid:
            self.state = "waiting_for_observation"
        elif stage_passed and self.state == "tracking" and path_safe and path_version == self.path_version:
            self.index += 1
            self.state = "complete" if self.index == len(self.stage_ids) else "ready"
            self.started_at_s, self.attempts, self.path_version = now, 0, None
        elif path_safe and path_version is not None and (self.state == "tracking" or path_version != self.path_version):
            self.path_version = path_version
            self.state = "tracking"
        elif self.state == "tracking" or self.state in ("ready", "waiting_for_observation") or replan_failed:
            self.path_version = path_version if self.path_version is None else self.path_version
            self.attempts += 1
            self.state = "operator_required" if self.attempts >= self.retry_limit else "replan_requested"
        if previous != self.state:
            self.events.append(dict(timestamp_s=now, stage_id=self.stage_id, state=self.state,
                                    attempts=self.attempts, path_version=self.path_version))
        return self._decision()

    def _decision(self):
        return dict(stage_id=self.stage_id, state=self.state, stop_required=self.state != "tracking",
                    request_replan=self.state == "replan_requested", attempts=self.attempts)
