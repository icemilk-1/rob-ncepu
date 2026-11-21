"""Require fresh, distinct map observations before reporting exploration complete."""
import math


class CompletionEvidence:
    def __init__(self):
        self.reset()

    def reset(self):
        self.started = None
        self.last_stamp = None
        self.updates = 0
        self.identity = None

    def observe(self, now, identity, stamp):
        if (not isinstance(stamp, (int, float)) or isinstance(stamp, bool)
                or not math.isfinite(stamp) or stamp <= 0):
            self.reset()
            return False
        if self.identity != identity:
            self.reset()
            self.identity = identity
        if self.started is None:
            self.started = now
        if isinstance(stamp, (int, float)) and math.isfinite(stamp) and stamp > 0:
            if self.last_stamp is None or stamp > self.last_stamp:
                self.updates += 1
                self.last_stamp = stamp
            elif stamp < self.last_stamp:
                self.reset()
                self.identity = identity
                self.started = now
        return now - self.started >= 10.0 and self.updates >= 3
