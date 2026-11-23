"""Bounded map-correction gate shared by the onboard ingress and the host stream.

Pure state machine: no I/O, no ROS, no third-party dependency. Kept compatible
with Python 2.7 and Python 3 because the ROS Melodic ingress starts under
``/usr/bin/python``.

Why this exists
---------------
``/hdl_graph_slam/odom2pub`` may rewrite ``map -> odom`` by an arbitrarily large
amount in one message. The ingress health check (parent/child names, receipt
freshness, mapper activity, ROS clock continuity) cannot see the *magnitude*,
and ``localization()`` reads ``map -> base_link`` straight from TF. A single
12 m correction therefore becomes a valid pose unless something compares it
against the previously trusted one.

Rules
-----
* Ordering uses ``source_stamp_s`` only. A stamp at or before the accepted
  baseline is a retransmission / reordering, not a jump: it is ignored and
  never counted as a violation.
* Step bound: ``|d xyz| > step_m`` or ``|d yaw| > step_deg`` -> violation.
* Rate sanity: ``|d xyz| / max(dt, min_dt_s) > rate_m_s`` (same for yaw) ->
  violation. Broad step changes arrive as many small steps; the rate bound is
  what stops a per-frame creep just under ``step_m``.
* ``suspect_streak`` consecutive violations latch ``state='suspect'``. While
  suspect the caller must fail closed: emit ``localization.valid=False`` with
  the returned reason instead of consuming the pose.
* Recovery requires ``reacquire_streak`` pairwise-consistent samples whose
  total offset from the *last trusted baseline* is still within
  ``reacquire_max_offset_m``. A 12 m jump can never reacquire automatically;
  a genuine sub-2 m correction can.
* ``reset()`` is required when the map identity/content revision changes, the
  ingress session changes, the ROS clock jumps, or the operator resumes.
  ``observe()`` also performs those resets when the sample carries
  ``identity`` / ``session_id`` / ``clock_discontinuity``.
* ``shadow=True`` keeps ``accepted`` at True (observation only) while still
  reporting ``would_accept``, ``reason`` and step statistics, so thresholds can
  be tuned on field data before the gate is armed.

``PoseStepGate`` is the second layer for deployments where the correction
topic is missing or TF was already re-stamped: it compares consecutive
``map -> base_link`` samples against ``v_plausible_m_s * dt + slack_m``.

``MapOdomConsistencyGate`` is the third layer for a *smooth* map-pose drift
(e.g. 12 m spread over 5 s is only 0.24 m per 0.1 s sample): it compares the
map displacement with the odometry displacement of the same samples over a
sliding window. Both poses are already reported in the ingress localization
payload (``map_pose_xyz_m`` / ``odom_pose_xyz_m``), so no extra TF lookup is
required. Without this layer a gradual correction rewrite is invisible to
per-sample bounds.
"""

import math

#: Default bounds. Tune from field loop-closure samples before arming.
STEP_M = 0.50
STEP_DEG = 10.0
RATE_M_S = 2.0
RATE_DEG_S = 45.0
MIN_DT_S = 0.05
SUSPECT_STREAK = 2
REACQUIRE_STREAK = 3
REACQUIRE_MAX_OFFSET_M = 2.0
STEP_HISTORY = 512

#: Plausibility budget for the second layer (map pose between two samples).
PLAUSIBLE_V_M_S = 2.0
PLAUSIBLE_SLACK_M = 0.15

#: Sliding-window map/odom consistency budget for the third layer.
CONSISTENCY_WINDOW_S = 1.0
CONSISTENCY_RATE_M_S = 0.5
CONSISTENCY_SLACK_M = 0.5

REASON_BASELINE = "baseline_established"
REASON_REACQUIRED = "baseline_reacquired"
REASON_OK = "within_bounds"
REASON_STEP = "map_correction_step_exceeded"
REASON_RATE = "map_correction_rate_exceeded"
REASON_SUSPECT = "map_correction_suspect"
REASON_REORDERED = "correction_reordered"
REASON_INVALID = "invalid_correction_sample"
REASON_POSE_STEP = "pose_step_exceeded"
REASON_POSE_REORDERED = "pose_reordered"
REASON_MAP_ODOM_DRIFT = "map_odom_drift_exceeded"
REASON_WINDOW_PENDING = "consistency_window_pending"

__all__ = [
    "CorrectionGate",
    "PoseStepGate",
    "MapOdomConsistencyGate",
    "pose_step_budget",
    "yaw_from_quat",
    "wrap_deg",
    "REASON_BASELINE",
    "REASON_REACQUIRED",
    "REASON_OK",
    "REASON_STEP",
    "REASON_RATE",
    "REASON_SUSPECT",
    "REASON_REORDERED",
    "REASON_INVALID",
    "REASON_POSE_STEP",
    "REASON_POSE_REORDERED",
    "REASON_MAP_ODOM_DRIFT",
    "REASON_WINDOW_PENDING",
]


def _finite(value):
    """Finite real number check that also works on Python 2.7."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return value == value and abs(value) != float("inf")


def wrap_deg(angle):
    """Wrap an angle in degrees into [-180, 180)."""
    angle = float(angle)
    while angle >= 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def yaw_from_quat(quat):
    """Return yaw in degrees from an (x, y, z, w) quaternion, or None."""
    if quat is None:
        return None
    x, y, z, w = quat
    norm2 = x * x + y * y + z * z + w * w
    if not _finite(norm2) or norm2 < 1e-12:
        return None
    return math.degrees(math.atan2(2.0 * (w * z + x * y),
                                   1.0 - 2.0 * (y * y + z * z)))


def _vector(sample, key, size):
    value = sample.get(key)
    if not isinstance(value, (list, tuple)) or len(value) < size:
        return None
    items = []
    for index in range(size):
        try:
            item = float(value[index])
        except (TypeError, ValueError):
            return None
        if not _finite(item):
            return None
        items.append(item)
    return tuple(items)


def _sample_xyz(sample):
    xyz = _vector(sample, "xyz", 3)
    if xyz is not None:
        return xyz
    try:
        values = (float(sample["x"]), float(sample["y"]),
                  float(sample.get("z", 0.0) or 0.0))
    except (KeyError, TypeError, ValueError):
        return None
    return values if all(_finite(item) for item in values) else None


def _sample_yaw(sample):
    if sample.get("yaw_deg") is not None:
        value = sample.get("yaw_deg")
        return float(value) if _finite(value) else None
    quat = _vector(sample, "quat", 4)
    return yaw_from_quat(quat)


def _sample_stamp(sample):
    for key in ("source_stamp_s", "stamp_s", "cloud_stamp_s"):
        value = sample.get(key)
        if _finite(value) and value > 0.0:
            return float(value)
    return None


def _step(previous, current):
    """Return (distance_m, |dyaw_deg| or None, dt_s) between two parsed samples."""
    dx = current["xyz"][0] - previous["xyz"][0]
    dy = current["xyz"][1] - previous["xyz"][1]
    dz = current["xyz"][2] - previous["xyz"][2]
    distance = math.sqrt(dx * dx + dy * dy + dz * dz)
    prev_yaw, cur_yaw = previous["yaw_deg"], current["yaw_deg"]
    if prev_yaw is None or cur_yaw is None:
        yaw_delta = None
    else:
        yaw_delta = abs(wrap_deg(cur_yaw - prev_yaw))
    return distance, yaw_delta, current["stamp"] - previous["stamp"]


def _verdict(accepted, reason, state, shadow=False, **fields):
    result = dict(accepted=bool(accepted), would_accept=bool(accepted),
                  reason=reason, violation_reason=reason, state=state,
                  step_m=None, step_deg=None, dt_s=None, offset_m=None,
                  baseline_stamp_s=None, sample_stamp_s=None, streak=0)
    if shadow:
        result["accepted"] = True
    result.update(fields)
    return result


class CorrectionGate(object):
    """Stateful bound on consecutive ``map -> odom`` corrections."""

    def __init__(self, step_m=STEP_M, step_deg=STEP_DEG, rate_m_s=RATE_M_S,
                 rate_deg_s=RATE_DEG_S, min_dt_s=MIN_DT_S,
                 suspect_streak=SUSPECT_STREAK, reacquire_streak=REACQUIRE_STREAK,
                 reacquire_max_offset_m=REACQUIRE_MAX_OFFSET_M,
                 step_history=STEP_HISTORY, shadow=False):
        self.step_m = float(step_m)
        self.step_deg = float(step_deg)
        self.rate_m_s = float(rate_m_s)
        self.rate_deg_s = float(rate_deg_s)
        self.min_dt_s = max(float(min_dt_s), 1e-6)
        self.suspect_streak = max(int(suspect_streak), 1)
        self.reacquire_streak = max(int(reacquire_streak), 1)
        self.reacquire_max_offset_m = float(reacquire_max_offset_m)
        self.step_history = max(int(step_history), 1)
        self.shadow = bool(shadow)
        self._identity = None
        self._session = None
        self._steps_m = []
        self._steps_deg = []
        self._samples = 0
        self._violations = 0
        self._reset_count = 0
        self._last_reset_reason = None
        self.reset("initial")

    # ------------------------------------------------------------------ state
    def reset(self, reason="manual"):
        """Drop the trusted baseline. Required after identity/session/clock changes."""
        self._baseline = None
        self._last_seen = None
        self._candidate_count = 0
        self._violation_streak = 0
        self._state = "baseline"
        self._last_reason = REASON_BASELINE
        self._last_violation_reason = None
        self._reset_count += 1
        self._last_reset_reason = str(reason)

    def _record(self, step_m, step_deg):
        self._steps_m.append(float(step_m))
        if step_deg is not None:
            self._steps_deg.append(float(step_deg))
        if len(self._steps_m) > self.step_history:
            del self._steps_m[:len(self._steps_m) - self.step_history]
        if len(self._steps_deg) > self.step_history:
            del self._steps_deg[:len(self._steps_deg) - self.step_history]

    def _classify(self, step_m, step_deg, dt_s):
        """Return the violation reason, or None when the sample is in bounds."""
        if step_m > self.step_m:
            return REASON_STEP
        if step_deg is not None and step_deg > self.step_deg:
            return REASON_STEP
        rate_dt = max(dt_s, self.min_dt_s)
        if step_m / rate_dt > self.rate_m_s:
            return REASON_RATE
        if step_deg is not None and step_deg / rate_dt > self.rate_deg_s:
            return REASON_RATE
        return None

    def _parse(self, sample):
        if not isinstance(sample, dict):
            return None
        stamp = _sample_stamp(sample)
        xyz = _sample_xyz(sample)
        if stamp is None or xyz is None:
            return None
        parent = str(sample.get("parent", "map")).lstrip("/")
        child = str(sample.get("child", "odom")).lstrip("/")
        if parent != "map" or child != "odom":
            return None
        return dict(stamp=float(stamp), xyz=xyz, yaw_deg=_sample_yaw(sample),
                    identity=sample.get("identity"),
                    session_id=sample.get("session_id"),
                    clock_discontinuity=bool(sample.get("clock_discontinuity")))

    def _apply_reset_triggers(self, parsed):
        """Reset on identity/session/clock changes carried by the sample."""
        reason = None
        if parsed["clock_discontinuity"]:
            reason = "clock_discontinuity"
        if (parsed["identity"] is not None and self._identity is not None
                and parsed["identity"] != self._identity):
            reason = "map_identity_changed"
        if (parsed["session_id"] is not None and self._session is not None
                and parsed["session_id"] != self._session):
            reason = "session_changed"
        if reason is not None:
            self.reset(reason)
        if parsed["identity"] is not None:
            self._identity = parsed["identity"]
        if parsed["session_id"] is not None:
            self._session = parsed["session_id"]
        return reason

    # ---------------------------------------------------------------- observe
    def observe(self, sample):
        """Judge one correction sample.

        ``sample`` keys: ``source_stamp_s`` (or ``stamp_s``), ``xyz`` or
        ``x``/``y``/``z``, optional ``quat`` (x, y, z, w) or ``yaw_deg``,
        optional ``parent``/``child`` (must be map/odom), ``identity``,
        ``session_id``, ``clock_discontinuity``.

        Returns ``accepted`` (may this sample become the trusted baseline),
        ``would_accept`` (same outside shadow mode), ``reason``,
        ``violation_reason``, ``state``, ``step_m``, ``step_deg``, ``dt_s``,
        ``offset_m``, ``baseline_stamp_s``, ``sample_stamp_s``, ``streak``.
        """
        reset_reason = None
        parsed = self._parse(sample)
        if parsed is None:
            return _verdict(False, REASON_INVALID, self._state, self.shadow,
                            baseline_stamp_s=self._baseline_stamp())
        reset_reason = self._apply_reset_triggers(parsed)
        self._samples += 1
        stamp = parsed["stamp"]
        if self._baseline is None:
            self._baseline = parsed
            self._last_seen = parsed
            self._state = "tracking"
            self._last_reason = REASON_BASELINE
            return _verdict(True, REASON_BASELINE, self._state, self.shadow,
                            baseline_stamp_s=stamp, sample_stamp_s=stamp,
                            reset_reason=reset_reason)
        if stamp <= self._baseline["stamp"]:
            return _verdict(False, REASON_REORDERED, self._state, self.shadow,
                            baseline_stamp_s=self._baseline["stamp"],
                            sample_stamp_s=stamp)
        if self._state == "suspect":
            return self._observe_suspect(parsed)
        step_m, step_deg, dt_s = _step(self._baseline, parsed)
        self._record(step_m, step_deg)
        violation = self._classify(step_m, step_deg, dt_s)
        if self.shadow:
            # Observation only: always accept, but report the armed decision.
            self._baseline = parsed
            self._last_seen = parsed
            if violation is not None:
                self._violations += 1
            self._last_reason = violation or REASON_OK
            self._last_violation_reason = violation
            return _verdict(violation is None, self._last_reason, self._state,
                            self.shadow, would_accept=violation is None,
                            violation_reason=violation, step_m=step_m,
                            step_deg=step_deg, dt_s=dt_s,
                            baseline_stamp_s=stamp, sample_stamp_s=stamp,
                            streak=self._violation_streak)
        if violation is None:
            self._baseline = parsed
            self._last_seen = parsed
            self._violation_streak = 0
            self._state = "tracking"
            self._last_reason = REASON_OK
            self._last_violation_reason = None
            return _verdict(True, REASON_OK, self._state, False, step_m=step_m,
                            step_deg=step_deg, dt_s=dt_s,
                            baseline_stamp_s=stamp, sample_stamp_s=stamp)
        self._violation_streak += 1
        self._violations += 1
        self._last_seen = parsed
        self._last_reason = violation
        self._last_violation_reason = violation
        if self._violation_streak >= self.suspect_streak:
            self._state = "suspect"
        return _verdict(False, violation, self._state, False, step_m=step_m,
                        step_deg=step_deg, dt_s=dt_s,
                        baseline_stamp_s=self._baseline["stamp"],
                        sample_stamp_s=stamp, streak=self._violation_streak)

    def _observe_suspect(self, parsed):
        """While suspect, only a bounded, pairwise-consistent run may re-baseline."""
        pair_m, pair_deg, pair_dt = _step(self._last_seen, parsed)
        offset = _distance(self._baseline["xyz"], parsed["xyz"])
        candidate_ok = (self._classify(pair_m, pair_deg, pair_dt) is None
                        and offset <= self.reacquire_max_offset_m)
        self._candidate_count = self._candidate_count + 1 if candidate_ok else 0
        self._last_seen = parsed
        self._record(pair_m, pair_deg)
        if self._candidate_count >= self.reacquire_streak:
            self._baseline = parsed
            self._candidate_count = 0
            self._violation_streak = 0
            self._state = "tracking"
            self._last_reason = REASON_REACQUIRED
            return _verdict(True, REASON_REACQUIRED, self._state, False,
                            step_m=pair_m, step_deg=pair_deg, dt_s=pair_dt,
                            offset_m=offset,
                            baseline_stamp_s=parsed["stamp"],
                            sample_stamp_s=parsed["stamp"])
        return _verdict(False, REASON_SUSPECT, self._state, False,
                        violation_reason=self._last_violation_reason,
                        step_m=pair_m, step_deg=pair_deg, dt_s=pair_dt,
                        offset_m=offset,
                        baseline_stamp_s=self._baseline["stamp"],
                        sample_stamp_s=parsed["stamp"],
                        streak=self._candidate_count)

    def _baseline_stamp(self):
        return None if self._baseline is None else self._baseline["stamp"]

    # ------------------------------------------------------------------ stats
    def stats(self):
        """Bounded observation summary; safe to call at any rate."""
        steps = sorted(self._steps_m)
        return dict(
            samples=self._samples,
            violations=self._violations,
            resets=self._reset_count,
            last_reset_reason=self._last_reset_reason,
            state=self._state,
            streak=self._violation_streak,
            shadow=self.shadow,
            last_step_m=self._steps_m[-1] if self._steps_m else None,
            max_step_m=steps[-1] if steps else None,
            p50_step_m=_percentile(steps, 0.50),
            p95_step_m=_percentile(steps, 0.95),
            p99_step_m=_percentile(steps, 0.99),
            last_violation_reason=self._last_violation_reason)

    def snapshot(self):
        """Compact state for events / diagnostics payloads."""
        return dict(state=self._state,
                    baseline_stamp_s=self._baseline_stamp(),
                    last_reason=self._last_reason,
                    last_violation_reason=self._last_violation_reason,
                    violation_streak=self._violation_streak,
                    reacquire_count=self._candidate_count,
                    shadow=self.shadow)


def _distance(first, second):
    dx = second[0] - first[0]
    dy = second[1] - first[1]
    dz = second[2] - first[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _percentile(sorted_values, fraction):
    if not sorted_values:
        return None
    index = int(round((len(sorted_values) - 1) * fraction))
    return sorted_values[max(0, min(index, len(sorted_values) - 1))]


def pose_step_budget(dt_s, v_plausible_m_s=PLAUSIBLE_V_M_S, slack_m=PLAUSIBLE_SLACK_M):
    """Allowed map-pose displacement for ``dt_s`` between two samples."""
    dt = float(dt_s) if _finite(dt_s) and dt_s > 0.0 else 0.0
    return float(v_plausible_m_s) * dt + float(slack_m)


class PoseStepGate(object):
    """Second layer: bound consecutive ``map -> base_link`` samples.

    Covers deployments where ``/hdl_graph_slam/odom2pub`` is absent or TF was
    already re-stamped. On a violation the last good sample is kept, so every
    following sample is judged against it and keeps failing until an explicit
    ``reset()`` (map identity change / operator resume).
    """

    def __init__(self, v_plausible_m_s=PLAUSIBLE_V_M_S, slack_m=PLAUSIBLE_SLACK_M,
                 shadow=False):
        self.v_plausible_m_s = float(v_plausible_m_s)
        self.slack_m = float(slack_m)
        self.shadow = bool(shadow)
        self._last = None
        self._samples = 0
        self._violations = 0
        self._last_reason = REASON_BASELINE
        self.reset("initial")

    def reset(self, reason="manual"):
        self._last = None
        self._last_reason = REASON_BASELINE
        self._last_reset_reason = str(reason)

    def observe(self, sample):
        if not isinstance(sample, dict):
            return _verdict(False, REASON_INVALID, "baseline", self.shadow)
        stamp = _sample_stamp(sample)
        xyz = _sample_xyz(sample)
        if stamp is None or xyz is None:
            return _verdict(False, REASON_INVALID, "baseline", self.shadow,
                            baseline_stamp_s=self._last["stamp"] if self._last else None)
        if self._last is None:
            self._last = dict(stamp=stamp, xyz=xyz)
            self._samples += 1
            self._last_reason = REASON_BASELINE
            return _verdict(True, REASON_BASELINE, "tracking", self.shadow,
                            baseline_stamp_s=stamp, sample_stamp_s=stamp)
        if stamp <= self._last["stamp"]:
            return _verdict(False, REASON_POSE_REORDERED, "tracking", self.shadow,
                            baseline_stamp_s=self._last["stamp"],
                            sample_stamp_s=stamp)
        dt_s = stamp - self._last["stamp"]
        limit_m = pose_step_budget(dt_s, self.v_plausible_m_s, self.slack_m)
        step_m = _distance(self._last["xyz"], xyz)
        self._samples += 1
        exceeded = step_m > limit_m
        if self.shadow:
            if exceeded:
                self._violations += 1
            self._last = dict(stamp=stamp, xyz=xyz)
            self._last_reason = REASON_POSE_STEP if exceeded else REASON_OK
            return _verdict(not exceeded, self._last_reason, "tracking", True,
                            would_accept=not exceeded,
                            violation_reason=REASON_POSE_STEP if exceeded else None,
                            step_m=step_m, dt_s=dt_s, offset_m=limit_m,
                            baseline_stamp_s=stamp, sample_stamp_s=stamp)
        if exceeded:
            self._violations += 1
            self._last_reason = REASON_POSE_STEP
            return _verdict(False, REASON_POSE_STEP, "suspect", False,
                            step_m=step_m, dt_s=dt_s, offset_m=limit_m,
                            baseline_stamp_s=self._last["stamp"],
                            sample_stamp_s=stamp)
        self._last = dict(stamp=stamp, xyz=xyz)
        self._last_reason = REASON_OK
        return _verdict(True, REASON_OK, "tracking", False, step_m=step_m,
                        dt_s=dt_s, offset_m=limit_m,
                        baseline_stamp_s=stamp, sample_stamp_s=stamp)

    def stats(self):
        return dict(samples=self._samples, violations=self._violations,
                    state="tracking" if self._last is not None else "baseline",
                    shadow=self.shadow, last_reason=self._last_reason,
                    last_reset_reason=self._last_reset_reason)

    def snapshot(self):
        return dict(state="tracking" if self._last is not None else "baseline",
                    baseline_stamp_s=self._last["stamp"] if self._last else None,
                    last_reason=self._last_reason, shadow=self.shadow)


class MapOdomConsistencyGate(object):
    """Third layer: bound map displacement against odometry over a window.

    ``sample`` keys: ``source_stamp_s`` (or ``stamp_s`` / ``cloud_stamp_s``),
    ``map_xyz`` and ``odom_xyz`` -- both taken from the same localization
    sample, so the ingress payload already carries everything needed.

    A smooth correction rewrite (12 m over 5 s) produces only ~0.24 m per
    0.1 s sample and slips past per-sample bounds; comparing the map
    displacement with the odometry displacement over a 1 s window exposes it.
    The gate is self-clearing: only samples inside the current window are
    compared, so one accepted correction does not latch. Tune ``slack_m`` above
    the largest genuine loop closure you intend to tolerate, and wire this
    layer in shadow first -- discrete corrections are already covered by
    ``CorrectionGate``.
    """

    def __init__(self, window_s=CONSISTENCY_WINDOW_S, rate_m_s=CONSISTENCY_RATE_M_S,
                 slack_m=CONSISTENCY_SLACK_M, min_window_s=None, shadow=False):
        self.window_s = max(float(window_s), 0.05)
        self.rate_m_s = max(float(rate_m_s), 0.0)
        self.slack_m = max(float(slack_m), 0.0)
        self.min_window_s = (0.5 * self.window_s if min_window_s is None
                             else max(float(min_window_s), 0.0))
        self.shadow = bool(shadow)
        self._samples = []
        self._count = 0
        self._violations = 0
        self._last_reason = REASON_BASELINE
        self._last_reset_reason = None
        self.reset("initial")

    def reset(self, reason="manual"):
        self._samples = []
        self._last_reason = REASON_BASELINE
        self._last_reset_reason = str(reason)

    def observe(self, sample):
        if not isinstance(sample, dict):
            return _verdict(False, REASON_INVALID, "baseline", self.shadow)
        stamp = _sample_stamp(sample)
        map_xyz = _vector(sample, "map_xyz", 3)
        odom_xyz = _vector(sample, "odom_xyz", 3)
        if stamp is None or map_xyz is None or odom_xyz is None:
            return _verdict(False, REASON_INVALID, "baseline", self.shadow)
        if self._samples and stamp <= self._samples[-1]["stamp"]:
            return _verdict(False, REASON_POSE_REORDERED, "tracking", self.shadow,
                            baseline_stamp_s=self._samples[-1]["stamp"],
                            sample_stamp_s=stamp)
        self._samples.append(dict(stamp=stamp, map=map_xyz, odom=odom_xyz))
        floor = stamp - self.window_s
        while len(self._samples) > 1 and self._samples[0]["stamp"] < floor:
            del self._samples[0]
        self._count += 1
        first, last = self._samples[0], self._samples[-1]
        span = last["stamp"] - first["stamp"]
        if span < self.min_window_s:
            self._last_reason = REASON_WINDOW_PENDING
            return _verdict(True, REASON_WINDOW_PENDING, "tracking", self.shadow,
                            dt_s=span, baseline_stamp_s=first["stamp"],
                            sample_stamp_s=stamp)
        map_delta = _distance(first["map"], last["map"])
        odom_delta = _distance(first["odom"], last["odom"])
        excess = map_delta - odom_delta
        limit = self.rate_m_s * span + self.slack_m
        exceeded = excess > limit
        if exceeded:
            self._violations += 1
            self._last_reason = REASON_MAP_ODOM_DRIFT
        else:
            self._last_reason = REASON_OK
        return _verdict(not exceeded, self._last_reason,
                        "suspect" if exceeded else "tracking", self.shadow,
                        would_accept=not exceeded,
                        violation_reason=REASON_MAP_ODOM_DRIFT if exceeded else None,
                        step_m=map_delta, dt_s=span, offset_m=excess,
                        baseline_stamp_s=first["stamp"], sample_stamp_s=stamp)

    def stats(self):
        return dict(samples=self._count, violations=self._violations,
                    window_s=self.window_s, shadow=self.shadow,
                    last_reason=self._last_reason,
                    last_reset_reason=self._last_reset_reason)

    def snapshot(self):
        return dict(state="suspect" if self._last_reason == REASON_MAP_ODOM_DRIFT
                    else "tracking",
                    window_s=self.window_s,
                    buffered=len(self._samples),
                    last_reason=self._last_reason, shadow=self.shadow)