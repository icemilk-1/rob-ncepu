"""Shared geometric path-following primitives for host and simulator adapters."""

import math

from navigation_core.contracts import NavigationControlOutput, VelocityCommand


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def lookahead_target(path, distance, pose=None):
    """Return the point ``distance`` metres along a world-frame polyline."""
    if not path:
        raise ValueError("path must contain at least one point")
    points = [tuple(point) for point in path]
    if pose is not None and len(points) > 1:
        px, py = float(pose[0]), float(pose[1])
        best_distance = float("inf")
        projection = points[0]
        segment_index = 0
        for index, (start, end) in enumerate(zip(points, points[1:])):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length_sq = dx * dx + dy * dy
            fraction = (0.0 if length_sq <= 1e-12 else
                        max(0.0, min(1.0, ((px - start[0]) * dx + (py - start[1]) * dy) / length_sq)))
            candidate = (start[0] + fraction * dx, start[1] + fraction * dy)
            candidate_distance = math.hypot(px - candidate[0], py - candidate[1])
            if candidate_distance < best_distance:
                best_distance, projection, segment_index = candidate_distance, candidate, index
        points = [projection, *points[segment_index + 1:]]
    remaining = max(0.0, float(distance))
    for start, end in zip(points, points[1:]):
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        if length >= remaining and length > 0.0:
            fraction = remaining / length
            return (start[0] + (end[0] - start[0]) * fraction,
                    start[1] + (end[1] - start[1]) * fraction)
        remaining -= length
    return tuple(points[-1])


def adaptive_lookahead_distance(settings, speed_m_s=None, default_m=0.45):
    """Opt-in speed-scaled preview, bounded above by the frozen baseline.

    Missing/nonfinite velocity feedback preserves the baseline preview. This
    changes only target selection, never the speed law or safety parameters.
    """
    baseline = float(settings.get("lookahead_m", default_m))
    if not settings.get("adaptive_lookahead_enabled", False) or speed_m_s is None:
        return baseline
    try:
        speed = float(speed_m_s)
        minimum = float(settings.get("adaptive_lookahead_min_m", 0.20))
        preview = float(settings.get("adaptive_lookahead_time_s", 0.8))
    except (TypeError, ValueError):
        return baseline
    if (not all(math.isfinite(v) for v in (speed, minimum, preview))
            or minimum <= 0.0 or preview < 0.0):
        return baseline
    minimum = min(baseline, max(0.15, minimum))
    return min(baseline, minimum + abs(speed) * preview)


def tracking_command(pose, target, max_speed, max_yaw, slow_distance,
                     tolerance, speed_factor=0.4, turn_speed_scale=0.55):
    """Compute the host Pure Pursuit velocity law using radians internally."""
    x, y, yaw = (float(value) for value in pose)
    error = wrap_angle(math.atan2(target[1] - y, target[0] - x) - yaw)
    if abs(error) > 0.9:
        return 0.0, max(-max_yaw, min(max_yaw, error * 1.5)), error
    speed = max_speed * max(0.25, math.cos(error))
    if slow_distance < max(tolerance * 2.0, 0.30):
        speed = min(speed, max(0.04, max_speed * speed_factor))
    angular = max(-max_yaw, min(max_yaw, error * 2.2))
    # A quadruped becomes unstable when forward speed stays high while yaw
    # correction is large. Couple the two commands before the acceleration
    # limiter so turning does not produce a floating lateral drift.
    if max_yaw > 1e-6:
        turn_ratio = min(1.0, abs(angular) / max_yaw)
        speed *= max(0.35, 1.0 - float(turn_speed_scale) * turn_ratio)
    return speed, angular, error


def final_heading_command(yaw, goal_yaw, max_yaw, tolerance):
    error = wrap_angle(goal_yaw - yaw)
    if abs(error) <= tolerance:
        return 0.0, True
    return max(-max_yaw * 0.7, min(max_yaw * 0.7, error * 1.6)), False


class PurePursuitController(object):
    """Velocity suggestion adapter implementing ``step(observation, path)``."""

    def __init__(self, settings):
        self.settings = dict(settings)

    def step(self, observation, path=None):
        now = float(observation.timestamp_s)
        timeout = float(self.settings.get("command_timeout_s", 0.30))
        pose = observation.pose_map
        path = observation.path if path is None else path
        if (pose is None or observation.pose_map_valid is False
                or not observation.validity.get("pose_map", True)):
            return self._output(now, timeout, "invalid_pose", "map pose is unavailable")
        pose_stamp = observation.pose_map_timestamp_s
        if pose_stamp is not None and (pose_stamp > now + 1e-6 or
                now - pose_stamp > float(self.settings.get("observation_timeout_s", 0.36))):
            return self._output(now, timeout, "stale_observation", "map pose timestamp is stale or future")
        if not path or len(path) < 2:
            return self._output(now, timeout, "insufficient_path", "path has fewer than two points")
        path_frame = observation.path_frame_id or observation.map_frame_id
        if observation.map_frame_id and path_frame != observation.map_frame_id:
            return self._output(now, timeout, "frame_mismatch", "path and pose frames differ")
        speed_feedback = None if observation.velocity_body is None else observation.velocity_body[0]
        lookahead = adaptive_lookahead_distance(self.settings, speed_feedback)
        target = lookahead_target(path, lookahead, pose)
        goal = observation.goal or tuple(path[-1])
        distance = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if distance <= float(self.settings.get("goal_tolerance_m", 0.15)):
            if len(goal) > 2 and goal[2] is not None:
                angular, aligned = final_heading_command(
                    pose[2], goal[2], float(self.settings.get("max_yaw_rad_s", 0.6)),
                    float(self.settings.get("yaw_tolerance_rad", math.radians(15))))
                if not aligned:
                    return NavigationControlOutput(
                        VelocityCommand(0.0, angular, now, now + timeout, source="pure_pursuit"),
                        "aligning", "final heading")
            return self._output(now, timeout, "goal_reached", "goal tolerance met")
        linear, angular, error = tracking_command(
            pose, target, float(self.settings.get("max_speed_m_s", 0.18)),
            float(self.settings.get("max_yaw_rad_s", 0.6)), distance,
            float(self.settings.get("goal_tolerance_m", 0.15)),
        )
        return NavigationControlOutput(
            VelocityCommand(linear, angular, now, now + timeout,
                            source="pure_pursuit"),
            "suggested", "", {"lookahead_target_map_m": target,
                              "lookahead_distance_m": lookahead,
                              "heading_error_rad": error,
                              "map_version": observation.map_version},
        )

    @staticmethod
    def _output(now, timeout, status, reason):
        return NavigationControlOutput(
            VelocityCommand(0.0, 0.0, now, now + timeout, source="pure_pursuit"),
            status, reason,
        )
