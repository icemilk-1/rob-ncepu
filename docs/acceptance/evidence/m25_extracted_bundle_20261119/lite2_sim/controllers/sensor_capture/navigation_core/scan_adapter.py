"""SCAN B-spline ingestion and guarded Navigation Core shadow suggestions."""

import math

import numpy as np

from navigation_core.contracts import NavigationControlOutput, VelocityCommand
from navigation_core.pure_pursuit import PurePursuitController


def sample_bspline(control_points, knots, order, period_s=.05):
    """Evaluate SCAN's degree/order convention with its published knot vector."""
    points = np.asarray(control_points, dtype=float)
    knots = np.asarray(knots, dtype=float)
    degree = int(order)
    if (points.ndim != 2 or points.shape[1] != 3 or degree < 1 or degree > 5
            or len(points) <= degree or len(knots) != len(points)+degree+1
            or not np.isfinite(points).all() or not np.isfinite(knots).all()
            or np.any(np.diff(knots) < 0) or not math.isfinite(period_s) or period_s <= 0):
        raise ValueError("invalid SCAN B-spline")
    lower, upper = knots[degree], knots[len(points)]
    if upper <= lower or (upper-lower)/period_s > 20000:
        raise ValueError("invalid or excessive trajectory duration")
    times = np.linspace(lower, upper, max(2, int(math.ceil((upper-lower)/period_s))+1))
    output = []
    for time_s in times:
        index = min(len(points)-1, max(degree, int(np.searchsorted(knots, time_s, side="right"))-1))
        work = points[index-degree:index+1].copy()
        for level in range(1, degree+1):
            for item in range(degree, level-1, -1):
                left = item+index-degree
                denominator = knots[item+1+index-level]-knots[left]
                fraction = 0.0 if denominator == 0 else (time_s-knots[left])/denominator
                work[item] = (1-fraction)*work[item-1]+fraction*work[item]
        output.append(work[degree].tolist())
    return times-lower, output


def reference_path_xyz(path_xy, support_heights_m, upstream_body_height_m):
    """SCAN pathCallback adds body_height to every input waypoint z.

    Input heights represent observed support elevations. The upstream height
    must equal the selected body-origin height above that support surface.
    """
    path = np.asarray(path_xy, dtype=float)
    heights = np.asarray(support_heights_m, dtype=float)
    if (path.ndim != 2 or path.shape[1] != 2 or len(path) < 2
            or heights.shape != (len(path),) or not np.isfinite(path).all()
            or not np.isfinite(heights).all() or not math.isfinite(upstream_body_height_m)
            or upstream_body_height_m <= 0):
        raise ValueError("reference path requires observed support heights")
    return np.column_stack((path, heights)).tolist()


class ScanPlannerAdapter(object):
    """Explicit experimental step(observation, path) entry point, transport-free.

    The caller supplies a synchronized SCAN trajectory and observed 3D voxels.
    Planar tracking reuses the existing Pure Pursuit implementation. Returned
    commands are diagnostic suggestions that still require SafetyCore and
    onboard gates before any future live integration.
    """
    def __init__(self, settings, spatial_guard):
        self.settings = dict(settings)
        self.guard = spatial_guard
        self.tracker = PurePursuitController(settings)

    def step(self, observation, path=None):
        now = observation.timestamp_s
        zero = VelocityCommand(0, 0, now, now+self.settings.get("command_timeout_s", .3), "scan_shadow")
        def reject(reason, debug=None):
            return NavigationControlOutput(zero, "input_rejected", reason, debug)
        if (observation.pose_map_valid is not True or observation.pose_map_timestamp_s is None
                or not observation.map_version or not observation.path_version
                or not observation.clock_id or not observation.session_id):
            return reject("missing_verified_input_identity")
        data = observation.metadata.get("scan_trajectory")
        if not data:
            return reject("missing_scan_trajectory")
        if (data.get("session_id") != observation.session_id
                or data.get("path_version") != observation.path_version
                or data.get("map_version") != observation.map_version
                or data.get("frame_id") != observation.map_frame_id
                or data.get("clock_id") != observation.clock_id):
            return reject("trajectory_identity_mismatch")
        stamp = data.get("timestamp_s", float("nan"))
        age = now-float(stamp)
        if not math.isfinite(age) or age < -1e-6 or age > self.settings.get("observation_timeout_s", .36):
            return reject("stale_scan_trajectory")
        body_pose = observation.metadata.get("body_pose_xyzrpy")
        poses = np.asarray(data.get("poses_xyzrpy", []), dtype=float)
        if body_pose is None or poses.ndim != 2 or poses.shape[1] != 6 or not len(poses):
            return reject("missing_3d_pose_or_trajectory")
        body_pose = np.asarray(body_pose, dtype=float)
        if body_pose.shape != (6,) or not np.isfinite(body_pose).all() or not np.isfinite(poses).all():
            return reject("invalid_3d_pose_or_trajectory")
        if np.max(np.linalg.norm(poses[:, :3]-poses[0, :3], axis=1)) < .001:
            return reject("scan_stationary_hold")
        if observation.metadata.get("support_valid") is not True:
            return reject("unverified_support_surface")
        if (np.max(np.abs(poses[:, 2]-body_pose[2])) > self.settings.get("scan_max_z_change_m", .03)
                or np.max(np.abs(poses[:, 3:5])) > self.settings.get("scan_max_tilt_rad", .26)):
            return reject("requires_unvalidated_body_motion")
        checked = self.guard.check(np.vstack((body_pose, poses)),
                                   observation.metadata.get("spatial_map"), now, observation.map_frame_id,
                                   support_valid=True)
        if not checked["safe"]:
            return reject(checked["reason"], checked)
        # SCAN supplies local avoidance. The existing 2D tracker supplies only
        # vx and yaw, so lateral and vertical execution are never silently lost.
        local_path = [tuple(point[:2]) for point in poses]
        result = self.tracker.step(observation, local_path)
        if not result.command.is_zero:
            # Pure Pursuit can cut a spline corner. Check its own constant-twist
            # horizon as well, including in-place rotation of the whole body.
            pose = body_pose.copy()
            rollout = [pose.copy()]
            horizon = float(self.settings.get("scan_command_horizon_s", 1.0))
            if not math.isfinite(horizon) or horizon < .3 or horizon > 5:
                return reject("invalid_command_horizon")
            dt = .05
            for _ in range(int(math.ceil(horizon/dt))):
                yaw_mid = pose[5]+result.command.angular_z_rad_s*dt/2
                pose[0] += result.command.linear_x_m_s*math.cos(yaw_mid)*dt
                pose[1] += result.command.linear_x_m_s*math.sin(yaw_mid)*dt
                pose[5] += result.command.angular_z_rad_s*dt
                rollout.append(pose.copy())
            command_check = self.guard.check(rollout, observation.metadata.get("spatial_map"),
                                             now, observation.map_frame_id, support_valid=True)
            if not command_check["safe"]:
                return reject("tracking_"+command_check["reason"], command_check)
            result.debug["command_spatial_guard"] = command_check
        result.debug.update(spatial_guard=checked, experimental=True, motion_output_enabled=False)
        return result
