"""Data-only controller entry point shared by replay and live simulation sessions."""

from navigation_core.contracts import (NavigationDecisionObservation,
                                       NavigationControlOutput, VelocityCommand)


def session_observation(session, now, preferred):
    scan = session.last_observation
    motion = session.motion
    grid = session.grid
    return NavigationDecisionObservation(
        now, "navigation_session", str(getattr(session, "session_id", "session")),
        pose_map=session.pose, map_frame_id="map", pose_odom=session.odom_pose,
        odom_frame_id="odom", map_grid=grid,
        map_version=str(getattr(grid, "scan_count", 0)), path=session.plan.path,
        path_frame_id="map", goal=session.goal, lidar=scan,
        velocity_body=None if motion is None else
            (motion.linear_x_m_s, motion.angular_z_rad_s),
        lidar_timestamp_s=None if scan is None else scan.timestamp_s,
        map_resolution_m=grid.resolution, map_origin=(grid.x_min, grid.y_min, 0.0),
        metadata={"preferred_command": preferred, "motion": motion})


class SessionControllerAdapter(object):
    """Adapt existing sampling and guarded PPO without duplicating their algorithms.

    The supplied session owns controller memory and settings. It contains only
    navigation data and algorithms, never simulator truth or robot transport.
    """

    def __init__(self, session, kind, policy=None):
        if kind not in ("local_sampling", "ppo"):
            raise ValueError("unsupported controller: " + kind)
        self.session = session
        self.kind = kind
        self.policy = policy

    def step(self, observation, path=None):
        session = self.session
        now = observation.timestamp_s
        ttl = session.settings["command_timeout_s"]
        zero = VelocityCommand(0, 0, now, now + ttl, source=self.kind)
        def reject(reason):
            return NavigationControlOutput(zero, "input_rejected", reason)
        if observation.pose_map is None or observation.pose_map_valid is False:
            return reject("invalid_pose")
        if not observation.validity.get("pose_map", True):
            return reject("invalid_pose")
        pose_stamp = observation.pose_map_timestamp_s
        if pose_stamp is not None and (pose_stamp > now + 1e-6 or
                now - pose_stamp > session.settings["observation_timeout_s"]):
            return reject("stale_pose")
        if observation.map_frame_id != observation.path_frame_id:
            return reject("frame_mismatch")
        selected_path = observation.path if path is None else path
        if not selected_path:
            return reject("empty_path")
        scan = observation.lidar
        if scan is None or not scan.valid:
            return reject("missing_lidar")
        if scan.timestamp_s > now + 1e-6 or now - scan.timestamp_s > session.settings["observation_timeout_s"]:
            return reject("stale_observation")
        if observation.map_grid is None:
            return reject("missing_map")
        preferred = observation.metadata.get("preferred_command")
        if preferred is None:
            return reject("missing_preferred_command")
        if preferred.expired(now) or preferred.created_at_s > now + 1e-6:
            return reject("stale_preferred_command")
        session.pose = list(observation.pose_map)
        session.grid = observation.map_grid
        session.plan.path = list(selected_path)
        session.goal = observation.goal
        session.last_observation = scan
        session.motion = observation.metadata.get("motion")
        if self.kind == "ppo":
            if self.policy is None:
                return reject("missing_policy")
            session.local_policy_preparation_error = None
            if hasattr(self.policy, "prepare"):
                try:
                    self.policy.prepare(session, now)
                except Exception as error:
                    session.local_policy_preparation_error = str(error) or type(error).__name__
            from navigation_core.local_policy import guarded_policy_command
            command = guarded_policy_command(session, self.policy, preferred, now)
            debug = dict(session.local_policy_debug or {})
            status = "safety_rejected" if debug.get("intervened") else "suggested"
            return NavigationControlOutput(command, status, debug.get("reason") or "", debug)
        command = session._local_rollout(preferred, now)
        return NavigationControlOutput(command, "suggested", "",
                                       session.local_rollout_debug)
