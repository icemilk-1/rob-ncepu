"""Python 3.6 compatible data contracts for navigation adapters."""

import math


class NavigationObservation(object):
    """Timestamped sensor data in an explicit coordinate frame."""

    __slots__ = ("timestamp_s", "frame_id", "points", "valid", "source", "metadata")

    def __init__(self, timestamp_s, frame_id, points, valid, source, metadata=None):
        self.timestamp_s = float(timestamp_s)
        self.frame_id = str(frame_id)
        self.points = tuple((float(x), float(y), bool(hit)) for x, y, hit in points)
        self.valid = bool(valid)
        self.source = str(source)
        self.metadata = dict(metadata or {})
        if not math.isfinite(self.timestamp_s):
            raise ValueError("Observation timestamp must be finite.")
        if not self.frame_id:
            raise ValueError("Observation frame_id must not be empty.")


class NavigationDecisionObservation(object):
    """Cross-adapter navigation input. Poses use metres and radians, times seconds."""

    __slots__ = ("timestamp_s", "clock_id", "session_id", "pose_map", "map_frame_id",
                 "pose_odom", "odom_frame_id", "velocity_body", "map_grid", "map_version",
                 "path", "path_frame_id", "goal", "lidar", "depth", "validity", "metadata",
                 "pose_map_timestamp_s", "pose_map_valid", "pose_odom_timestamp_s",
                 "pose_odom_valid", "map_to_odom", "map_to_odom_timestamp_s",
                 "map_to_odom_valid", "map_resolution_m", "map_origin", "map_content_sha256",
                 "path_version", "lidar_timestamp_s", "depth_timestamp_s", "schema_version",
                 "encoder_version", "extrinsics_version")

    def __init__(self, timestamp_s, clock_id, session_id, pose_map=None, map_frame_id=None,
                 pose_odom=None, odom_frame_id=None, velocity_body=None, map_grid=None,
                 map_version=None, path=None, path_frame_id=None, goal=None, lidar=None,
                 depth=None, validity=None, metadata=None, pose_map_timestamp_s=None,
                 pose_map_valid=None, pose_odom_timestamp_s=None, pose_odom_valid=None,
                 map_to_odom=None, map_to_odom_timestamp_s=None, map_to_odom_valid=None,
                 map_resolution_m=None, map_origin=None, map_content_sha256=None,
                 path_version=None, lidar_timestamp_s=None, depth_timestamp_s=None,
                 schema_version=1, encoder_version=None, extrinsics_version=None):
        self.timestamp_s = float(timestamp_s)
        self.clock_id = str(clock_id)
        self.session_id = str(session_id)
        self.pose_map = None if pose_map is None else tuple(float(v) for v in pose_map)
        self.map_frame_id = None if map_frame_id is None else str(map_frame_id)
        self.pose_odom = None if pose_odom is None else tuple(float(v) for v in pose_odom)
        self.odom_frame_id = None if odom_frame_id is None else str(odom_frame_id)
        self.velocity_body = None if velocity_body is None else tuple(float(v) for v in velocity_body)
        self.map_grid = map_grid
        self.map_version = None if map_version is None else str(map_version)
        self.path = None if path is None else tuple(tuple(float(v) for v in point) for point in path)
        self.path_frame_id = None if path_frame_id is None else str(path_frame_id)
        self.goal = None if goal is None else tuple(float(v) for v in goal)
        self.lidar = lidar
        self.depth = depth
        self.validity = dict(validity or {})
        self.metadata = dict(metadata or {})
        self.pose_map_timestamp_s = (None if pose_map_timestamp_s is None
                                     else float(pose_map_timestamp_s))
        self.pose_map_valid = None if pose_map_valid is None else bool(pose_map_valid)
        self.pose_odom_timestamp_s = (None if pose_odom_timestamp_s is None
                                      else float(pose_odom_timestamp_s))
        self.pose_odom_valid = None if pose_odom_valid is None else bool(pose_odom_valid)
        self.map_to_odom = None if map_to_odom is None else tuple(float(v) for v in map_to_odom)
        self.map_to_odom_timestamp_s = (None if map_to_odom_timestamp_s is None
                                        else float(map_to_odom_timestamp_s))
        self.map_to_odom_valid = None if map_to_odom_valid is None else bool(map_to_odom_valid)
        self.map_resolution_m = (None if map_resolution_m is None else float(map_resolution_m))
        self.map_origin = None if map_origin is None else tuple(float(v) for v in map_origin)
        self.map_content_sha256 = (None if map_content_sha256 is None
                                   else str(map_content_sha256))
        self.path_version = None if path_version is None else str(path_version)
        self.lidar_timestamp_s = None if lidar_timestamp_s is None else float(lidar_timestamp_s)
        self.depth_timestamp_s = None if depth_timestamp_s is None else float(depth_timestamp_s)
        self.schema_version = int(schema_version)
        self.encoder_version = None if encoder_version is None else str(encoder_version)
        self.extrinsics_version = None if extrinsics_version is None else str(extrinsics_version)
        if not math.isfinite(self.timestamp_s):
            raise ValueError("Navigation timestamp must be finite.")
        if self.schema_version < 1:
            raise ValueError("schema_version must be a positive integer")
        for pose, frame, label in ((self.pose_map, self.map_frame_id, "map"),
                                   (self.pose_odom, self.odom_frame_id, "odom")):
            if pose is not None and (len(pose) != 3 or not all(math.isfinite(v) for v in pose)):
                raise ValueError(label + " pose must contain finite x, y and yaw radians")
            if pose is not None and not frame:
                raise ValueError(label + " pose requires a coordinate frame id")
        if self.path is not None and any(len(point) != 2 for point in self.path):
            raise ValueError("Navigation path points must contain x and y")
        for transform, label in ((self.map_to_odom, "map_to_odom"),):
            if transform is not None and (len(transform) != 3
                                          or not all(math.isfinite(v) for v in transform)):
                raise ValueError(label + " must contain finite x, y and yaw radians")
        if self.map_origin is not None and (len(self.map_origin) != 3
                                            or not all(math.isfinite(v) for v in self.map_origin)):
            raise ValueError("map_origin must contain finite x, y and yaw radians")
        if self.map_resolution_m is not None and (not math.isfinite(self.map_resolution_m)
                                                   or self.map_resolution_m <= 0):
            raise ValueError("map_resolution_m must be positive and finite")
        timestamps = (self.pose_map_timestamp_s, self.pose_odom_timestamp_s,
                      self.map_to_odom_timestamp_s, self.lidar_timestamp_s,
                      self.depth_timestamp_s)
        if any(value is not None and not math.isfinite(value) for value in timestamps):
            raise ValueError("Navigation input timestamps must be finite when present")


class VelocityCommand(object):
    """Velocity-level command with an explicit expiry time."""

    __slots__ = ("linear_x_m_s", "angular_z_rad_s", "created_at_s", "expires_at_s", "source")

    def __init__(self, linear_x_m_s, angular_z_rad_s, created_at_s, expires_at_s, source="navigation_core"):
        self.linear_x_m_s = float(linear_x_m_s)
        self.angular_z_rad_s = float(angular_z_rad_s)
        self.created_at_s = float(created_at_s)
        self.expires_at_s = float(expires_at_s)
        self.source = str(source)
        values = (self.linear_x_m_s, self.angular_z_rad_s, self.created_at_s, self.expires_at_s)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Velocity command fields must be finite.")
        if self.expires_at_s < self.created_at_s:
            raise ValueError("Velocity command expiry precedes its creation time.")

    def expired(self, now_s):
        return float(now_s) > self.expires_at_s

    @property
    def is_zero(self):
        return abs(self.linear_x_m_s) < 1e-9 and abs(self.angular_z_rad_s) < 1e-9


class NavigationControlOutput(object):
    """Controller suggestion with explicit status, reason and debug fields."""

    __slots__ = ("command", "status", "reason", "debug")

    def __init__(self, command, status, reason="", debug=None):
        self.command = command
        self.status = str(status)
        self.reason = str(reason)
        self.debug = dict(debug or {})


class MotionObservation(object):
    """Measured body motion, expressed in SI units and independent of world truth."""

    def __init__(self, timestamp_s, linear_x_m_s, angular_z_rad_s, roll_rad=0.0,
                 pitch_rad=0.0, ground_height_m=0.0, valid=True, source="odometry_imu"):
        self.timestamp_s = float(timestamp_s)
        self.linear_x_m_s = float(linear_x_m_s)
        self.angular_z_rad_s = float(angular_z_rad_s)
        self.roll_rad = float(roll_rad)
        self.pitch_rad = float(pitch_rad)
        self.ground_height_m = float(ground_height_m)
        self.source = str(source)
        self.valid = bool(valid) and all(math.isfinite(value) for value in (
            self.timestamp_s, self.linear_x_m_s, self.angular_z_rad_s,
            self.roll_rad, self.pitch_rad, self.ground_height_m))
