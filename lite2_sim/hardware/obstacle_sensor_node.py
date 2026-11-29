"""ROS1 PointCloud2 producer for the local obstacle gate (Python 3.6).

Run ``python3 obstacle_sensor_node.py`` after sourcing ROS1. Set ~profile to a
measured profile with verified=True, cloud_frame, odom_frame, body_frame,
sensor_to_base (rigid 4x4), floor (verified plane in odom_frame), layout
(verified, rows, columns, order='row_major' or 'column_major', optional
azimuth_order='increasing' or 'decreasing'), and model.
The model fields consumed by cloud_observation are supplemented by
odom_timeout_s, max_odom_gap_s, max_scan_duration_s, max_linear_motion_m_s,
max_angular_motion_rad_s, pose_error_m, alignment_margin_m. These bounds need
physical validation. No verified profile is created by this node.

Raw PointCloud2 XYZ samples retain missing returns. Odom poses bracket the
cloud source time and transform its sensor rays into the latest base frame.
The configured odom floor plane is transformed to that same base frame. Scan
duration and remaining pose age contribute a conservative alignment bound,
which the consumer must include in its geometric margin. No tf2 C extension
is required. Profile/frame/clock/odometry failures publish invalid immediately.
Cloud processing runs outside ROS callbacks. A timer invalidates old output
even while a slow frame is being processed. This node never commands motion.
"""
import json
import math
import threading
import time

try:
    from .obstacle_observation import cloud_observation, _number, _transform
except ImportError:
    from obstacle_observation import cloud_observation, _number, _transform


def _product(a, b):
    return [[sum(a[row][k] * b[k][column] for k in range(4))
             for column in range(4)] for row in range(4)]


def _inverse(matrix):
    rotation = [[matrix[column][row] for column in range(3)] for row in range(3)]
    return [rotation[row] + [-sum(rotation[row][k] * matrix[k][3] for k in range(3))]
            for row in range(3)] + [[0.0, 0.0, 0.0, 1.0]]


def _pose(message):
    p = message.pose.pose.position
    q = message.pose.pose.orientation
    xyz = [p.x, p.y, p.z]
    xyzw = [q.x, q.y, q.z, q.w]
    if not all(_number(v) for v in xyz + xyzw):
        raise ValueError("nonfinite_odometry_pose")
    norm = math.sqrt(sum(v * v for v in xyzw))
    if abs(norm - 1.0) > 1e-3:
        raise ValueError("invalid_odometry_rotation")
    return xyz, [v / norm for v in xyzw]


def _matrix(xyz, quaternion):
    x, y, z, w = quaternion
    return [[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w), xyz[0]],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w), xyz[1]],
            [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y), xyz[2]],
            [0.0, 0.0, 0.0, 1.0]]


def _interpolate(before, after, stamp):
    t0, t1 = before.header.stamp.to_sec(), after.header.stamp.to_sec()
    fraction = (stamp - t0) / (t1 - t0) if t1 > t0 else 0.0
    p0, q0 = _pose(before)
    p1, q1 = _pose(after)
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0:
        q1, dot = [-v for v in q1], -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        q = [a + fraction * (b - a) for a, b in zip(q0, q1)]
        norm = math.sqrt(sum(v * v for v in q))
        q = [v / norm for v in q]
    else:
        angle = math.acos(dot)
        a = math.sin((1 - fraction) * angle) / math.sin(angle)
        b = math.sin(fraction * angle) / math.sin(angle)
        q = [a * v0 + b * v1 for v0, v1 in zip(q0, q1)]
    xyz = [a + fraction * (b - a) for a, b in zip(p0, p1)]
    return _matrix(xyz, q)


def _ordered_columns_numpy(message, layout, np, azimuth_order, decimate):
    rows, columns = layout["rows"], layout["columns"]
    if (message.height != rows or message.width != columns
            or message.width * message.height != rows * columns):
        raise ValueError("unexpected_cloud_size")
    if getattr(message, "is_bigendian", False):
        raise ValueError("unsupported_cloud_endianness")
    fields = {}
    for field in message.fields:
        fields[field.name] = field
    offsets = []
    for name in ("x", "y", "z"):
        field = fields.get(name)
        if field is None or field.datatype != 7:
            raise ValueError("unsupported_cloud_fields")
        offsets.append(field.offset)
    dtype = np.dtype({"names": ["x", "y", "z"],
                      "formats": [np.float32, np.float32, np.float32],
                      "offsets": offsets, "itemsize": message.point_step})
    array = np.ndarray(shape=(message.height, message.width), dtype=dtype,
                       buffer=message.data,
                       strides=(message.row_step, message.point_step))
    points = np.stack([array["x"], array["y"], array["z"]], axis=-1)[:, ::decimate, :]
    result = [[(float(point[0]), float(point[1]), float(point[2]))
               for point in points[:, index, :]]
              for index in range(points.shape[1])]
    if azimuth_order == "decreasing":
        result.reverse()
    return result


def _ordered_columns(message, read_points, layout):
    if not isinstance(layout, dict) or layout.get("verified") is not True:
        raise ValueError("unverified_cloud_layout")
    azimuth_order = layout.get("azimuth_order", "increasing")
    if azimuth_order not in ("increasing", "decreasing"):
        raise ValueError("invalid_azimuth_order")
    decimate = layout.get("decimate", 1)
    if (not isinstance(decimate, int) or isinstance(decimate, bool)
            or not 1 <= decimate <= 16):
        raise ValueError("invalid_cloud_decimation")
    rows, columns = layout.get("rows"), layout.get("columns")
    if (not isinstance(rows, int) or isinstance(rows, bool) or not 1 <= rows <= 256
            or not isinstance(columns, int) or isinstance(columns, bool)
            or not 2 <= columns <= 4096):
        raise ValueError("invalid_cloud_layout")
    if message.height > 1 and layout.get("order") == "row_major":
        try:
            import numpy as np
        except ImportError:
            np = None
        if np is not None:
            return _ordered_columns_numpy(message, layout, np, azimuth_order, decimate)
    if (message.width * message.height != rows * columns):
        raise ValueError("unexpected_cloud_size")
    if layout.get("order") not in ("row_major", "column_major"):
        raise ValueError("invalid_cloud_layout_order")
    if message.height > 1 and (message.height != rows or message.width != columns
                               or layout["order"] != "row_major"):
        raise ValueError("organized_cloud_layout_mismatch")
    result = [[] for _ in range(columns)]
    count = 0
    for count, point in enumerate(read_points(
            message, field_names=("x", "y", "z"), skip_nans=False), 1):
        if count > rows * columns:
            raise ValueError("unexpected_cloud_size")
        column = ((count - 1) % columns if layout["order"] == "row_major"
                  else (count - 1) // rows)
        result[column].append(tuple(float(v) for v in point))
    if count != rows * columns:
        raise ValueError("truncated_cloud")
    if decimate > 1:
        result = result[::decimate]
    if azimuth_order == "decreasing":
        result.reverse()
    return result


class ObstacleSensor:
    """Latest-frame adapter with testable ROS callbacks and processing entry."""

    def __init__(self, profile, read_points, publish, ros_now, clock=time.monotonic):
        self.profile = profile
        self.read_points = read_points
        self.publish = publish
        self.ros_now = ros_now
        self.clock = clock
        self.lock = threading.Lock()
        self.pending_clouds = []
        self.last_cloud_stamp = None
        self.last_processed_stamp = None
        self.odometry = []
        self.generation = 0
        self.last_published_source = None
        self.last_valid_received = None

    def invalid(self, reason):
        self.last_valid_received = None
        self.publish(dict(valid=False, frame="base_link", received=self.clock(),
                          points=[], reason=reason))

    def on_cloud(self, message):
        stamp = message.header.stamp.to_sec()
        with self.lock:
            if (not _number(stamp) or stamp <= 0 or self.last_cloud_stamp is not None
                    and stamp <= self.last_cloud_stamp):
                self.pending_clouds = []
                self.generation += 1
                self.invalid("replayed_or_invalid_cloud_time")
                return
            self.last_cloud_stamp = stamp
            # Odometry can trail the cloud by up to one period; keep a few frames
            # until a later odometry pose brackets them instead of dropping them.
            self.pending_clouds.append((message, stamp))
            self.pending_clouds = self.pending_clouds[-5:]

    def on_odometry(self, message):
        stamp = message.header.stamp.to_sec()
        with self.lock:
            if (not _number(stamp) or stamp <= 0 or self.odometry
                    and stamp <= self.odometry[-1].header.stamp.to_sec()):
                self.odometry[:] = []
                self.pending_clouds = []
                self.generation += 1
                self.invalid("replayed_or_invalid_odometry_time")
                return
            self.odometry.append(message)
            self.odometry[:] = self.odometry[-256:]

    def watchdog(self):
        with self.lock:
            timeout = (self.profile.get("model") or {}).get("sensor_timeout_s", 0)
            if (self.last_valid_received is None or not _number(timeout)
                    or not 0 <= self.clock() - self.last_valid_received <= timeout):
                self.invalid("sensor_timeout")

    def process_latest(self):
        with self.lock:
            if not self.pending_clouds or not self.odometry:
                return
            latest_odom_stamp = self.odometry[-1].header.stamp.to_sec()
            chosen_index = None
            for index in range(len(self.pending_clouds) - 1, -1, -1):
                if self.pending_clouds[index][1] <= latest_odom_stamp:
                    chosen_index = index
                    break
            if chosen_index is None:
                return
            message, stamp = self.pending_clouds[chosen_index]
            self.pending_clouds = self.pending_clouds[chosen_index + 1:]
            if (self.last_processed_stamp is not None
                    and stamp <= self.last_processed_stamp):
                return
            generation = self.generation
            odometry = list(self.odometry)
        try:
            observation = self._process(message, odometry)
        except (ValueError, TypeError, AttributeError, KeyError, OverflowError) as error:
            observation = dict(valid=False, frame="base_link", received=self.clock(),
                               points=[], reason=str(error))
        with self.lock:
            # A newer frame can be processed next. Publishing an older but still
            # fresh result is permitted only if no invalidating input arrived.
            if generation != self.generation:
                return
            source = observation.get("received")
            timeout = (self.profile.get("model") or {}).get("sensor_timeout_s", 0)
            if (observation.get("valid") and (not _number(timeout)
                    or not 0 <= self.clock() - source <= timeout)):
                self.invalid("processing_exceeded_sensor_timeout")
                return
            if observation.get("valid"):
                if self.last_published_source is not None and source <= self.last_published_source:
                    self.invalid("nonincreasing_observation_time")
                    return
                self.last_published_source = source
                self.last_valid_received = source
            else:
                self.last_valid_received = None
            self.publish(observation)

    def _process(self, message, odometry):
        profile = self.profile
        if not isinstance(profile, dict) or profile.get("verified") is not True:
            raise ValueError("unverified_profile")
        if (profile.get("body_frame") != "base_link"
                or message.header.frame_id != profile.get("cloud_frame")):
            raise ValueError("unexpected_cloud_frame")
        model = profile["model"]
        positive = ("odom_timeout_s", "max_odom_gap_s", "max_linear_motion_m_s",
                    "max_angular_motion_rad_s", "alignment_margin_m")
        nonnegative = ("max_scan_duration_s", "pose_error_m")
        if (not all(_number(model.get(k)) and model[k] > 0 for k in positive)
                or not all(_number(model.get(k)) and model[k] >= 0 for k in nonnegative)):
            raise ValueError("invalid_alignment_model")
        ros_now, now = self.ros_now(), self.clock()
        stamp = message.header.stamp.to_sec()
        age = ros_now - stamp
        if not _number(age) or not 0 <= age <= model["sensor_timeout_s"]:
            raise ValueError("stale_or_future_cloud")
        if not odometry:
            raise ValueError("missing_odometry")
        for item in odometry:
            if (item.header.frame_id != profile.get("odom_frame")
                    or item.child_frame_id != profile["body_frame"]):
                raise ValueError("unexpected_odometry_frame")
        current = odometry[-1]
        current_stamp = current.header.stamp.to_sec()
        current_age = ros_now - current_stamp
        if not 0 <= current_age <= model["odom_timeout_s"]:
            raise ValueError("stale_or_future_odometry")
        before = [item for item in odometry if item.header.stamp.to_sec() <= stamp]
        after = [item for item in odometry if item.header.stamp.to_sec() >= stamp]
        if not before or not after:
            raise ValueError("waiting_for_odometry_bracket")
        before, after = before[-1], after[0]
        if after.header.stamp.to_sec() - before.header.stamp.to_sec() > model["max_odom_gap_s"]:
            raise ValueError("odometry_bracket_gap")
        linear = current.twist.twist.linear
        angular = current.twist.twist.angular
        values = [linear.x, linear.y, linear.z, angular.x, angular.y, angular.z]
        if not all(_number(value) for value in values):
            raise ValueError("invalid_motion")
        if (math.sqrt(sum(value * value for value in values[:3])) > model["max_linear_motion_m_s"]
                or math.sqrt(sum(value * value for value in values[3:])) > model["max_angular_motion_rad_s"]):
            raise ValueError("motion_exceeds_alignment_model")
        mounting = profile["sensor_to_base"]
        origin = _transform(mounting)
        radius = model["max_range_m"] + math.sqrt(sum(v * v for v in origin))
        uncertainty = ((model["max_linear_motion_m_s"]
                        + radius * model["max_angular_motion_rad_s"])
                       * (current_age + model["max_scan_duration_s"]) + model["pose_error_m"])
        if uncertainty > model["alignment_margin_m"]:
            raise ValueError("alignment_error_exceeds_margin")
        current_pose = _matrix(*_pose(current))
        source_pose = _interpolate(before, after, stamp)
        mounting = _product(_product(_inverse(current_pose), source_pose), mounting)
        floor = dict(profile["floor"])
        if floor.get("frame") != profile["odom_frame"]:
            raise ValueError("floor_plane_frame_mismatch")
        plane = floor["plane"]
        if not isinstance(plane, (list, tuple)) or len(plane) != 4 or not all(_number(v) for v in plane):
            raise ValueError("invalid_floor_plane")
        floor["plane"] = [sum(current_pose[row][column] * plane[row] for row in range(3))
                          for column in range(3)] + [plane[3] + sum(
                              plane[row] * current_pose[row][3] for row in range(3))]
        columns = _ordered_columns(message, self.read_points, profile["layout"])
        observation = cloud_observation(columns, mounting, floor, model, now - age, now)
        if observation.get("valid"):
            observation["ray_coverage"]["required_margin_m"] = model["alignment_margin_m"]
            observation["diagnostics"].update(source_stamp=stamp,
                odom_stamp=current_stamp, alignment_error_bound_m=uncertainty)
        return observation


def main():
    # ROS message modules are loaded only by the executable entry point.
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2
    from std_msgs.msg import String

    rospy.init_node("airace_obstacle_sensor")
    profile = rospy.get_param("~profile", {})
    publisher = rospy.Publisher("/airace/obstacles", String, queue_size=1)

    def publish(value):
        publisher.publish(String(data=json.dumps(value, allow_nan=False)))

    sensor = ObstacleSensor(profile, point_cloud2.read_points, publish,
                            lambda: rospy.Time.now().to_sec())
    if not isinstance(profile, dict) or profile.get("verified") is not True:
        # Report the configuration fault without deserializing full-rate scans.
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            sensor.invalid("unverified_profile")
            rate.sleep()
        return
    rospy.Subscriber(rospy.get_param("~cloud_topic", "/rslidar_points"),
                     PointCloud2, sensor.on_cloud, queue_size=1)
    rospy.Subscriber(rospy.get_param("~odom_topic", "/odom"),
                     Odometry, sensor.on_odometry, queue_size=256)
    timer = rospy.Timer(rospy.Duration(0.1), lambda event: sensor.watchdog())
    rate = rospy.Rate(20)
    try:
        while not rospy.is_shutdown():
            sensor.process_latest()
            rate.sleep()
    finally:
        timer.shutdown()
        sensor.invalid("producer_stopped")


if __name__ == "__main__":
    main()
