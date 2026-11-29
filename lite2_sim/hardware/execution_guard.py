"""Pure command validation shared by the ROS bridge and regression tests."""
import math

MAX_FORWARD_M_S = 3.0
MAX_REVERSE_M_S = 3.0
MAX_YAW_RAD_S = 3.0
DEPTH_TIMEOUT_S = 0.5
# 加速度硬上限与速度同一操作员决定（0–3，2026-11-22）。桥侧 limit_acceleration
# 缺省引用这两个常量，跨层测试锁定它们与 host config DEFAULTS 相等。
MAX_FORWARD_ACCEL_M_S2 = 3.0
MAX_YAW_ACCEL_RAD_S2 = 3.0
# Operator decision 2026-11-22: navigation speed/angular range adjustable 0–3.
ONBOARD_MAX_FORWARD_M_S = 3.0
ONBOARD_MAX_REVERSE_M_S = 3.0
ONBOARD_MAX_YAW_RAD_S = 3.0


def fresh(timestamp, now, timeout):
    return (isinstance(timestamp, (int, float)) and math.isfinite(timestamp)
            and 0.0 <= now - timestamp <= timeout)


def onboard_depth_time(image, ros_now, monotonic_now, previous_stamp):
    """Translate a fresh, advancing local ROS depth frame to bridge monotonic time."""
    stamp = image.header.stamp.to_sec()
    bytes_per_pixel = {"16UC1": 2, "32FC1": 4}.get(image.encoding)
    if (not image.header.frame_id or bytes_per_pixel is None
            or image.width <= 0 or image.height <= 0
            or image.step < image.width * bytes_per_pixel
            or len(image.data) != image.step * image.height):
        raise ValueError("invalid_depth_image")
    if not math.isfinite(stamp) or not math.isfinite(ros_now) or not 0 < stamp <= ros_now:
        raise ValueError("invalid_depth_stamp")
    if ros_now - stamp > DEPTH_TIMEOUT_S:
        raise ValueError("late_depth_frame")
    if previous_stamp is not None and stamp <= previous_stamp:
        raise ValueError("replayed_depth_stamp")
    return stamp, monotonic_now - (ros_now - stamp)


def limit_acceleration(requested, previous, acceleration, elapsed):
    """Limit each increase in speed. A stop or direction change can go to zero immediately."""
    if requested * previous < 0.0:
        return 0.0
    if abs(requested) <= abs(previous):
        return requested
    return math.copysign(min(abs(requested), abs(previous) + acceleration * elapsed), requested)


def guarded_velocity(request, now, state, armed, mode_confirmed, depth_time,
                     limits=None):
    linear, angular, created = request
    reason = None
    if not armed:
        reason = "disarmed"
    elif not mode_confirmed:
        reason = "mode_unconfirmed"
    elif not fresh(state.get("received"), now, 0.3):
        reason = "stale_state"
    elif not fresh(state.get("command_received"), now, 0.3):
        reason = "stale_command_feedback"
    elif not fresh(depth_time, now, DEPTH_TIMEOUT_S):
        reason = "stale_depth"
    elif state.get("basic") != 6:
        reason = "motion_mode_not_ready"
    elif state.get("error_state", 0):
        reason = "vendor_error"
    elif max(abs(v) for v in state.get("joystick", [1.0])) >= 0.03:
        reason = "remote_takeover"
    elif max(abs(v) for v in state.get("rpy_deg", [180])[:2]) > 18:
        reason = "body_tilt"
    elif not fresh(created, now, 0.25):
        reason = "command_timeout"
    elif not all(math.isfinite(v) for v in (linear, angular)):
        reason = "invalid_command"
    if reason:
        return 0.0, 0.0, reason
    configured = limits if limits is not None else {}
    try:
        forward = float(configured.get("max_forward_m_s", MAX_FORWARD_M_S))
        reverse = float(configured.get("max_reverse_m_s", MAX_REVERSE_M_S))
        yaw = float(configured.get("max_yaw_rad_s", MAX_YAW_RAD_S))
    except (AttributeError, TypeError, ValueError, OverflowError):
        return 0.0, 0.0, "invalid_limits"
    if not all(math.isfinite(value) and value >= 0 for value in (forward, reverse, yaw)):
        return 0.0, 0.0, "invalid_limits"
    return (max(-reverse, min(forward, linear)),
            max(-yaw, min(yaw, angular)), "enabled")
