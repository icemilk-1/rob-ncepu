"""CMU `local_planner` / `pathFollower` safety-isolated relay for Lite2.

Reuses the exact Unix-socket wire protocol from ``teb_cmd_vel_adapter`` so
``OnboardNode`` / ``TebSuggestionBackend`` / ``SafetyCore`` require zero
protocol changes:
  * Publishes ``/way_point`` (geometry_msgs/PointStamped) & ``/stop`` (std_msgs/Int8)
  * Subscribes to ``/airace/cmu/cmd_vel`` (geometry_msgs/TwistStamped) ONLY while
    a goal is active, never publishing directly to ``/cmd_vel`` or the vendor bridge.
  * Unsubscribes and latches ``/stop = 2`` immediately on arrival or cancel.
"""
import math
import threading

try:
    from teb_cmd_vel_adapter import TebRelayCore, TebRelayServer, _finite, _now
except ImportError:
    from .teb_cmd_vel_adapter import TebRelayCore, TebRelayServer, _finite, _now


class CmuGoalController(object):
    """Testable ROS-free coordinator for CMU localPlanner waypoint/stop flow."""

    def __init__(self, adapter, publish_waypoint, publish_stop,
                 subscribe_cmd_vel, unsubscribe_cmd_vel,
                 goal_tolerance_m=0.25, monotonic=None):
        self.adapter = adapter
        self.publish_waypoint = publish_waypoint
        self.publish_stop = publish_stop
        self.subscribe_cmd_vel = subscribe_cmd_vel
        self.unsubscribe_cmd_vel = unsubscribe_cmd_vel
        self.goal_tolerance_m = max(0.05, float(goal_tolerance_m))
        self._monotonic = monotonic if callable(monotonic) else _now
        self._lock = threading.RLock()
        self._active_token = None
        self._goal_id = None
        self._goal_xy = None
        self._pose_xyz = (0.0, 0.0, 0.0)
        self._started_at = 0.0
        self._cmd_frames = 0

    def update_pose(self, x, y, z=0.0):
        """Track robot pose in map frame; emit STATUS_SUCCEEDED on arrival."""
        if not (_finite(x) and _finite(y) and _finite(z)):
            return False
        completed_goal_id = None
        arrived = False
        frames = 0
        with self._lock:
            self._pose_xyz = (float(x), float(y), float(z))
            if self._active_token is None or self._goal_xy is None:
                return False
            gx, gy = self._goal_xy
            dist = math.hypot(float(x) - gx, float(y) - gy)
            if dist <= self.goal_tolerance_m:
                arrived = True
                completed_goal_id = self._goal_id
                frames = self._cmd_frames
                self._clear_locked()
        if arrived:
            self.unsubscribe_cmd_vel()
            self.publish_stop(2)
            self.adapter.send_status("STATUS_SUCCEEDED", goal_id=completed_goal_id,
                                     age_s=0.0, cmd_frames=frames)
            self.adapter.send_result("STATUS_SUCCEEDED", completed_goal_id)
            return True
        return False

    def on_goal(self, x, y, _yaw=None, goal_id=None):
        if not (_finite(x) and _finite(y)):
            self.adapter.send_result("goal_rejected", goal_id)
            return
        self.on_cancel(silent=True)
        token = object()
        with self._lock:
            self._active_token = token
            self._goal_id = goal_id
            self._goal_xy = (float(x), float(y))
            self._started_at = self._monotonic()
            self._cmd_frames = 0
            cur_z = self._pose_xyz[2]
        self.publish_stop(0)
        self.publish_waypoint(float(x), float(y), cur_z)
        self.subscribe_cmd_vel(token, goal_id)
        self.adapter.send_status("ACTIVE", goal_id=goal_id, age_s=0.0, cmd_frames=0)

    def on_cancel(self, silent=False):
        with self._lock:
            goal_id = self._goal_id
            was_active = self._active_token is not None
            self._clear_locked()
        self.unsubscribe_cmd_vel()
        self.publish_stop(2)
        if was_active and not silent and goal_id is not None:
            self.adapter.send_status("CANCELLED", goal_id=goal_id, age_s=0.0, cmd_frames=0)

    def on_twist(self, token, goal_id, linear, angular):
        with self._lock:
            if self._active_token is not token:
                return False
            self._cmd_frames += 1
            frames = self._cmd_frames
            age = max(0.0, self._monotonic() - self._started_at)
        ok = self.adapter.send_cmd_vel(linear, angular, goal_id)
        if ok and frames == 1:
            self.adapter.send_status("ACTIVE", goal_id=goal_id, age_s=age, cmd_frames=frames)
        return ok

    def on_tick(self):
        with self._lock:
            if self._active_token is None or self._goal_xy is None:
                return
            gx, gy = self._goal_xy
            cur_z = self._pose_xyz[2]
            goal_id = self._goal_id
            age = max(0.0, self._monotonic() - self._started_at)
            frames = self._cmd_frames
        self.publish_waypoint(gx, gy, cur_z)
        self.adapter.send_status("STATUS_ACTIVE", goal_id=goal_id, age_s=age, cmd_frames=frames)

    def _clear_locked(self):
        self._active_token = None
        self._goal_id = None
        self._goal_xy = None
        self._started_at = 0.0


def main(argv=None):  # noqa: ARG001
    """ROS Melodic entry point (Python 2.7)."""
    import rospy
    from geometry_msgs.msg import PointStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Int8

    rospy.init_node("cmu_cmd_vel_adapter")

    socket_path = rospy.get_param("~socket_path", "/dev/shm/airace-teb.sock")
    max_linear = float(rospy.get_param("~max_linear_m_s", 0.35))
    min_linear = max(-0.10, float(rospy.get_param("~min_linear_m_s", -0.10)))
    max_angular = float(rospy.get_param("~max_angular_rad_s", 0.35))
    goal_tol = float(rospy.get_param("~goal_tolerance_m", 0.25))
    cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/airace/cmu/cmd_vel")

    wp_pub = rospy.Publisher("/way_point", PointStamped, queue_size=2)
    stop_pub = rospy.Publisher("/stop", Int8, queue_size=2, latch=True)
    stop_pub.publish(Int8(data=2))

    sub_holder = [None]
    ctrl_holder = [None]

    def publish_waypoint(x, y, z):
        msg = PointStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)
        wp_pub.publish(msg)

    def publish_stop(level):
        stop_pub.publish(Int8(data=int(level)))

    def unsubscribe_cmd_vel():
        if sub_holder[0] is not None:
            sub_holder[0].unregister()
            sub_holder[0] = None

    def subscribe_cmd_vel(token, goal_id):
        unsubscribe_cmd_vel()
        sub_holder[0] = rospy.Subscriber(
            cmd_vel_topic,
            TwistStamped,
            lambda msg: ctrl_holder[0].on_twist(token, goal_id, msg.twist.linear.x, msg.twist.angular.z),
            queue_size=1,
        )

    core = TebRelayCore(
        max_linear_m_s=max_linear,
        min_linear_m_s=min_linear,
        max_angular_rad_s=max_angular,
    )
    adapter = TebRelayServer(socket_path, core=core)
    controller = CmuGoalController(
        adapter=adapter,
        publish_waypoint=publish_waypoint,
        publish_stop=publish_stop,
        subscribe_cmd_vel=subscribe_cmd_vel,
        unsubscribe_cmd_vel=unsubscribe_cmd_vel,
        goal_tolerance_m=goal_tol,
    )
    ctrl_holder[0] = controller
    adapter.on_goal = controller.on_goal
    adapter.on_cancel = controller.on_cancel

    def on_odom(msg):
        pos = msg.pose.pose.position
        controller.update_pose(pos.x, pos.y, pos.z)

    rospy.Subscriber("/state_estimation", Odometry, on_odom, queue_size=5)
    adapter.start()
    rospy.Timer(rospy.Duration(0.5), lambda _evt: controller.on_tick())
    rospy.on_shutdown(lambda: (controller.on_cancel(silent=True), adapter.stop()))
    rospy.loginfo(
        "cmu_cmd_vel_adapter: listening on %s (topic=%s limits linear [%.2f, %.2f] angular [%.2f, %.2f])",
        socket_path, cmd_vel_topic, min_linear, max_linear, -max_angular, max_angular,
    )
    rospy.spin()


if __name__ == "__main__":
    main()
