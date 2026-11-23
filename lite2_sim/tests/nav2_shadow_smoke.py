"""Exercise Nav2 with a simulated pose, map and LiDAR in a local ROS domain."""
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage


class Fixture(Node):
    def __init__(self):
        super().__init__("fixture", namespace="airace_nav2")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", latched)
        self.tf_pub = self.create_publisher(TFMessage, "tf", QoSProfile(depth=20))
        self.static_pub = self.create_publisher(TFMessage, "tf_static", latched)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "rslidar_points", qos_profile_sensor_data)
        self.create_subscription(Twist, "cmd_vel", self.command, 10)
        self.create_subscription(Twist, "cmd_vel_nav", self.raw_command, 10)
        self.create_subscription(Path, "plan", self.path, 10)
        self.create_subscription(OccupancyGrid, "global_costmap/costmap", self.global_map, latched)
        self.create_subscription(OccupancyGrid, "local_costmap/costmap", self.local_map, latched)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.last_command = 0.
        self.max_v = self.max_w = 0.
        self.max_raw_v = 0.
        self.plans = 0
        self.global_grid = None
        self.local_grid = None
        self.clear_obstacle = False
        self.static_first_row = 55 if os.environ.get("AIRACE_SHADOW_NEAR_OBSTACLE") == "1" else 70
        self.create_timer(.05, self.tick)
        self.publish_map()
        self.static_pub.publish(TFMessage(transforms=[self.transform("base_link", "rslidar", .243, 0., 0.)]))

    def transform(self, parent, child, x, y, yaw):
        t = TransformStamped()
        t.header.frame_id = parent
        t.header.stamp = self.get_clock().now().to_msg()
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    def command(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.max_v = max(self.max_v, abs(self.v))
        self.max_w = max(self.max_w, abs(self.w))
        self.last_command = time.monotonic()

    def raw_command(self, msg):
        self.max_raw_v = max(self.max_raw_v, abs(msg.linear.x))

    def path(self, msg):
        self.plans += bool(msg.poses)

    def global_map(self, msg):
        self.global_grid = msg

    def local_map(self, msg):
        self.local_grid = msg

    @staticmethod
    def sample(grid, x, y):
        if grid is None:
            return None
        info = grid.info
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        if 0 <= col < info.width and 0 <= row < info.height:
            return grid.data[row * info.width + col]
        return None

    def dynamic_cell(self):
        return tuple(self.sample(grid, .925, -.725)
                     for grid in (self.local_grid, self.global_grid))

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution, m.info.width, m.info.height = .05, 160, 100
        m.info.origin.position.x, m.info.origin.position.y = -2., -2.5
        m.info.origin.orientation.w = 1.
        # Use the same static witness in both cases. The near variant also
        # exercises bypass and terminal convergence after a lateral detour.
        m.data = [100 if row < 10 or row >= 90 or col < 5 or col >= 155 or (
            58 <= col <= 64 and self.static_first_row <= row < self.static_first_row + 10) else 0
            for row in range(m.info.height) for col in range(m.info.width)]
        self.map_pub.publish(m)

    def tick(self):
        if time.monotonic() - self.last_command > .25:
            self.v = self.w = 0.
        self.x += .05 * self.v * math.cos(self.yaw)
        self.y += .05 * self.v * math.sin(self.yaw)
        self.yaw += .05 * self.w
        odom = self.transform("odom", "base_link", self.x, self.y, self.yaw)
        self.tf_pub.publish(TFMessage(transforms=[self.transform("map", "odom", 0., 0., 0.), odom]))
        m = Odometry(header=odom.header, child_frame_id=odom.child_frame_id)
        m.pose.pose.position.x, m.pose.pose.position.y = self.x, self.y
        m.pose.pose.orientation = odom.transform.rotation
        m.twist.twist.linear.x, m.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(m)
        # A narrow fan of background returns crosses the previously marked cell
        # despite the two costmaps having independently discretized ray origins.
        returns = ([(1.607, -1.450 + index * .01) for index in range(-10, 11)]
                   if self.clear_obstacle else [(.925, -.725)])
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        points = []
        for world_x, world_y in returns:
            dx, dy = world_x - self.x, world_y - self.y
            points.append((c * dx + s * dy - .243, -s * dx + c * dy, 0.))
        header = Header(stamp=odom.header.stamp, frame_id="rslidar")
        self.cloud_pub.publish(create_cloud_xyz32(header, points))


def wait(node, predicate, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if predicate():
            return
    raise RuntimeError("Timed out waiting for " + str(predicate))


def main():
    rclpy.init()
    node = Fixture()
    try:
        wait(node, lambda: node.client.server_is_ready() and node.global_grid is not None, 20.)
        try:
            wait(node, lambda: node.dynamic_cell() == (100, 100), 7.)
            node.clear_obstacle = True
            wait(node, lambda: node.dynamic_cell() == (0, 0), 7.)
        except RuntimeError as error:
            raise RuntimeError(f"LiDAR matched subscribers={node.cloud_pub.get_subscription_count()}, "
                               f"clear phase={node.clear_obstacle}, "
                               f"local/global cell costs={node.dynamic_cell()}") from error
        static_y = (node.static_first_row + 4.5) * .05 - 2.5
        assert node.sample(node.local_grid, 1.0, static_y) == 100
        assert node.sample(node.global_grid, 1.0, static_y) == 100
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = 2.5
        goal.pose.pose.orientation.w = 1.
        future = node.client.send_goal_async(goal)
        wait(node, future.done, 5.)
        handle = future.result()
        assert handle.accepted
        result = handle.get_result_async()
        try:
            wait(node, result.done, 45.)
        except RuntimeError as error:
            raise RuntimeError(f"navigation timed out at ({node.x:.3f}, {node.y:.3f}), "
                               f"yaw={node.yaw:.3f}, plans={node.plans}, "
                               f"peak speeds: controller={node.max_raw_v:.3f}, "
                               f"smoothed={node.max_v:.3f}, rotation={node.max_w:.3f}") from error
        status = result.result().status
        assert status == GoalStatus.STATUS_SUCCEEDED, (status, node.x, node.y, node.plans)
        assert math.hypot(node.x - 2.5, node.y) < .22
        assert node.plans >= 2
        assert 0 < node.max_v <= .301 and 0 < node.max_w <= .651
        print(f"global/local costmap mark and clear passed; plan_count={node.plans}; "
              f"goal_pose=({node.x:.3f},{node.y:.3f}); "
              f"peak_v={node.max_v:.3f}; peak_w={node.max_w:.3f}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
