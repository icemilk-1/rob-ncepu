"""Choose frontiers and submit them to the stock Nav2 navigation action."""

import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener


def connected_cells(traversable, row, col):
    """Restrict candidates to the component around Nav2's robot start cell."""
    height, width = traversable.shape
    reached = np.zeros_like(traversable)
    if not (0 <= row < height and 0 <= col < width):
        return reached
    # NavFn may clear its own start cell before search. All other cells use
    # the actual inflated Nav2 grid and are checked again by ComputePathToPose.
    queue = deque([(row, col)])
    reached[row, col] = True
    while queue:
        r, c = queue.popleft()
        for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
            if (0 <= nr < height and 0 <= nc < width and
                    traversable[nr, nc] and not reached[nr, nc]):
                reached[nr, nc] = True
                queue.append((nr, nc))
    reached[row, col] = traversable[row, col]
    return reached


def frontier_goals(static, costmap, position):
    """Rank observed viewpoints near unknown cells using Nav2's inflated costs."""
    a, b = static.info, costmap.info
    # Nav2's static layer uses an axis-aligned grid. Pair only matching snapshots.
    if (static.header.frame_id != costmap.header.frame_id or
            (a.width, a.height) != (b.width, b.height) or
            not math.isclose(a.resolution, b.resolution, abs_tol=1e-6) or
            not math.isclose(a.origin.position.x, b.origin.position.x, abs_tol=1e-6) or
            not math.isclose(a.origin.position.y, b.origin.position.y, abs_tol=1e-6)):
        return []
    occupancy = np.asarray(static.data, dtype=np.int8).reshape(a.height, a.width)
    costs = np.asarray(costmap.data, dtype=np.int8).reshape(b.height, b.width)
    unknown = occupancy == -1
    padded = np.pad(unknown, 1, constant_values=True)
    frontier = (occupancy == 0) & (padded[1:-1, :-2] | padded[1:-1, 2:] |
                                   padded[:-2, 1:-1] | padded[2:, 1:-1])
    rows, cols = np.where(frontier)
    if not rows.size:
        return []

    # Back off from the unknown boundary. The allowed cells and their obstacle
    # costs come directly from Nav2; no additional dilation is applied here.
    stride = max(1, round(.15 / a.resolution))
    radius = max(stride, round(.45 / a.resolution))
    viewpoints = np.zeros(frontier.shape, dtype=bool)
    for dr in range(-radius, radius + 1, stride):
        for dc in range(-radius, radius + 1, stride):
            if dr * dr + dc * dc > radius * radius:
                continue
            rr, cc = rows + dr, cols + dc
            inside = (rr >= 0) & (rr < a.height) & (cc >= 0) & (cc < a.width)
            viewpoints[rr[inside], cc[inside]] = True
    row = math.floor((position[1] - a.origin.position.y) / a.resolution)
    col = math.floor((position[0] - a.origin.position.x) / a.resolution)
    reachable = connected_cells((costs >= 0) & (costs < 99), row, col)
    rr, cc = np.where(viewpoints & (occupancy == 0) & reachable)
    x = a.origin.position.x + (cc + .5) * a.resolution
    y = a.origin.position.y + (rr + .5) * a.resolution
    distance = np.hypot(x - position[0], y - position[1])
    eligible = np.flatnonzero(distance >= .5)
    score = distance + costs[rr, cc] * .025
    # A near frontier must not fill the entire candidate budget with adjacent cells.
    buckets = set()
    goals = []
    for i in eligible[np.argsort(score[eligible], kind="stable")]:
        cell = (math.floor(x[i] / .6), math.floor(y[i] / .6))
        if cell in buckets:
            continue
        buckets.add(cell)
        goals.append((float(x[i]), float(y[i])))
        if len(goals) == 64:
            break
    return goals


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("frontier_explorer")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.costmap = None
        self.costmap_received = 0.0
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        self.create_subscription(OccupancyGrid, "global_costmap/costmap", self.on_costmap, latched)
        self.status = self.create_publisher(String, "~/status", latched)
        self.create_service(SetBool, "~/enable", self.set_enabled)
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.navigator = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.enabled = False
        self.generation = 0
        self.pending = None
        self.goal_handle = None
        self.retry_at = 0.0
        self.cooldown = {}
        self.last_report = None
        self.create_timer(.25, self.tick)
        self.report("disabled")

    def on_map(self, message):
        self.map = message

    def on_costmap(self, message):
        self.costmap = message
        self.costmap_received = time.monotonic()

    def report(self, state, goal=None):
        report = {"state": state, "goal": goal}
        if self.last_report != report:
            self.status.publish(String(data=json.dumps(report)))
            self.last_report = report

    def set_enabled(self, request, response):
        if self.enabled != request.data:
            self.enabled = request.data
            self.generation += 1
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.retry_at = 0.0
            if self.enabled:
                self.cooldown.clear()
            self.report("waiting_for_nav2" if self.enabled else "disabled")
        response.success = True
        return response

    def tick(self):
        now = time.monotonic()
        if not self.enabled:
            return
        if self.costmap is not None and now - self.costmap_received > 2.0:
            if self.goal_handle is not None:
                # The default recovery tree may still be active during a sensor outage.
                self.goal_handle.cancel_goal_async()
            self.report("waiting_for_costmap")
            return
        if self.pending is not None or self.goal_handle is not None or now < self.retry_at:
            return
        if (self.map is None or self.costmap is None or not self.planner.server_is_ready()
                or not self.navigator.server_is_ready()):
            self.report("waiting_for_nav2")
            return
        try:
            base = self.tf.lookup_transform(self.map.header.frame_id, "base_link", Time())
        except TransformException:
            self.report("waiting_for_pose")
            return
        position = (base.transform.translation.x, base.transform.translation.y)
        goals = frontier_goals(self.map, self.costmap, position)
        if not goals:
            self.retry_at = now + 1.0
            self.report("no_connected_frontier")
            return
        self.cooldown = {goal: until for goal, until in self.cooldown.items() if until > now}
        for goal in goals:
            if any(math.dist(goal, rejected) < .45 for rejected in self.cooldown):
                continue
            pose = PoseStamped()
            pose.header.frame_id = self.map.header.frame_id
            pose.pose.position.x, pose.pose.position.y = goal
            yaw = math.atan2(goal[1] - position[1], goal[0] - position[0])
            pose.pose.orientation.z = math.sin(yaw / 2.)
            pose.pose.orientation.w = math.cos(yaw / 2.)
            self.submit(self.planner, ComputePathToPose.Goal(goal=pose), pose, planning=True)
            self.report("checking_path", goal)
            return
        self.retry_at = now + 1.0
        self.report("waiting_for_frontier")

    def submit(self, client, command, pose, planning):
        generation = self.generation
        goal = (pose.pose.position.x, pose.pose.position.y)
        self.pending = client.send_goal_async(command)

        def accepted(future):
            self.pending = None
            handle = future.result()
            if not handle.accepted:
                if generation == self.generation:
                    self.cooldown[goal] = time.monotonic() + 2.0
                return
            self.goal_handle = handle
            if generation != self.generation or not self.enabled:
                handle.cancel_goal_async()
            elif not planning:
                self.report("navigating", goal)
            handle.get_result_async().add_done_callback(completed)

        def completed(future):
            self.goal_handle = None
            if generation != self.generation or not self.enabled:
                return
            result = future.result()
            if (planning and result.status == GoalStatus.STATUS_SUCCEEDED
                    and len(result.result.path.poses) > 1
                    and time.monotonic() - self.costmap_received <= 2.0):
                self.submit(self.navigator, NavigateToPose.Goal(pose=pose), pose, planning=False)
            else:
                self.cooldown[goal] = time.monotonic() + (20.0 if not planning else 3.0)
                if not planning:
                    self.retry_at = time.monotonic() + 1.0
                    self.report("goal_reached" if result.status == GoalStatus.STATUS_SUCCEEDED
                                else "goal_failed", goal)

        self.pending.add_done_callback(accepted)


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
