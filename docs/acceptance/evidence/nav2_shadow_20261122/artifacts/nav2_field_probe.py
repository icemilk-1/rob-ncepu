"""Validate read-only field data in Nav2 and sample disconnected MPPI output."""
import json
import math
import os
import time
from collections import Counter
from collections import defaultdict

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener


class FieldProbe(Node):
    def __init__(self):
        live = os.environ.get("AIRACE_NAV2_LIVE_TEST") == "true"
        super().__init__("field_probe", namespace="airace_nav2", cli_args=[
            "--ros-args", "-r", "/tf:=/airace_nav2/tf", "-r", "/tf_static:=/airace_nav2/tf_static",
            "-p", f"use_sim_time:={'false' if live else 'true'}",
        ])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.odom = self.cloud = self.local = self.global_grid = None
        self.speed = None
        self.received_at = defaultdict(list)
        self.source_lag_s = defaultdict(list)
        self.frontier = None
        self.map_pub = None if live else self.create_publisher(OccupancyGrid, "map", latched)
        self.create_subscription(OccupancyGrid, "map" if live else "projected_map_raw",
                                 self.on_map, latched)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(PointCloud2, "rslidar_points", self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "local_costmap/costmap", self.on_local, latched)
        self.create_subscription(OccupancyGrid, "global_costmap/costmap", self.on_global, latched)
        self.create_subscription(Twist, "cmd_vel", self.on_command, 10)
        self.create_subscription(String, "frontier_explorer/status", self.on_frontier, latched)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.navigator = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def on_map(self, msg):
        info = msg.info
        if (info.resolution <= 0 or info.width == 0 or info.height == 0 or
                len(msg.data) != info.width * info.height):
            return
        # The legacy OctoMap projection is axis-aligned and leaves this quaternion unset.
        orientation = info.origin.orientation
        if (orientation.x, orientation.y, orientation.z, orientation.w) == (0., 0., 0., 0.):
            orientation.w = 1.
        self.map = msg
        if self.map_pub is not None:
            self.map_pub.publish(msg)

    def on_odom(self, msg):
        self.odom = msg
        self.measure("odom", msg)

    def on_cloud(self, msg):
        self.cloud = msg
        self.measure("cloud", msg)

    def on_local(self, msg):
        self.local = msg
        self.measure("local_costmap", msg)

    def on_global(self, msg):
        self.global_grid = msg
        self.measure("global_costmap", msg)

    def on_command(self, msg):
        self.received_at["cmd_vel"].append(time.monotonic())
        if abs(msg.linear.x) > 0.001 or abs(msg.angular.z) > 0.001:
            self.speed = (msg.linear.x, msg.angular.z)

    def measure(self, name, msg):
        self.received_at[name].append(time.monotonic())
        stamp = msg.header.stamp
        source_time = stamp.sec + stamp.nanosec * 1e-9
        if source_time > 0:
            self.source_lag_s[name].append(self.get_clock().now().nanoseconds * 1e-9 - source_time)

    def print_metrics(self):
        for name, samples in sorted(self.received_at.items()):
            intervals = [end - start for start, end in zip(samples, samples[1:])]
            lag = self.source_lag_s[name]
            print(f"METRIC {name} count={len(samples)} "
                  f"median_interval_s={sorted(intervals)[len(intervals)//2] if intervals else 'n/a'} "
                  f"max_interval_s={max(intervals) if intervals else 'n/a'} "
                  f"max_source_lag_s={max(lag) if lag else 'n/a'}", flush=True)

    def on_frontier(self, msg):
        self.frontier = json.loads(msg.data)

    def wait(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def ready(self):
        return (all(msg is not None for msg in (self.map, self.odom, self.cloud,
                                                self.local, self.global_grid))
                and (self.map.info.width, self.map.info.height) ==
                (self.global_grid.info.width, self.global_grid.info.height)
                and self.planner.server_is_ready() and self.navigator.server_is_ready())

    def wait_active(self, name):
        client = self.create_client(GetState, f"{name}/get_state")
        deadline = time.monotonic() + 6
        try:
            while time.monotonic() < deadline:
                if not self.wait(client.service_is_ready, .5):
                    continue
                response = client.call_async(GetState.Request())
                if self.wait(response.done, .5) and response.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    return
                rclpy.spin_once(self, timeout_sec=.05)
            raise RuntimeError(f"Lifecycle node did not activate: {name}")
        finally:
            self.destroy_client(client)

    def plan(self):
        base = self.tf.lookup_transform("map", "base_link", Time())
        self.tf.lookup_transform("base_link", "rslidar", Time())
        x, y = base.transform.translation.x, base.transform.translation.y
        q = base.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        grid = self.global_grid
        info = grid.info
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        print(f"Robot in map ({x:.3f}, {y:.3f}) grid row={row} col={col}", flush=True)
        # Try nearby observed free cells in front first. Let NavFn validate reachability.
        candidates = {}
        nearby_costs = Counter()
        for r in range(max(0, row - 30), min(info.height, row + 31)):
            for c in range(max(0, col - 30), min(info.width, col + 31)):
                gx = info.origin.position.x + (c + .5) * info.resolution
                gy = info.origin.position.y + (r + .5) * info.resolution
                distance = math.hypot(gx - x, gy - y)
                if not .55 <= distance <= 1.20:
                    continue
                cost = grid.data[r * info.width + c]
                nearby_costs[cost] += 1
                if not 0 <= cost < 99:
                    continue
                heading = math.atan2(gy - y, gx - x)
                sector = round(heading / (math.pi / 6))
                score = math.cos(heading - yaw) - abs(distance - .80) - cost / 100.
                candidate = (score, gx, gy)
                if sector not in candidates or candidate > candidates[sector]:
                    candidates[sector] = candidate
        print(f"Near-field costmap cells: "
              f"traversable={sum(n for cost, n in nearby_costs.items() if 0 <= cost < 99)}, "
              f"occupied_or_inscribed={nearby_costs[99] + nearby_costs[100]}, "
              f"unknown={nearby_costs[-1]}", flush=True)
        for _, gx, gy in sorted(candidates.values(), reverse=True)[:6]:
            goal = ComputePathToPose.Goal()
            goal.goal.header.frame_id = "map"
            goal.goal.pose.position.x = gx
            goal.goal.pose.position.y = gy
            goal.goal.pose.orientation.z = math.sin(yaw / 2)
            goal.goal.pose.orientation.w = math.cos(yaw / 2)
            future = self.planner.send_goal_async(goal)
            if not self.wait(future.done, 3) or not future.result().accepted:
                print("planner goal not accepted", flush=True)
                continue
            result = future.result().get_result_async()
            if self.wait(result.done, 5) and result.result().status == GoalStatus.STATUS_SUCCEEDED:
                path = result.result().result.path
                if len(path.poses) > 1:
                    return path
            status = result.result().status if result.done() else "timeout"
            print(f"planner candidate status={status}", flush=True)
        raise RuntimeError(f"No near-field path on captured map ({len(candidates)} free candidates)")

    def test_exploration(self):
        client = self.create_client(SetBool, "frontier_explorer/enable")
        if not self.wait(client.service_is_ready, 3):
            raise RuntimeError("Frontier exploration service unavailable")
        enable = client.call_async(SetBool.Request(data=True))
        if not self.wait(enable.done, 2) or not enable.result().success:
            raise RuntimeError("Failed to start frontier exploration")
        try:
            if not self.wait(lambda: self.frontier and self.frontier['state'] == 'navigating'
                             and self.speed is not None, 12):
                raise RuntimeError(f"Exploration produced no motion candidate: {self.frontier}")
            vx, wz = self.speed
            if not (0 <= vx <= .301 and abs(wz) <= .651):
                raise RuntimeError(f"Exploration velocity outside bounds: {(vx, wz)}")
            print(f"Autonomous frontier {self.frontier['goal']} through default Nav2 tree, "
                  f"MPPI vx={vx:.3f} m/s wz={wz:.3f} rad/s", flush=True)
        finally:
            disable = client.call_async(SetBool.Request(data=False))
            self.wait(disable.done, 2)


def main():
    rclpy.init()
    probe = FieldProbe()
    try:
        if not probe.wait(probe.ready, 24):
            observed = [name for name in ("map", "odom", "cloud", "local", "global_grid")
                        if getattr(probe, name) is not None]
            raise RuntimeError(f"Replay inputs or costmaps missing, received {observed}")
        print(f"Field inputs map={probe.map.info.width}x{probe.map.info.height} "
              f"odom={probe.odom.header.frame_id}->{probe.odom.child_frame_id} "
              f"cloud={probe.cloud.width * probe.cloud.height} points in {probe.cloud.header.frame_id}; "
              f"local={probe.local.info.width}x{probe.local.info.height} "
              f"global={probe.global_grid.info.width}x{probe.global_grid.info.height}", flush=True)
        if not probe.wait(lambda: probe.tf.can_transform("map", "base_link", Time())
                          and probe.tf.can_transform("base_link", "rslidar", Time()), 5):
            raise TransformException("Field TF chain unavailable")
        probe.wait_active("bt_navigator")
        probe.wait_active("velocity_smoother")
        # The costmaps and planner action server exist before their lifecycle
        # activation; planning before them aborts every goal (2026-11-22 first
        # live shadow run). Wait for the servers that must own the path.
        probe.wait_active("planner_server")
        probe.wait_active("controller_server")
        # The costmaps request TF at their activation time; let the mirrored TF
        # buffer cover it before the first plan (2026-11-22 startup race).
        probe.wait(lambda: False, 3.0)
        if os.environ.get("AIRACE_NAV2_EXPLORE_TEST") == "true":
            probe.test_exploration()
            return
        path = probe.plan()
        print(f"NavFn path: {len(path.poses)} poses", flush=True)
        goal = NavigateToPose.Goal(pose=path.poses[-1])
        future = probe.navigator.send_goal_async(goal)
        if not probe.wait(future.done, 3) or not future.result().accepted:
            raise RuntimeError("NavigateToPose did not accept the field goal")
        handle = future.result()
        outcome = handle.get_result_async()
        try:
            probe.wait(lambda: probe.speed is not None or outcome.done(), 6)
            if probe.speed is None:
                status = outcome.result().status if outcome.done() else None
                raise RuntimeError(f"No nonzero MPPI velocity from field path (action status={status})")
            vx, wz = probe.speed
            if not (0 <= vx <= .301 and abs(wz) <= .651):
                raise RuntimeError(f"Shadow velocity outside bounds: {(vx, wz)}")
            print(f"Default Nav2 tree to disconnected MPPI output: vx={vx:.3f} m/s, "
                  f"wz={wz:.3f} rad/s", flush=True)
            duration = float(os.environ.get("AIRACE_NAV2_OBSERVE_S", "0"))
            if duration > 0:
                self_end = time.monotonic() + duration
                while time.monotonic() < self_end:
                    rclpy.spin_once(probe, timeout_sec=0.05)
                probe.print_metrics()
        finally:
            if not outcome.done():
                cancel = handle.cancel_goal_async()
                probe.wait(cancel.done, 3)
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
