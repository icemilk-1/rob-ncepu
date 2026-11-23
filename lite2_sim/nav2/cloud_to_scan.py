"""Project the self-filtered LiDAR cloud onto a planar scan for Nav2."""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields


class CloudToScan(Node):
    def __init__(self):
        super().__init__("navigation_scan")
        self.scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "rslidar_points", self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, cloud):
        if not cloud.width or not cloud.height or not cloud.header.frame_id:
            return
        try:
            dtype = dtype_from_fields(cloud.fields, point_step=cloud.point_step)
            dtype = dtype.newbyteorder(">" if cloud.is_bigendian else "<")
            points = np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
                                strides=(cloud.row_step, cloud.point_step))
            x, y, z = points["x"].ravel(), points["y"].ravel(), points["z"].ravel()
        except (ValueError, TypeError, KeyError, BufferError):
            return
        scan = LaserScan(header=cloud.header)
        beams = 720
        scan.angle_min = -math.pi
        scan.angle_increment = 2.0 * math.pi / beams
        scan.angle_max = scan.angle_min + (beams - 1) * scan.angle_increment
        scan.range_min, scan.range_max = .35, 3.5
        # This is the band used by the standing Xavier LaserScan trial.
        ranges = np.hypot(x, y)
        keep = ((z >= -.18) & (z <= .25) & (ranges >= scan.range_min) &
                (ranges <= scan.range_max) & np.isfinite(ranges))
        indices = np.floor((np.arctan2(y[keep], x[keep]) + math.pi) /
                           scan.angle_increment).astype(np.int32) % beams
        closest = np.full(beams, np.inf, dtype=np.float32)
        np.minimum.at(closest, indices, ranges[keep])
        scan.ranges = closest.tolist()
        self.scan.publish(scan)


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
