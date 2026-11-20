"""Publish /obstacle_points from /filtered_points using relative-height split.

Optional onboard/replay helper. Requires ROS1 + sensor_msgs when executed as a
node. Filtering math lives in ground_relative_filter.py and is unit-tested
without ROS. Default floor_z=0 assumes prefiltered base_link clouds with the
ground near z=0 after a stable stand; operators must verify standing height.
"""
from __future__ import print_function

import math

try:
    from ground_relative_filter import split_clouds
except ImportError:
    from lite2_sim.hardware.ground_relative_filter import split_clouds  # type: ignore


def points_from_xyz(xyz_list, floor_z=0.0, min_above=0.05, max_above=1.5,
                    body_crop=True):
    """Pure helper used by tests and by the ROS callback path."""
    result = split_clouds(
        xyz_list,
        floor_z=floor_z,
        obstacle_min_above_m=min_above,
        obstacle_max_above_m=max_above,
        apply_body_crop=body_crop,
    )
    return result["obstacle_points"], result


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2
    import sensor_msgs.point_cloud2 as pc2

    rospy.init_node("obstacle_cloud_filter")
    floor_z = float(rospy.get_param("~floor_z", 0.0))
    min_above = float(rospy.get_param("~obstacle_min_above_m", 0.05))
    max_above = float(rospy.get_param("~obstacle_max_above_m", 1.5))
    body_crop = bool(rospy.get_param("~apply_body_crop", True))
    publisher = rospy.Publisher("/obstacle_points", PointCloud2, queue_size=1)

    def callback(message):
        xyz = []
        for item in pc2.read_points(message, field_names=("x", "y", "z"),
                                    skip_nans=True):
            x, y, z = item[:3]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                xyz.append((x, y, z))
        obstacles, _meta = points_from_xyz(
            xyz, floor_z=floor_z, min_above=min_above, max_above=max_above,
            body_crop=body_crop)
        header = message.header
        cloud = pc2.create_cloud_xyz32(header, obstacles)
        publisher.publish(cloud)

    rospy.Subscriber("/filtered_points", PointCloud2, callback, queue_size=1)
    rospy.loginfo(
        "obstacle_cloud_filter relative band [%.3f, %.3f] above floor_z=%.3f",
        min_above, max_above, floor_z)
    rospy.spin()


if __name__ == "__main__":
    main()
