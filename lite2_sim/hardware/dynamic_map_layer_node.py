#!/usr/bin/env python
"""Optional ROS1 adapter for DynamicObstacleLayer (no motion/control topics)."""
from __future__ import print_function


def main():
    import math
    import rospy
    import tf2_ros
    import tf.transformations as transformations
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2
    from std_msgs.msg import Header

    try:
        from dynamic_obstacle_layer import DynamicObstacleLayer, _finite
    except ImportError:
        from lite2_sim.hardware.dynamic_obstacle_layer import DynamicObstacleLayer, _finite

    rospy.init_node("p5_dynamic_map_layer")
    layer = DynamicObstacleLayer(
        enabled=rospy.get_param("~dynamic_obstacle_enabled", True),
        observation_timeout=rospy.get_param("~observation_timeout", 2.0),
        free_evidence_threshold=rospy.get_param("~free_evidence_threshold", 3),
        dynamic_obstacle_decay=rospy.get_param("~dynamic_obstacle_decay", 8.0),
        local_map_window=rospy.get_param("~local_map_window", 8.0),
        sensor_stale_timeout=rospy.get_param("~sensor_stale_timeout", 0.5))
    map_topic = rospy.get_param("~map_topic", "/projected_map")
    cloud_topic = rospy.get_param("~cloud_topic", "/rslidar_points")
    output_topic = rospy.get_param("~output_topic", "/p5_dynamic_map")
    min_z = float(rospy.get_param("~pointcloud_min_z", 0.15))
    max_z = float(rospy.get_param("~pointcloud_max_z", 1.5))
    publisher = rospy.Publisher(output_topic, OccupancyGrid, queue_size=1, latch=True)
    tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(20.0))
    listener = tf2_ros.TransformListener(tf_buffer)
    latest = {"map": None}

    def map_callback(message):
        latest["map"] = message

    def cloud_callback(message):
        grid = latest["map"]
        if grid is None or not message.header.stamp or message.header.stamp.to_sec() <= 0:
            return
        try:
            transform = tf_buffer.lookup_transform(
                grid.header.frame_id, message.header.frame_id,
                message.header.stamp, rospy.Duration(0.05))
        except Exception as error:
            rospy.logwarn_throttle(5.0, "P5 dynamic layer skipped cloud: TF at acquisition time unavailable: %s" % error)
            return
        t = transform.transform.translation
        q = transform.transform.rotation
        rotation = transformations.quaternion_matrix((q.x, q.y, q.z, q.w))[:3, :3]
        sensor = (t.x, t.y)
        points = []
        try:
            for x, y, z in point_cloud2.read_points(
                    message, field_names=("x", "y", "z"), skip_nans=True):
                xyz = rotation.dot((float(x), float(y), float(z))) + (t.x, t.y, t.z)
                if all(_finite(float(v)) for v in xyz) and min_z <= xyz[2] <= max_z:
                    points.append((float(xyz[0]), float(xyz[1])))
        except Exception as error:
            rospy.logwarn_throttle(5.0, "P5 dynamic layer skipped malformed cloud: %s" % error)
            return
        origin = grid.info.origin
        qmap = origin.orientation
        norm = math.sqrt(qmap.x*qmap.x + qmap.y*qmap.y + qmap.z*qmap.z + qmap.w*qmap.w)
        # This grid adapter intentionally supports only axis-aligned 2-D maps.
        yaw = math.atan2(2*(qmap.w*qmap.z + qmap.x*qmap.y),
                         1 - 2*(qmap.y*qmap.y + qmap.z*qmap.z)) if norm > 1e-9 else float("nan")
        vendor_axis_aligned = (map_topic == "/projected_map" and norm == 0.0
                               and grid.header.frame_id.lstrip("/") == "map")
        if not vendor_axis_aligned and (
                not _finite(yaw) or abs(norm - 1.0) > 1e-3 or abs(yaw) > 1e-4):
            rospy.logerr_throttle(5.0, "P5 dynamic layer requires a valid axis-aligned OccupancyGrid origin")
            return
        result = layer.observe(
            stamp=message.header.stamp.to_sec(), received_at=rospy.Time.now().to_sec(),
            sensor_xy=sensor, endpoints_xy=points,
            width=grid.info.width, height=grid.info.height,
            resolution=grid.info.resolution,
            origin_xy=(origin.position.x, origin.position.y),
            base_data=grid.data)
        if not result["accepted"]:
            return
        output = OccupancyGrid()
        output.header = Header(stamp=message.header.stamp, frame_id=grid.header.frame_id)
        output.info = grid.info
        if vendor_axis_aligned:
            import copy
            output.info = copy.deepcopy(grid.info)
            output.info.origin.orientation.w = 1.0
        output.data = layer.merge(grid.data, now=rospy.Time.now().to_sec())
        publisher.publish(output)

    rospy.Subscriber(map_topic, OccupancyGrid, map_callback, queue_size=1)
    rospy.Subscriber(cloud_topic, PointCloud2, cloud_callback, queue_size=1)
    rospy.loginfo("P5 dynamic map layer ready: input=%s cloud=%s output=%s (no motion output)",
                  map_topic, cloud_topic, output_topic)
    rospy.spin()


if __name__ == "__main__":
    main()
