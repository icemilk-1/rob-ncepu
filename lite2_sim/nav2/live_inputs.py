"""Mirror Xavier ROS1 sensor inputs into a network-isolated Nav2 container."""

from __future__ import print_function

import hashlib
import os
import sys
import threading
import time


TOPICS = {
    "map": ("/projected_map", "nav_msgs/msg/OccupancyGrid"),
    "odom": ("/odom", "nav_msgs/msg/Odometry"),
    "rslidar_points": ("/rslidar_points_self_filtered", "sensor_msgs/msg/PointCloud2"),
    "tf": ("/tf", "tf2_msgs/msg/TFMessage"),
    "tf_static": ("/tf_static", "tf2_msgs/msg/TFMessage"),
}


def ros1(directory):
    import rospy

    rospy.init_node("airace_nav2_input_mirror", anonymous=True)

    def snapshot(message, name):
        # Static TF is latched per publisher; dynamic TF also has two producers.
        if name in ("tf", "tf_static"):
            sender = message._connection_header.get("callerid", "").encode("utf-8")
            name += "." + hashlib.sha256(sender).hexdigest()[:16]
        dest = os.path.join(directory, name + ".ros1")
        temp = dest + ".tmp." + str(threading.current_thread().ident)
        with open(temp, "wb") as output:
            output.write(message._buff)
        os.rename(temp, dest)

    subscribers = [rospy.Subscriber(topic, rospy.AnyMsg, snapshot, callback_args=name,
                                   queue_size=1, buff_size=2 ** 22, tcp_nodelay=True)
                   for name, (topic, _) in TOPICS.items()]
    try:
        rospy.spin()
    finally:
        for subscriber in subscribers:
            subscriber.unregister()


def ros2(directory):
    from pathlib import Path

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from rosbags.typesys import Stores, get_typestore

    rclpy.init()
    node = Node("live_inputs", namespace="airace_nav2")
    directory = Path(directory)
    types = get_typestore(Stores.ROS2_HUMBLE)
    latched = QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {}
    for name, (_, typename) in TOPICS.items():
        schema = get_message(typename)
        qos = latched if name in ("map", "tf_static") else (
            qos_profile_sensor_data if name == "rslidar_points" else QoSProfile(depth=20))
        publishers[name] = (node.create_publisher(schema, name, qos), schema, typename)
    received = {}
    state = {"last_tf_stamp": None, "last_log": 0.0}

    def poll():
        for path in directory.glob("*.ros1"):
            key = path.name.split(".", 1)[0]
            if key not in publishers:
                continue
            publisher, schema, typename = publishers[key]
            try:
                with path.open("rb") as handle:
                    stat = os.fstat(handle.fileno())
                    version = (stat.st_ino, stat.st_mtime_ns)
                    if received.get(path) == version:
                        continue
                    raw = handle.read()
                received[path] = version
                message = deserialize_message(bytes(types.ros1_to_cdr(raw, typename)), schema)
            except (OSError, ValueError, RuntimeError, AssertionError) as error:
                node.get_logger().error("Cannot convert %s: %s" % (key, error),
                                        throttle_duration_sec=2.)
                continue
            if key == "tf":
                stamps = [t.header.stamp for t in message.transforms
                          if t.header.stamp.sec or t.header.stamp.nanosec]
                if stamps:
                    state["last_tf_stamp"] = max(stamps,
                                                 key=lambda s: (s.sec, s.nanosec))
            elif key in ("odom", "rslidar_points", "map"):
                # Align observation stamps to the newest mirrored TF stamp. The
                # container's TF buffer then has the transform at the exact
                # cloud stamp; otherwise the costmap MessageFilter drops every
                # cloud as "earlier than all data in the transform cache".
                if state["last_tf_stamp"] is not None:
                    message.header.stamp = state["last_tf_stamp"]
            if key == "map":
                if len(message.data) != message.info.width * message.info.height:
                    continue
                orientation = message.info.origin.orientation
                if (orientation.x, orientation.y, orientation.z, orientation.w) == (0., 0., 0., 0.):
                    orientation.w = 1.
            publisher.publish(message)
            now = time.monotonic()
            if now - state["last_log"] > 5.0 and key in ("tf", "rslidar_points"):
                state["last_log"] = now
                node.get_logger().info(
                    "mirror %s stamp=%s last_tf=%s" % (
                        key, message.header.stamp if key != "tf" else
                        (state["last_tf_stamp"] and
                         (state["last_tf_stamp"].sec, state["last_tf_stamp"].nanosec)),
                        state["last_tf_stamp"] and
                        (state["last_tf_stamp"].sec, state["last_tf_stamp"].nanosec)))

    node.create_timer(.025, poll)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if len(sys.argv) != 3 or sys.argv[1] not in ("ros1", "ros2"):
        raise SystemExit("usage: live_inputs.py {ros1|ros2} SNAPSHOT_DIRECTORY")
    (ros1 if sys.argv[1] == "ros1" else ros2)(sys.argv[2])
