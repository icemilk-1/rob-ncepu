#!/usr/bin/env python
"""Adapt Lite2 body gyro and scan odometry for the ROS Melodic EKF."""
import json

try:
    from onboard_ros_ingress import finite, monotonic
except ImportError:
    from .onboard_ros_ingress import finite, monotonic


def gyro_sample(report, received):
    """Use the vendor packet's receive time on the Xavier monotonic clock."""
    stamp, angular = report.get("received"), report.get("angular")
    if (not isinstance(stamp, (int, float)) or not finite(stamp)
            or not 0 <= received - stamp <= .25
            or not isinstance(angular, (list, tuple)) or len(angular) != 3
            or not all(isinstance(value, (int, float)) and finite(value) for value in angular)):
        return None
    return stamp, angular


def pose_covariance(covariance):
    """Supply initial weights when the scan matcher publishes all zeros."""
    defaults = (.10, .10, .15, .08, .08, .08)
    if (len(covariance) == 36 and all(finite(value) for value in covariance)
            and all(covariance[axis * 7] > 0 for axis in range(6))):
        return covariance
    result = [0.] * 36
    for axis, sigma in enumerate(defaults):
        result[axis * 7] = sigma ** 2
    return result


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    rospy.init_node("lite2_imu_ekf_input")
    gyro_pub = rospy.Publisher("/airace/ekf/gyro", Imu, queue_size=5)
    odom_pub = rospy.Publisher("/airace/ekf/lidar_odom", Odometry, queue_size=5)
    last_gyro = [0., rospy.Time(0)]

    def on_state(message):
        ros_now = rospy.Time.now()
        received = monotonic()
        try:
            report = json.loads(message.data)
            sample = gyro_sample(report, received) if isinstance(report, dict) else None
        except (ValueError, TypeError, OverflowError):
            sample = None
        if sample is None:
            return
        stamp, angular = sample
        age = received - stamp
        if stamp <= last_gyro[0] or ros_now.to_sec() <= age:
            return
        ros_stamp = ros_now - rospy.Duration.from_sec(age)
        if ros_stamp <= last_gyro[1]:
            return
        imu = Imu()
        imu.header.stamp = ros_stamp
        imu.header.frame_id = "base_link"
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = angular
        imu.angular_velocity_covariance = [.03 ** 2, 0., 0., 0., .03 ** 2, 0., 0., 0., .03 ** 2]
        imu.orientation_covariance[0] = -1.
        imu.linear_acceleration_covariance[0] = -1.
        last_gyro[:] = [stamp, ros_stamp]
        gyro_pub.publish(imu)

    def on_odom(message):
        if (message.header.frame_id != "odom" or message.child_frame_id != "base_link"
                or message.header.stamp.is_zero()):
            return
        pose = message.pose.pose
        p, q = pose.position, pose.orientation
        orientation = (q.x, q.y, q.z, q.w)
        if not all(finite(value) for value in (p.x, p.y, p.z) + orientation):
            return
        if abs(sum(value * value for value in orientation) - 1.) > .01:
            return
        message.pose.covariance = pose_covariance(message.pose.covariance)
        odom_pub.publish(message)

    subscribers = [
        rospy.Subscriber("/airace/state", String, on_state, queue_size=1),
        rospy.Subscriber("/odom", Odometry, on_odom, queue_size=2),
    ]
    try:
        rospy.spin()
    finally:
        for subscriber in subscribers:
            subscriber.unregister()


if __name__ == "__main__":
    main()
