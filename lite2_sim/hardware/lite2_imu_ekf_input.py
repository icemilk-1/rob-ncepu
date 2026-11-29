#!/usr/bin/env python
"""Adapt Lite2 body gyro and scan odometry for the ROS Melodic EKF."""
import json
import math
from collections import deque
from threading import Lock

import numpy as np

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


def tilt_quaternion(report):
    """Body roll and pitch in degrees. Heading comes from scan matching."""
    angles = report.get("rpy_deg")
    if not isinstance(angles, (list, tuple)) or len(angles) != 3:
        return None
    if not all(isinstance(v, (int, float)) and finite(v) for v in angles[:2]):
        return None
    roll, pitch = angles[:2]
    if abs(roll) > 180 or abs(pitch) >= 90:
        return None
    r, p = math.radians(roll) / 2., math.radians(pitch) / 2.
    return (math.sin(r)*math.cos(p), math.cos(r)*math.sin(p),
            -math.sin(r)*math.sin(p), math.cos(r)*math.cos(p))


class GravityReferencedHeight(object):
    """Integrate the vertical component of scan translations in the gravity frame."""
    def __init__(self):
        self.samples = deque(maxlen=256)
        self.lock = Lock()
        self.previous = None
        self.height = 0.

    def observe(self, stamp, tilt):
        x, y, z, w = tilt
        # World up expressed in body axes (last row of the body rotation).
        up = np.array([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])
        with self.lock:
            self.samples.append((stamp, up))

    def update(self, stamp, position, orientation):
        with self.lock:
            if self.previous is None:
                self.previous = stamp, position
                self.height = position[2]
                return self.height
            previous_stamp, previous_position = self.previous
            if stamp <= previous_stamp:
                return None
            delta = np.subtract(position, previous_position)
            dz = delta[2]
            if self.samples and stamp - previous_stamp <= 1.:
                sample_stamp, up = min(self.samples, key=lambda item: abs(item[0] - stamp))
                if abs(sample_stamp - stamp) <= .15:
                    # Rotate gravity into scan-odom coordinates, then project
                    # the measured 3-D step onto it. A real climb retains dz.
                    q = np.asarray(orientation)
                    v = q[:3]
                    cross = 2 * np.cross(v, up)
                    up_odom = up + q[3] * cross + np.cross(v, cross)
                    dz = np.dot(delta, up_odom)
            self.previous = stamp, position
            self.height += float(dz)
            return self.height


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    rospy.init_node("lite2_imu_ekf_input")
    gyro_pub = rospy.Publisher("/airace/ekf/gyro", Imu, queue_size=5)
    odom_pub = rospy.Publisher("/airace/ekf/lidar_odom", Odometry, queue_size=5)
    last_gyro = [0., rospy.Time(0)]
    height = GravityReferencedHeight()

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
        tilt = tilt_quaternion(report)
        if tilt is None:
            imu.orientation_covariance[0] = -1.
        else:
            height.observe(ros_stamp.to_sec(), tilt)
            imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = tilt
            variance = math.radians(2.) ** 2
            imu.orientation_covariance = [variance, 0., 0., 0., variance, 0., 0., 0., 1e6]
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
        corrected_z = height.update(message.header.stamp.to_sec(), (p.x, p.y, p.z), orientation)
        if corrected_z is None:
            return
        p.z = corrected_z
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
