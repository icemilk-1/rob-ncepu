#!/usr/bin/env python
"""Timestamped ROS1 sensor ingress for SCAN shadow planning."""
from __future__ import print_function

import json
import threading
import time
from collections import deque

import numpy as np
import rospy
import tf
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import String, Header


class SensorShadow(object):
    def __init__(self):
        self.frame = rospy.get_param('~frame', 'odom')
        self.lock = threading.Lock()
        self.pending = deque(maxlen=20)
        self.input_count = 0
        self.transformed_count = 0
        self.tf_rejection_count = 0
        self.path_count = 0
        self.processed_stamp = None
        self.transforms = tf.TransformListener()
        self.cloud_pub = rospy.Publisher('/scan_shadow/input/cloud_world', PointCloud2, queue_size=1)
        self.body_pub = rospy.Publisher('/scan_shadow/input/body_pose', Odometry, queue_size=1)
        self.sensor_pub = rospy.Publisher('/scan_shadow/input/sensor_pose', Odometry, queue_size=1)
        self.status_pub = rospy.Publisher('/scan_shadow/sensor_status', String, queue_size=1, latch=True)
        self.cloud_sub = rospy.Subscriber('/rslidar_points', PointCloud2, self.cloud, queue_size=1,
                                          buff_size=8*1024*1024)
        self.path_sub = rospy.Subscriber('/move_base/TebLocalPlannerROS/global_plan', Path,
                                         self.path, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.5), self.tick)

    def cloud(self, message):
        with self.lock:
            self.pending.append(message)
            self.input_count += 1

    def path(self, message):
        self.path_count += 1

    def status(self, reason, **fields):
        fields.update(reason=reason, target_frame=self.frame, path_messages=self.path_count,
                      input_count=self.input_count, transformed_count=self.transformed_count,
                      tf_rejection_count=self.tf_rejection_count,
                      support_valid=False, geometry_calibrated=False, motion_output_enabled=False)
        self.status_pub.publish(String(data=json.dumps(fields)))

    def tick(self, event):
        started = time.time()
        with self.lock:
            pending = list(self.pending)
        if not pending:
            self.status('missing_lidar')
            return
        message = None
        for candidate in reversed(pending):
            age = (rospy.Time.now()-candidate.header.stamp).to_sec()
            if 0 <= age <= .36 and self.transforms.canTransform(
                    self.frame, candidate.header.frame_id, candidate.header.stamp) and self.transforms.canTransform(
                    self.frame, 'base_link', candidate.header.stamp):
                message = candidate
                break
        if message is None:
            self.tf_rejection_count += 1
            self.status('no_timestamp_matched_cloud_within_age_limit', buffered_clouds=len(pending))
            return
        age = (rospy.Time.now()-message.header.stamp).to_sec()
        if age < 0 or age > .36:
            self.status('stale_or_future_lidar', age_s=age)
            return
        if self.processed_stamp == message.header.stamp:
            return
        try:
            stamp = message.header.stamp
            self.transforms.waitForTransform(self.frame, message.header.frame_id, stamp,
                                              rospy.Duration(.05))
            sensor_position, sensor_quaternion = self.transforms.lookupTransform(
                self.frame, message.header.frame_id, stamp)
            body_position, body_quaternion = self.transforms.lookupTransform(
                self.frame, 'base_link', stamp)
            fields = dict((field.name, field) for field in message.fields)
            coordinates = []
            for name in ('x','y','z'):
                field = fields[name]
                formats = {7:'f4', 8:'f8'}
                if field.datatype not in formats:
                    raise ValueError('unsupported XYZ field datatype')
                dtype = ('>' if message.is_bigendian else '<')+formats[field.datatype]
                coordinate = np.ndarray((message.height,message.width), dtype=dtype,
                    buffer=message.data, offset=field.offset,
                    strides=(message.row_step,message.point_step))
                coordinates.append(coordinate.reshape(-1))
            points = np.column_stack(coordinates).astype(np.float64)
            points = points[np.isfinite(points).all(axis=1)]
            if not len(points):
                self.status('empty_cloud')
                return
            rotation = tf.transformations.quaternion_matrix(sensor_quaternion)[:3,:3]
            world = np.dot(points, rotation.T)+np.asarray(sensor_position)
            age_after = (rospy.Time.now()-stamp).to_sec()
            if age_after > .36:
                self.status('processing_deadline_exceeded', age_s=age_after, points=len(points))
                return
            header = Header(stamp=stamp, frame_id=self.frame)
            for publisher, position, quaternion, child in (
                    (self.body_pub, body_position, body_quaternion, 'base_link'),
                    (self.sensor_pub, sensor_position, sensor_quaternion, message.header.frame_id)):
                odometry = Odometry(header=header, child_frame_id=child)
                p, q = odometry.pose.pose.position, odometry.pose.pose.orientation
                p.x,p.y,p.z = position
                q.x,q.y,q.z,q.w = quaternion
                publisher.publish(odometry)
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, world))
            self.processed_stamp = stamp
            self.transformed_count += 1
            self.status('sensor_input_transformed', points=len(points), age_s=age_after,
                        transform_and_decode_ms=(time.time()-started)*1000,
                        path_reason='support_elevations_unverified')
        except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as error:
            self.status('tf_unavailable_at_cloud_stamp', detail=str(error), age_s=age)
        except (ValueError, TypeError, KeyError) as error:
            self.status('invalid_pointcloud', detail=str(error))


if __name__ == '__main__':
    rospy.init_node('scan_sensor_shadow')
    node = SensorShadow()
    rospy.spin()
