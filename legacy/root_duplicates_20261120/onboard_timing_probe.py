#!/usr/bin/env python
"""Passive Melodic/Python2 timing audit. Never publishes or rewrites stamps."""
from __future__ import print_function

import argparse
import ctypes
import json
import os
import threading
import time
from collections import deque

import rospy
import rosgraph
import tf
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


class Timespec(ctypes.Structure):
    _fields_ = [('seconds', ctypes.c_long), ('nanoseconds', ctypes.c_long)]


def monotonic():
    value = Timespec()
    if ctypes.CDLL('librt.so.1', use_errno=True).clock_gettime(1, ctypes.byref(value)):
        raise RuntimeError('CLOCK_MONOTONIC unavailable')
    return value.seconds + value.nanoseconds * 1e-9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=25.)
    args = parser.parse_args()
    rospy.init_node('p6_passive_timing', anonymous=True, disable_signals=True)
    listener = tf.TransformListener()
    lock = threading.Lock()
    pending = deque(maxlen=40)
    rows = []
    attempts = []
    sampled = set()

    def receive(message, topic):
        received = monotonic()
        now = rospy.Time.now().to_sec()
        transforms = message.transforms if isinstance(message, TFMessage) else [message]
        with lock:
            for item in transforms:
                row = dict(topic=topic, stamp_s=item.header.stamp.to_sec(), receive_ros_s=now,
                           receive_monotonic_s=received, frame=item.header.frame_id,
                           publisher=getattr(message, '_connection_header', {}).get('callerid'))
                if hasattr(item, 'child_frame_id'):
                    row['child'] = item.child_frame_id
                rows.append(row)
            if topic == '/rslidar_points':
                pending.append((message.header.stamp, message.header.frame_id, received))

    subscriptions = []
    for topic, kind in (('/rslidar_points', PointCloud2), ('/filtered_points', PointCloud2),
                        ('/odom', Odometry), ('/tf', TFMessage), ('/tf_static', TFMessage),
                        ('/hdl_graph_slam/odom2pub', TransformStamped)):
        subscriptions.append(rospy.Subscriber(topic, kind, receive, callback_args=topic,
                             queue_size=1, buff_size=8 * 1024 * 1024, tcp_nodelay=True))
    master = rosgraph.Master(rospy.get_name())
    inventory = dict(wall_s=time.time(), ros_s=rospy.Time.now().to_sec(),
                     monotonic_s=monotonic(), use_sim_time=rospy.get_param('/use_sim_time', False),
                     topic_types=master.getTopicTypes(), system_state=master.getSystemState())
    deadline = monotonic() + args.seconds
    while monotonic() < deadline and not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        with lock:
            clouds = list(pending)
        for stamp, frame, received in clouds:
            key = stamp.to_nsec()
            if key in sampled:
                continue
            age = now - stamp.to_sec()
            if age < 0 or age > .36:
                sampled.add(key)
                continue
            result = dict(stamp_s=stamp.to_sec(), age_s=age, cloud_frame=frame,
                          receive_to_attempt_s=monotonic() - received)
            valid = True
            for target, source in (('odom', frame), ('odom', 'base_link'), ('map', 'base_link')):
                name = target + '_from_' + source
                try:
                    position, quaternion = listener.lookupTransform(target, source, stamp)
                    result[name] = dict(valid=True, position=list(position), quaternion=list(quaternion))
                except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as error:
                    valid = False
                    result[name] = dict(valid=False, error=str(error))
            # Latest TF is measured diagnostically. It is never substituted for a stamped lookup.
            try:
                latest = listener.getLatestCommonTime('odom', 'base_link').to_sec()
                result['latest_odom_tf_age_s'] = now - latest
                result['latest_odom_tf_stamp_s'] = latest
            except tf.Exception as error:
                result['latest_tf_error'] = str(error)
            result['valid'] = valid
            attempts.append(result)
            if valid or age > .30:
                sampled.add(key)
        time.sleep(.025)
    for subscription in subscriptions:
        subscription.unregister()
    with lock:
        result = dict(inventory=inventory, rows=rows, attempts=attempts,
                      load_average=os.getloadavg(), motion_output_enabled=False)
    with open(args.output, 'w') as target:
        json.dump(result, target)
    print(json.dumps(dict(output=args.output, rows=len(rows), attempts=len(attempts),
                          matched=sum(item['valid'] for item in attempts))))


if __name__ == '__main__':
    main()
