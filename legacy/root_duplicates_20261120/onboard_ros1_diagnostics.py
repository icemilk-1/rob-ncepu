#!/usr/bin/env python
"""Capture ROS1 LiDAR/odom/TF timing evidence without issuing motion commands."""
from __future__ import print_function

import argparse
import json
import os
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--cloud-topic', default='/rslidar_points')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--output', default='/tmp/airace_tf_diagnostics.json')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--base-frame', default='base_link')
    args = parser.parse_args()
    if args.seconds <= 0:
        raise ValueError('seconds must be positive')

    import rospy
    import tf
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2

    rospy.init_node('airace_onboard_tf_diagnostics', anonymous=True)
    listener = tf.TransformListener()
    lock = __import__('threading').RLock()
    odom_stamps, cloud_rows = [], []

    def odom_cb(message):
        stamp = message.header.stamp.to_sec()
        if stamp > 0:
            with lock:
                odom_stamps.append(stamp)
                del odom_stamps[:-2000]

    def cloud_cb(message):
        stamp = message.header.stamp.to_sec()
        now = rospy.Time.now().to_sec()
        row = dict(stamp_s=stamp, frame=message.header.frame_id,
                   ros_age_s=(now-stamp if stamp > 0 else None),
                   nearest_odom_delta_s=None, tf_lookup_wall_ms=None,
                   map_tf='missing', odom_tf='missing', lidar_tf='missing')
        if stamp > 0:
            with lock:
                if odom_stamps:
                    row['nearest_odom_delta_s'] = min(abs(stamp-value) for value in odom_stamps)
            requested = rospy.Time.from_sec(stamp)
            lookup_started = time.time()
            for key, parent, child in (('map_tf', args.map_frame, args.base_frame),
                                       ('odom_tf', 'odom', args.base_frame),
                                       ('lidar_tf', 'odom', message.header.frame_id)):
                try:
                    listener.lookupTransform(parent, child, requested)
                    row[key] = 'exact_stamp_ok'
                except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as error:
                    row[key] = str(error)
            row['tf_lookup_wall_ms'] = (time.time() - lookup_started) * 1000.
        with lock:
            cloud_rows.append(row)
            del cloud_rows[:-5000]

    subscribers = [rospy.Subscriber(args.odom_topic, Odometry, odom_cb, queue_size=200),
                   rospy.Subscriber(args.cloud_topic, PointCloud2, cloud_cb, queue_size=10)]
    deadline = time.time() + args.seconds
    while not rospy.is_shutdown() and time.time() < deadline:
        rospy.sleep(.1)
    for subscriber in subscribers:
        subscriber.unregister()
    with lock:
        rows = list(cloud_rows)
    deltas = sorted(row['nearest_odom_delta_s'] for row in rows
                    if row['nearest_odom_delta_s'] is not None)
    tf_failures = [row for row in rows if any(row[key] != 'exact_stamp_ok'
                   for key in ('map_tf', 'odom_tf', 'lidar_tf'))]
    report = dict(sample_count=len(rows), odom_matched_count=len(deltas),
                  nearest_odom_delta_p50_s=(deltas[len(deltas)//2] if deltas else None),
                  nearest_odom_delta_max_s=(max(deltas) if deltas else None),
                  exact_tf_failure_count=len(tf_failures), samples=rows)
    temporary = args.output + '.tmp'
    with open(temporary, 'w') as target:
        json.dump(report, target, indent=2, sort_keys=True)
    os.rename(temporary, args.output)
    print(json.dumps({key: value for key, value in report.items() if key != 'samples'}, sort_keys=True))


if __name__ == '__main__':
    main()
