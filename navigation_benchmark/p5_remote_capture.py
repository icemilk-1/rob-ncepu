#!/usr/bin/env python
"""Passive ROS1 audit/record helper. Never publishes control or calls services.

Run using the onboard ROS Python after sourcing the discovered workspaces.
"""
from __future__ import print_function
import argparse
import collections
import json
import os
import subprocess
import threading
import time

import rospy
import rosgraph
import roslib.message


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--seconds', type=float, default=70)
    parser.add_argument('--record', action='store_true')
    parser.add_argument('--lean', action='store_true', help='Avoid derived dense clouds and duplicated logs')
    parser.add_argument('--localization-only',action='store_true',
                        help='Capture only IMU, odometry, TF, localization status and command feedback topics')
    args = parser.parse_args()
    if not os.path.exists(args.out):
        os.makedirs(args.out)
    rospy.init_node('p5_passive_capture', anonymous=True, disable_signals=True)
    master = rosgraph.Master(rospy.get_name())
    state = master.getSystemState()
    topics = dict(master.getTopicTypes())
    publishers = dict(state[0])
    inventory = {'start_wall_s': time.time(), 'ros_now_s': rospy.Time.now().to_sec(),
                 'use_sim_time': rospy.get_param('/use_sim_time', False),
                 'system_state': state, 'topic_types': topics,
                 'nodes': sorted(set(n for entries in state for _, nodes in entries for n in nodes)),
                 'params': rospy.get_param('/')}
    with open(os.path.join(args.out, 'ros_inventory.json'), 'w') as f:
        json.dump(inventory, f, indent=2)
    allowed = {'sensor_msgs/PointCloud2', 'sensor_msgs/Image', 'sensor_msgs/CameraInfo',
               'sensor_msgs/Imu', 'nav_msgs/Odometry', 'nav_msgs/OccupancyGrid',
               'tf2_msgs/TFMessage', 'octomap_msgs/Octomap', 'geometry_msgs/TransformStamped',
               'hdl_graph_slam/ScanMatchingStatus', 'diagnostic_msgs/DiagnosticArray',
               'geometry_msgs/Twist', 'rosgraph_msgs/Log'}
    selected = sorted(t for t, typ in topics.items() if t in publishers and
                      (typ in allowed or t.startswith('/airace/')))
    if args.lean:
        keep={'/rslidar_points','/filtered_points','/odom','/tf','/tf_static','/projected_map',
              '/octomap_binary','/scan_matching_odometry/status','/scan_matching_odometry/transform',
              '/hdl_graph_slam/odom2pub','/airace/state','/airace/execution','/airace/cmd_vel','/cmd_vel'}
        selected=[t for t in selected if t in keep or topics[t] in
                  ('sensor_msgs/Image','sensor_msgs/CameraInfo','sensor_msgs/Imu')]
    if args.localization_only:
        keep={'/odom','/tf','/tf_static','/scan_matching_odometry/status',
              '/scan_matching_odometry/transform','/hdl_graph_slam/odom2pub',
              '/airace/state','/airace/execution','/airace/cmd_vel','/cmd_vel'}
        selected=[t for t in selected if t in keep or topics[t] in ('sensor_msgs/Imu',)]
    inventory['capture_profile']=('localization_only' if args.localization_only else
        ('lean_raw_sensors' if args.lean else 'broad_inventory'))
    stats = {}
    lock = threading.Lock()
    stream = open(os.path.join(args.out, 'samples.jsonl'), 'w')

    def received(raw, topic):
        wall = time.time()
        mono = time.monotonic() if hasattr(time, 'monotonic') else None
        typ = topics[topic]
        entry = {'topic': topic, 'receive_wall_s': wall, 'receive_monotonic_s': mono,
                 'receive_ros_s': rospy.Time.now().to_sec(), 'bytes': len(raw._buff)}
        cls = roslib.message.get_message_class(typ)
        try:
            if cls is not None:
                msg = cls().deserialize(raw._buff)
                if hasattr(msg, 'header'):
                    entry.update(stamp_s=msg.header.stamp.to_sec(), frame_id=msg.header.frame_id,
                                 seq=msg.header.seq)
                if typ == 'tf2_msgs/TFMessage':
                    entry['transforms'] = [dict(parent=t.header.frame_id, child=t.child_frame_id,
                        stamp_s=t.header.stamp.to_sec(), xyz=[t.transform.translation.x,
                        t.transform.translation.y,t.transform.translation.z], quat=[t.transform.rotation.x,
                        t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]) for t in msg.transforms]
                elif typ == 'nav_msgs/Odometry':
                    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
                    entry.update(child=msg.child_frame_id, xyz=[p.x,p.y,p.z], quat=[q.x,q.y,q.z,q.w],
                                 velocity=[v.linear.x,v.linear.y,v.angular.z])
                elif typ == 'sensor_msgs/Imu':
                    q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
                    orientation_covariance = list(msg.orientation_covariance)
                    angular_covariance = list(msg.angular_velocity_covariance)
                    entry.update(orientation_xyzw=[q.x,q.y,q.z,q.w],
                        orientation_valid=(orientation_covariance[0]>=0.0 and
                            sum(v*v for v in (q.x,q.y,q.z,q.w))>1e-12),
                        angular_velocity_rad_s=[w.x,w.y,w.z],
                        angular_velocity_valid=angular_covariance[0]!=-1.0,
                        linear_acceleration_m_s2=[a.x,a.y,a.z],
                        orientation_covariance=orientation_covariance,
                        angular_velocity_covariance=angular_covariance,
                        linear_acceleration_covariance=list(msg.linear_acceleration_covariance))
                elif typ == 'sensor_msgs/Image':
                    entry.update(width=msg.width,height=msg.height,encoding=msg.encoding,
                                 step=msg.step,is_bigendian=msg.is_bigendian)
                elif typ == 'sensor_msgs/PointCloud2':
                    entry.update(width=msg.width,height=msg.height,fields=[x.name for x in msg.fields])
                elif typ == 'nav_msgs/OccupancyGrid':
                    entry.update(width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution)
                elif typ == 'std_msgs/String':
                    try: entry['data'] = json.loads(msg.data)
                    except ValueError: entry['data'] = msg.data
                elif typ == 'geometry_msgs/Twist':
                    entry['command'] = [msg.linear.x,msg.linear.y,msg.angular.z]
                elif typ == 'sensor_msgs/CameraInfo':
                    entry.update(K=list(msg.K),D=list(msg.D),width=msg.width,height=msg.height,
                                 distortion_model=msg.distortion_model)
                elif typ == 'geometry_msgs/TransformStamped':
                    entry['child'] = msg.child_frame_id
                elif typ == 'hdl_graph_slam/ScanMatchingStatus':
                    entry['status_text'] = str(msg)
            else:
                entry['decode_error'] = 'message_class_unavailable'
        except Exception as exc:
            entry['decode_error'] = str(exc)
        with lock:
            stream.write(json.dumps(entry) + '\n')
            item = stats.setdefault(topic, {'count':0,'bytes':0,'first_receive_s':wall})
            item['count'] += 1
            item['bytes'] += len(raw._buff)
            item['last_receive_s'] = wall
            item['last_sample'] = entry

    subs = [rospy.Subscriber(t, rospy.AnyMsg, received, callback_args=t, queue_size=8,
                            buff_size=8*1024*1024) for t in selected]
    recorder = None
    log = None
    if args.record:
        log = open(os.path.join(args.out, 'rosbag_record.log'), 'w')
        recorder = subprocess.Popen(['rosbag','record','--lz4','--buffsize=128',
                        '--duration=%ss' % args.seconds, '-O',os.path.join(args.out,'passive.bag')]+selected,
                        stdout=log,stderr=subprocess.STDOUT)
    end = time.time()+args.seconds+ (2 if args.record else 0)
    while time.time()<end and not rospy.is_shutdown():
        time.sleep(0.1)
    if recorder is not None:
        try: recorder.wait(timeout=15)
        except TypeError: recorder.wait()
        except subprocess.TimeoutExpired:
            recorder.send_signal(2)
            recorder.wait(timeout=10)
        inventory['recorder_exit_code'] = recorder.returncode
        log.close()
    for sub in subs:
        sub.unregister()
    with lock:
        stream.close()
        for topic in selected:
            item = stats.setdefault(topic, {'count':0,'bytes':0})
            item.update(type=topics[topic],publishers=publishers[topic])
            span = item.get('last_receive_s',0)-item.get('first_receive_s',0)
            item['frequency_hz'] = (item['count']-1)/span if span>0 and item['count']>1 else None
        inventory.update(end_wall_s=time.time(),selected_topics=selected,statistics=stats)
        with open(os.path.join(args.out,'capture_inventory.json'),'w') as f:
            json.dump(inventory,f,indent=2)
    print(json.dumps({'out':args.out,'topics':len(selected),'counts':dict((t,s['count']) for t,s in stats.items())}))


if __name__ == '__main__':
    main()
