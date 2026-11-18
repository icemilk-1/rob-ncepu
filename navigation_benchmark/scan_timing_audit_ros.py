"""Passive ROS1 timing evidence with no publishers or control services."""
from __future__ import print_function
import argparse
import hashlib
import json
import os
import socket
import threading
import time
import numpy as np

import rospy
import rosgraph
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=20)
    args = parser.parse_args()
    socket.setdefaulttimeout(3.)
    rospy.init_node('scan_passive_timing_audit', anonymous=True, disable_signals=True)
    lock = threading.Lock()
    rows = []
    def append(row, started):
        row.update(receive_wall_s=started[0], receive_monotonic_s=started[1],
                   receive_ros_s=started[2], callback_finished_wall_s=time.time(),
                   callback_finished_monotonic_s=time.monotonic())
        with lock:
            rows.append(row)
    def callback(message, topic):
        started = (time.time(), time.monotonic(), rospy.Time.now().to_sec())
        if isinstance(message, TFMessage):
            for transform in message.transforms:
                append(dict(topic=topic, stamp_s=transform.header.stamp.to_sec(),
                            parent=transform.header.frame_id, child=transform.child_frame_id), started)
            return
        row = dict(topic=topic, stamp_s=message.header.stamp.to_sec(), frame=message.header.frame_id)
        if isinstance(message, OccupancyGrid):
            raw = np.asarray(message.data,dtype=np.int8).tobytes()
            row.update(content_sha256=hashlib.sha256(raw).hexdigest(),
                       map_load_time_s=message.info.map_load_time.to_sec(),
                       width=message.info.width,height=message.info.height)
        elif isinstance(message, PointCloud2):
            row.update(points=message.width*message.height, bytes=len(message.data))
        elif isinstance(message, Odometry):
            row['child'] = message.child_frame_id
        append(row, started)
    master = rosgraph.Master(rospy.get_name())
    inventory = dict(use_sim_time=rospy.get_param('/use_sim_time',False),
                     topic_types=master.getTopicTypes(), system_state=master.getSystemState(),
                     remote_wall_s=time.time(), remote_ros_s=rospy.Time.now().to_sec())
    subscriptions=[]
    for topic, kind in (('/rslidar_points',PointCloud2),('/odom',Odometry),
                        ('/tf',TFMessage),('/tf_static',TFMessage),('/projected_map',OccupancyGrid)):
        subscriptions.append(rospy.Subscriber(topic,kind,callback,callback_args=topic,
                              queue_size=1,buff_size=8*1024*1024))
    deadline=time.monotonic()+args.seconds
    system_samples=[]
    next_sample=0
    while time.monotonic()<deadline:
        if time.monotonic()>=next_sample:
            sample=dict(monotonic_s=time.monotonic(),wall_s=time.time(),load_average=os.getloadavg())
            for name,path in (('cpu_stat','/proc/stat'),('memory','/proc/meminfo'),
                              ('gpu_load','/sys/devices/gpu.0/load')):
                try:
                    with open(path) as handle:
                        sample[name]=handle.read()
                except IOError:
                    sample[name]=None
            system_samples.append(sample)
            next_sample=time.monotonic()+1
        time.sleep(.1)
    for subscription in subscriptions:
        subscription.unregister()
    with lock:
        result=dict(inventory=inventory,rows=list(rows),
                    system_samples=system_samples,
                    receive_time_scope='callback entry after rospy transport/deserialization',
                    subscriber_queue_size=1, sensor_acquisition_time_measured=False,
                    motion_output_enabled=False)
    with open(args.output,'w') as handle:
        json.dump(result,handle,indent=2)
    print(json.dumps(dict(rows=len(rows),output=args.output)))


if __name__=='__main__':
    main()
