"""Private loopback SCAN process for the Windows MuJoCo benchmark."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET


def requests(output):
    last_sequence = -1
    received_pose = False
    deadline = time.monotonic()+45
    while time.monotonic() < deadline:
        paths = sorted(output.glob('live_flat_request_*.json'))
        if paths:
            path = paths[-1]
            request = json.loads(path.read_text())
            if request['sequence'] > last_sequence:
                last_sequence = request['sequence']
                if request.get('stop'):
                    if received_pose:
                        return
                    continue
                received_pose = True
                yield request
                deadline = time.monotonic()+30
        time.sleep(.005)

ROOT = Path('/mnt/f/airace')
RUNTIME = Path('/home/icemilk/airace_scan_runtime')
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11382', ROS_IP='127.0.0.1',
                  ROS_HOSTNAME='127.0.0.1', ROS_PACKAGE_PATH=str(RUNTIME/'src')+':/usr/share',
                  CMAKE_PREFIX_PATH=str(RUNTIME/'devel')+':/usr')
sys.path.insert(0, str(RUNTIME/'devel/lib/python3/dist-packages'))

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from scan_planner.msg import Bspline
from rosgraph_msgs.msg import Clock


def main():
    output = ROOT/'navigation_benchmark/results/p6_scan_feasibility'
    fixture = output/'open_flat_official_repeat'
    cloud = np.load(fixture/'open_flat_scan.npz')['xyz_world_m']
    params = json.loads((fixture/'ros/upstream_results.json').read_text())[0]['parameters']
    master_log = (output/'live_flat_master.log').open('w')
    node_log = (output/'live_flat_planner.log').open('w')
    master = subprocess.Popen(['rosmaster', '--core', '-p', '11382'], stdout=master_log, stderr=master_log)
    node = None
    try:
        time.sleep(1.5)
        # Set the parameter before node startup so all ROS timers use the
        # explicit MuJoCo step clock, including candidate receipt timestamps.
        import rosgraph
        master_api = rosgraph.Master('/scan_clock_setup')
        for attempt in range(100):
            try:
                master_api.setParam('/use_sim_time', True)
                break
            except OSError:
                time.sleep(.1)
        else:
            raise RuntimeError('private ROS master unavailable')
        rospy.init_node('scan_mujoco_benchmark', anonymous=True, disable_signals=True)
        clock_pub = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        xml = ROOT/'research/SCAN-Planner/src/planner/plan_manage/launch/advanced_param.xml'
        for entry in ET.parse(xml).getroot().find('node').findall('param'):
            value = entry.attrib['value']
            if '$(' in value:
                continue
            try:
                value = json.loads(value)
            except ValueError:
                pass
            rospy.set_param('/scan_planner_node/'+entry.attrib['name'], value)
        params['fsm/thresh_replan'] = .005
        rospy.set_param('/body_pose_topic', '/scan_input/body_pose')
        for name, value in params.items():
            rospy.set_param('/scan_planner_node/'+name, value)
        latest = []
        history = []
        def receive(msg):
            row = dict(timestamp_s=rospy.Time.now().to_sec(), order=msg.order,
                       traj_id=msg.traj_id, start_time_s=msg.start_time.to_sec(),
                       knots=list(msg.knots), pos_pts=[[p.x,p.y,p.z] for p in msg.pos_pts])
            latest[:] = [row]
            history.append(row)
        sub = rospy.Subscriber('/planning/bspline', Bspline, receive, queue_size=10)
        body_pub = rospy.Publisher('/scan_input/body_pose', Odometry, queue_size=1)
        sensor_pub = rospy.Publisher('/grid_map/sensor_pose', Odometry, queue_size=1)
        cloud_pub = rospy.Publisher('/grid_map/cloud', point_cloud2.PointCloud2, queue_size=1)
        path_pub = rospy.Publisher('/initial_path', RosPath, queue_size=1, latch=True)
        node = subprocess.Popen([str(RUNTIME/'devel/lib/scan_planner/scan_planner_node'),
                    '__name:=scan_planner_node', '/grid_map/body_pose:=/scan_input/body_pose'],
                    stdout=node_log, stderr=node_log)
        started = time.monotonic()
        sent = False
        for request in requests(output):
            pose = request['pose']
            clock_pub.publish(Clock(clock=rospy.Time.from_sec(request['clock_s'])))
            time.sleep(.01)
            header = Header(stamp=rospy.Time.now(), frame_id='map')
            body = Odometry(header=header, child_frame_id='base_link')
            body.pose.pose.position.x,body.pose.pose.position.y,body.pose.pose.position.z = pose[:3]
            body.pose.pose.orientation.z = float(np.sin(pose[5]/2))
            body.pose.pose.orientation.w = float(np.cos(pose[5]/2))
            body_pub.publish(body)
            sensor = Odometry(header=header)
            sensor.pose.pose.position.x = pose[0]+.243*np.cos(pose[5])
            sensor.pose.pose.position.y = pose[1]+.243*np.sin(pose[5])
            sensor.pose.pose.position.z = pose[2]+.058
            sensor.pose.pose.orientation.w = 1.
            sensor_pub.publish(sensor)
            cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, cloud))
            if not sent and time.monotonic()-started > 2.5:
                path = RosPath(header=header)
                for x,y in ((1.,1.),(1.5,1.)):
                    waypoint = PoseStamped(header=header)
                    waypoint.pose.position.x,waypoint.pose.position.y = x,y
                    waypoint.pose.orientation.w = 1.
                    path.poses.append(waypoint)
                path_pub.publish(path)
                sent = True
            time.sleep(.05)
            response = dict(sequence=request['sequence'], now_s=rospy.Time.now().to_sec(),
                                  trajectory=latest[0] if latest else None,
                                  trajectory_message_count=len(history),
                                  planner_alive=node.poll() is None)
            temporary = output/('live_flat_response_%d.tmp' % request['sequence'])
            temporary.write_text(json.dumps(response))
            temporary.replace(output/('live_flat_response_%d.json' % request['sequence']))
        (output/'live_flat_trajectory_messages.json').write_text(json.dumps(dict(parameters=params, trajectories=history),indent=2))
    finally:
        for process in (node, master):
            if process is not None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        node_log.close()
        master_log.close()


if __name__ == '__main__':
    main()
