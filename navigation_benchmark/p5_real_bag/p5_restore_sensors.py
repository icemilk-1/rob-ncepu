"""Onboard ROS1 sensor-only recovery. Does not start bridges or motion nodes."""
from __future__ import print_function
import fcntl
import json
import os
import subprocess
import rosgraph


def main():
    jobs=[('/rslidar_points','/home/ysc/jueying_mapping_localization_ws/devel/setup.bash',
           ['roslaunch','rslidar_pointcloud','rs_lidar_16.launch']),
          ('/camera/depth/image_rect_raw','/home/ysc/realsense-driver-jetson/devel/setup.bash',
           ['roslaunch','realsense2_camera','rs_camera_424_240.launch']),
          ('/odom','/home/ysc/jueying_mapping_localization_ws/devel/setup.bash',
           ['roslaunch','/home/ysc/airace_deployment_20261114/hardware/navigation_mapping.launch'])]
    # Share the existing UI sensor startup lock to avoid simultaneous recovery.
    result=[]
    with open('/tmp/airace_runtime.lock','a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX)
        for topic,setup,argv in jobs:
            pubs=dict(rosgraph.Master('/p5_sensor_restore').getSystemState()[0])
            if pubs.get(topic):
                result.append(dict(topic=topic,result='reused_registered_publisher'));continue
            # Refuse duplicates if a launch is already alive but registering.
            processes=subprocess.check_output(['ps','-eo','args']).decode('utf-8','replace')
            if any('roslaunch' in line and argv[-1] in line for line in processes.splitlines()):
                result.append(dict(topic=topic,result='launch_already_present_wait_for_registration'));continue
            log_path='/tmp/p5_sensor_'+topic.replace('/','_')+'.log'
            # argv consists exclusively of the fixed, inspected commands above.
            command='. '+setup+' && exec '+' '.join(argv)
            with open(log_path,'ab') as log:
                process=subprocess.Popen(['bash','-c',command],stdin=open(os.devnull,'rb'),
                    stdout=log,stderr=log,close_fds=True,preexec_fn=os.setsid)
            if topic=='/odom':
                with open('/tmp/airace_mapping.pid','w') as pidfile:pidfile.write(str(process.pid))
            result.append(dict(topic=topic,result='started_sensor_only',pid=process.pid,log=log_path))
    print(json.dumps(result))


if __name__=='__main__':main()
