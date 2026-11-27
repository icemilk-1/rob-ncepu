"""Passive onboard snapshot: real occupancy + timestamped TF + one raw scan."""
from __future__ import print_function
import json
import time
import rospy
import tf2_ros
import rosgraph
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2


def transform_record(t):
    p,q=t.transform.translation,t.transform.rotation
    return dict(parent=t.header.frame_id,child=t.child_frame_id,stamp_s=t.header.stamp.to_sec(),
                xyz=[p.x,p.y,p.z],quat=[q.x,q.y,q.z,q.w])


def main():
    rospy.init_node('p5_exp02_readonly_snapshot',anonymous=True,disable_signals=True)
    buffer=tf2_ros.Buffer(cache_time=rospy.Duration(20.));listener=tf2_ros.TransformListener(buffer)
    start=time.time();rospy.sleep(3.)
    result=dict(start_robot_wall_s=start,system_state=rosgraph.Master(rospy.get_name()).getSystemState())
    try:
        msg=rospy.wait_for_message('/projected_map',OccupancyGrid,timeout=6.)
        p,q=msg.info.origin.position,msg.info.origin.orientation
        result['map']=dict(width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution,
            origin_xyz=[p.x,p.y,p.z],origin_quat=[q.x,q.y,q.z,q.w],data=list(msg.data),
            frame_id=msg.header.frame_id,stamp_s=msg.header.stamp.to_sec(),receive_robot_wall_s=time.time())
        try:result['map_to_base_at_map_stamp']=transform_record(buffer.lookup_transform(
            msg.header.frame_id,'base_link',msg.header.stamp,rospy.Duration(3.)))
        except Exception as exc:result['map_tf_error']=str(exc)
    except Exception as exc:result['map_error']=str(exc)
    try:
        cloud=rospy.wait_for_message('/rslidar_points',PointCloud2,timeout=4.)
        result['cloud']=dict(stamp_s=cloud.header.stamp.to_sec(),frame_id=cloud.header.frame_id,
            width=cloud.width,height=cloud.height,xyz=[list(p) for p in point_cloud2.read_points(
                cloud,field_names=('x','y','z'),skip_nans=True)],receive_robot_wall_s=time.time())
        for frame in ['base_link',result.get('map',{}).get('frame_id','map')]:
            try:result[frame+'_to_cloud']=transform_record(buffer.lookup_transform(
                frame,cloud.header.frame_id,cloud.header.stamp,rospy.Duration(3.)))
            except Exception as exc:result[frame+'_cloud_tf_error']=str(exc)
    except Exception as exc:result['cloud_error']=str(exc)
    result['tf_frames']=buffer.all_frames_as_yaml();result['end_robot_wall_s']=time.time()
    print(json.dumps(result,allow_nan=False))


if __name__=='__main__':main()
