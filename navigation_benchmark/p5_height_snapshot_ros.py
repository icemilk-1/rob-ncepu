"""Passive original/derived map pair at identical source stamp and exact TF."""
from __future__ import print_function
import json
import threading
import time
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String


def main():
    rospy.init_node('height_map_readonly_pair',anonymous=True,disable_signals=True)
    buffer=tf2_ros.Buffer(cache_time=rospy.Duration(15.));listener=tf2_ros.TransformListener(buffer)
    messages={'original':{},'derived':{}};statuses=[];lock=threading.Lock()
    def received(m,kind):
        with lock:
            messages[kind][m.header.stamp.to_nsec()]=m
            for stamp in sorted(messages[kind])[:-8]:del messages[kind][stamp]
    def status(m):
        try:statuses.append(json.loads(m.data))
        except ValueError:pass
    subs=[rospy.Subscriber('/projected_map',OccupancyGrid,received,callback_args='original',queue_size=1),
          rospy.Subscriber('/airace/navigation_map',OccupancyGrid,received,callback_args='derived',queue_size=1),
          rospy.Subscriber('/airace/navigation_map_status',String,status,queue_size=1)]
    deadline=time.time()+12.;pair=None;transform=None
    while time.time()<deadline:
        rospy.sleep(.2)
        with lock:
            common=sorted(set(messages['original'])&set(messages['derived']),reverse=True)
            for stamp in common:
                if stamp<=0:continue
                candidate=messages['original'][stamp]
                if buffer.can_transform(candidate.header.frame_id,'base_link',candidate.header.stamp,rospy.Duration(0)):
                    pair=(candidate,messages['derived'][stamp]);break
        if pair is not None:
            transform=buffer.lookup_transform(pair[0].header.frame_id,'base_link',pair[0].header.stamp,rospy.Duration(0));break
    def encode(m):
        p,q=m.info.origin.position,m.info.origin.orientation
        return dict(width=m.info.width,height=m.info.height,resolution=m.info.resolution,
            origin_xyz=[p.x,p.y,p.z],origin_quat=[q.x,q.y,q.z,q.w],stamp_s=m.header.stamp.to_sec(),
            frame_id=m.header.frame_id,data=list(m.data))
    result=dict(status_samples=statuses,robot_receive_s=time.time(),paired=pair is not None)
    if pair:
        result['original']=encode(pair[0]);result['derived']=encode(pair[1])
        p,q=transform.transform.translation,transform.transform.rotation
        result['map_to_base']=dict(stamp_s=transform.header.stamp.to_sec(),xyz=[p.x,p.y,p.z],quat=[q.x,q.y,q.z,q.w])
    for sub in subs:sub.unregister()
    print(json.dumps(result))


if __name__=='__main__':main()
