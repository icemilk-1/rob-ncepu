"""Passive 2D/3D occupancy provenance probe. Never publishes or calls services."""
from __future__ import print_function
import json
import math
import threading
import time
import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray


def xyz(message):
    fields=dict((f.name,f) for f in message.fields)
    formats={7:'f4',8:'f8'};endian='>' if message.is_bigendian else '<'
    arrays=[np.ndarray((message.height,message.width),dtype=endian+formats[fields[n].datatype],
        buffer=message.data,offset=fields[n].offset,strides=(message.row_step,message.point_step)).reshape(-1) for n in ('x','y','z')]
    values=np.column_stack(arrays);return values[np.isfinite(values).all(axis=1)]


def transform(t):
    p,q=t.transform.translation,t.transform.rotation
    x,y,z,w=q.x,q.y,q.z,q.w
    r=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    return r,np.array([p.x,p.y,p.z])


def main():
    rospy.init_node('p5_exp02_occupancy_provenance',anonymous=True,disable_signals=True)
    buffer=tf2_ros.Buffer(cache_time=rospy.Duration(20.));listener=tf2_ros.TransformListener(buffer)
    samples={'raw':{},'filtered':{}};lock=threading.Lock()
    def receive(msg,kind):
        with lock:
            samples[kind][msg.header.stamp.to_nsec()]=msg
            for key in sorted(samples[kind])[:-30]:del samples[kind][key]
    subs=[rospy.Subscriber('/rslidar_points',PointCloud2,receive,callback_args='raw',queue_size=2),
          rospy.Subscriber('/filtered_points',PointCloud2,receive,callback_args='filtered',queue_size=2)]
    rospy.sleep(4.)
    result={'robot_wall_s':time.time()}
    grid=rospy.wait_for_message('/projected_map',OccupancyGrid,timeout=5.)
    t=buffer.lookup_transform(grid.header.frame_id,'base_link',grid.header.stamp,rospy.Duration(3.))
    r,position=transform(t)
    q=grid.info.origin.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c,s=math.cos(yaw),math.sin(yaw)
    ox,oy=grid.info.origin.position.x,grid.info.origin.position.y;resolution=grid.info.resolution
    def center(x,y):
        a,b=(x+.5)*resolution,(y+.5)*resolution
        return [ox+c*a-s*b,oy+s*a+c*b]
    dx,dy=position[0]-ox,position[1]-oy
    gx,gy=int(math.floor((c*dx+s*dy)/resolution)),int(math.floor((-s*dx+c*dy)/resolution))
    pad=int(math.ceil(.65/resolution));cells=[]
    for y in range(max(0,gy-pad),min(grid.info.height,gy+pad+1)):
        for x in range(max(0,gx-pad),min(grid.info.width,gx+pad+1)):
            if grid.data[y*grid.info.width+x]>=50:
                p=center(x,y)
                if math.hypot(p[0]-position[0],p[1]-position[1])<=.65:cells.append(dict(cell=[x,y],center=p,value=grid.data[y*grid.info.width+x]))
    result['map']=dict(stamp_s=grid.header.stamp.to_sec(),frame=grid.header.frame_id,
        origin_quat=[q.x,q.y,q.z,q.w],pose_xyz=position.tolist(),resolution=resolution,
        occupied_cells_near_start=cells,origin=[ox,oy,yaw],receive_robot_wall_s=time.time())
    markers=rospy.wait_for_message('/occupied_cells_vis_array',MarkerArray,timeout=6.)
    leaves=[];marker_meta=[]
    for marker in markers.markers:
        size=marker.scale.x
        marker_meta.append(dict(id=marker.id,stamp_s=marker.header.stamp.to_sec(),frame=marker.header.frame_id,
                                 size=size,count=len(marker.points),action=marker.action))
        for p in marker.points:
            if abs(p.x-position[0])<=.8+size/2 and abs(p.y-position[1])<=.8+size/2:
                leaves.append(dict(center=[p.x,p.y,p.z],size=size,marker_id=marker.id,
                    frame=marker.header.frame_id,stamp_s=marker.header.stamp.to_sec(),
                    marker_pose=dict(x=marker.pose.position.x,y=marker.pose.position.y,z=marker.pose.position.z,
                        q=[marker.pose.orientation.x,marker.pose.orientation.y,marker.pose.orientation.z,marker.pose.orientation.w])))
    result['octomap_occupied_leaves_near_start']=leaves;result['marker_metadata']=marker_meta
    result['octomap_parameters']=rospy.get_param('/octomap_server',{})
    with lock:
        common=sorted(set(samples['raw'])&set(samples['filtered']))
        if common:raw,filtered=samples['raw'][common[-1]],samples['filtered'][common[-1]]
        else:raw=filtered=None
    if raw is not None:
        result['paired_clouds']=dict(stamp_s=raw.header.stamp.to_sec(),raw_frame=raw.header.frame_id,
                                    filtered_frame=filtered.header.frame_id)
        t=buffer.lookup_transform('base_link',raw.header.frame_id,raw.header.stamp,rospy.Duration(2.))
        rotation,translation=transform(t);a=xyz(raw);b=xyz(filtered)
        correct=np.dot(a,rotation.T)+translation
        if filtered.header.frame_id!='base_link':
            ft=buffer.lookup_transform('base_link',filtered.header.frame_id,filtered.header.stamp,rospy.Duration(2.))
            fr,fp=transform(ft);b=np.dot(b,fr.T)+fp
        mask=np.linalg.norm(b[:,:2],axis=1)<1.;b=b[mask]
        variants={'correct_base_transform':correct,'missing_base_transform':a,'double_base_transform':np.dot(correct,rotation.T)+translation}
        residuals={}
        for name,values in variants.items():
            values=values[np.linalg.norm(values[:,:2],axis=1)<1.3]
            if len(values) and len(b):
                delta=b[:600,None,:]-values[None,:,:]
                nearest=np.sqrt((delta*delta).sum(axis=2).min(axis=1))
                residuals[name]=dict(n=len(nearest),median_m=float(np.median(nearest)),p95_m=float(np.percentile(nearest,95)))
        result['paired_clouds'].update(raw_near_body=correct[np.linalg.norm(correct[:,:2],axis=1)<.8].tolist(),
            filtered_near_body=b.tolist(),alignment_hypothesis_residuals=residuals)
    else:result['pairing_error']='no identical raw/filtered source timestamp in 4 second window'
    for sub in subs:sub.unregister()
    result['end_robot_wall_s']=time.time();print(json.dumps(result,allow_nan=False))


if __name__=='__main__':main()
