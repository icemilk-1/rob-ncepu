"""Read-only ROS1 bag extraction, compatible with Windows via rosbags.

Raw bags remain unchanged. Sampling is explicit and raw indexes are retained.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec*1e-9


def cloud_xyz(msg):
    endian='>' if msg.is_bigendian else '<'
    fields={f.name:f for f in msg.fields}
    if not all(x in fields for x in ('x','y','z')):
        raise ValueError('XYZ missing')
    formats={7:'f4',8:'f8'}
    result=[]
    buf=np.asarray(msg.data,dtype=np.uint8).tobytes()
    for name in ('x','y','z'):
        field=fields[name]
        if field.datatype not in formats: raise ValueError('Unsupported XYZ datatype')
        arr=np.ndarray((msg.height,msg.width),dtype=endian+formats[field.datatype],buffer=buf,
                       offset=field.offset,strides=(msg.row_step,msg.point_step))
        result.append(arr.reshape(-1))
    xyz=np.column_stack(result).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--capture',type=Path,required=True)
    args=parser.parse_args()
    out=args.capture/'extracted';out.mkdir(exist_ok=True)
    periods={'/rslidar_points':1.,'/filtered_points':1.,'/camera/depth/image_rect_raw':.5,
             '/camera/aligned_depth_to_color/image_raw':.5,'/camera/color/image_raw':5.,
             '/projected_map':0.,'/odom':0.}
    rows=[]; last={}; depth_metrics=[]; errors=[]
    with AnyReader([args.capture/'passive.bag']) as reader:
        imu_types=('sensor_msgs/Imu','sensor_msgs/msg/Imu')
        imu_topics={c.topic for c in reader.connections if c.msgtype in imu_types}
        periods.update({topic:0.0 for topic in imu_topics})
        counts=[dict(topic=c.topic,type=c.msgtype,count=c.msgcount) for c in reader.connections]
        (out/'bag_index.json').write_text(json.dumps(dict(start_ns=reader.start_time,end_ns=reader.end_time,
                           duration_s=reader.duration*1e-9,connections=counts),indent=2),encoding='utf-8')
        cons=[c for c in reader.connections if c.topic in periods or c.topic=='/scan_matching_odometry/status']
        for connection,ts,raw in reader.messages(connections=cons):
            topic=connection.topic
            t=ts*1e-9
            if t-last.get(topic,-float('inf'))<periods.get(topic,0):continue
            last[topic]=t
            try:
                msg=reader.deserialize(raw,connection.msgtype)
                row=dict(topic=topic,bag_receive_s=t,stamp_s=stamp(msg.header),frame_id=msg.header.frame_id)
                if topic=='/odom':
                    p,q=msg.pose.pose.position,msg.pose.pose.orientation
                    row.update(xyz=[p.x,p.y,p.z],quat=[q.x,q.y,q.z,q.w],child=msg.child_frame_id)
                    rows.append(row);continue
                if connection.msgtype in imu_types:
                    q=msg.orientation; w=msg.angular_velocity; a=msg.linear_acceleration
                    orientation_covariance=list(msg.orientation_covariance)
                    angular_covariance=list(msg.angular_velocity_covariance)
                    row.update(orientation_xyzw=[q.x,q.y,q.z,q.w],
                               orientation_valid=(orientation_covariance[0]>=0.0 and
                                   sum(v*v for v in (q.x,q.y,q.z,q.w))>1e-12),
                               angular_velocity_rad_s=[w.x,w.y,w.z],
                               angular_velocity_valid=angular_covariance[0]!=-1.0,
                               linear_acceleration_m_s2=[a.x,a.y,a.z],
                               orientation_covariance=orientation_covariance,
                               angular_velocity_covariance=angular_covariance,
                               linear_acceleration_covariance=list(msg.linear_acceleration_covariance))
                    rows.append(row);continue
                if topic=='/scan_matching_odometry/status':
                    row['converged']=bool(msg.has_converged)
                    row['matching_error']=float(msg.matching_error)
                    row['inlier_fraction']=float(msg.inlier_fraction)
                    rows.append(row);continue
                name='%06d.npz'%len(rows)
                row['array_file']=name
                if topic in ['/rslidar_points','/filtered_points']:
                    xyz=cloud_xyz(msg); np.savez_compressed(out/name,xyz=xyz)
                    row.update(point_count=len(xyz),height=msg.height,width=msg.width)
                elif topic=='/projected_map':
                    p,q=msg.info.origin.position,msg.info.origin.orientation
                    row.update(resolution=msg.info.resolution,width=msg.info.width,height=msg.info.height,
                               origin_xyz=[p.x,p.y,p.z],origin_quat=[q.x,q.y,q.z,q.w])
                    np.savez_compressed(out/name,grid=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width))
                else:
                    row.update(encoding=msg.encoding,height=msg.height,width=msg.width,step=msg.step,
                               is_bigendian=msg.is_bigendian)
                    data=np.asarray(msg.data,dtype=np.uint8)
                    if 'depth' in topic:
                        dtype={'16UC1':('u2',.001),'32FC1':('f4',1.)}.get(msg.encoding)
                        if dtype is None:raise ValueError('unsupported_depth_encoding_'+msg.encoding)
                        array=np.ndarray((msg.height,msg.width),dtype=('>' if msg.is_bigendian else '<')+dtype[0],
                                  buffer=data.tobytes(),strides=(msg.step,np.dtype(dtype[0]).itemsize))
                        depth=array.astype(np.float32)*dtype[1]
                        valid=np.isfinite(depth)&(depth>0)
                        within=valid&(depth>=.15)&(depth<=6.)
                        np.savez_compressed(out/name,depth_m=depth)
                        row.update(unit_scale_to_m=dtype[1],nonpositive_nonfinite_fraction=float(1-valid.mean()),
                                   outside_encoder_range_fraction=float((valid&~within).mean()),
                                   encoder_valid_fraction=float(within.mean()),
                                   positive_min_m=float(depth[valid].min()) if valid.any() else None,
                                   positive_max_m=float(depth[valid].max()) if valid.any() else None)
                        depth_metrics.append(row.copy())
                    else:
                        np.savez_compressed(out/name,raw_image=data)
                rows.append(row)
            except Exception as exc:
                errors.append(dict(topic=topic,bag_receive_s=t,error=str(exc)))
    (out/'index.json').write_text(json.dumps(dict(sampling_period_s=periods,rows=rows,errors=errors),indent=2),encoding='utf-8')
    print(json.dumps(dict(extracted=len(rows),errors=len(errors),capture=str(args.capture))))


if __name__=='__main__':main()
