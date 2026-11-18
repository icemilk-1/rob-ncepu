"""Offline P5 timing, TF, drift and sensor diagnostics. No robot imports."""
import argparse
import collections
import csv
import hashlib
import json
import math
import sys
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lite2_sim/controllers/sensor_capture'))


def write_json(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')


def distribution(values):
    a=np.asarray(values,dtype=float);a=a[np.isfinite(a)]
    if not len(a):return dict(count=0)
    return dict(count=len(a),min=float(a.min()),p50=float(np.median(a)),p95=float(np.percentile(a,95)),
                p99=float(np.percentile(a,99)),max=float(a.max()),mean=float(a.mean()),std=float(a.std()))


def matrix(xyz,q):
    q=np.asarray(q,dtype=float); q=q/np.linalg.norm(q)
    x,y,z,w=q
    result=np.eye(4)
    result[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    result[:3,3]=xyz
    return result


class RecordedTF:
    def __init__(self,rows):
        self.static={}; self.dynamic=collections.defaultdict(list)
        for row in rows:
            for item in row.get('transforms',[]):
                key=(item['parent'].lstrip('/'),item['child'].lstrip('/'))
                if row['topic']=='/tf_static':self.static[key]=matrix(item['xyz'],item['quat'])
                else:self.dynamic[key].append(item)
        self.times={}
        for key,items in self.dynamic.items():
            unique={i['stamp_s']:i for i in items}
            self.dynamic[key]=[unique[t] for t in sorted(unique)]
            self.times[key]=np.array(sorted(unique))

    def edge(self,key,t,max_gap=.5):
        if key in self.static:return self.static[key]
        if key not in self.times:return None
        times=self.times[key]; i=int(np.searchsorted(times,t))
        if i<len(times) and abs(times[i]-t)<1e-6:
            v=self.dynamic[key][i];return matrix(v['xyz'],v['quat'])
        if i==0 or i==len(times) or times[i]-times[i-1]>max_gap:return None
        a,b=self.dynamic[key][i-1:i+1]; f=(t-times[i-1])/(times[i]-times[i-1])
        qa,qb=np.array(a['quat']),np.array(b['quat'])
        if np.dot(qa,qb)<0:qb=-qb
        cosine=np.clip(np.dot(qa,qb),-1.,1.)
        if cosine>.9995:q=qa+f*(qb-qa)
        else:
            theta=math.acos(cosine);q=(math.sin((1-f)*theta)*qa+math.sin(f*theta)*qb)/math.sin(theta)
        return matrix(np.array(a['xyz'])*(1-f)+np.array(b['xyz'])*f,q)

    def lookup(self,target,source,t):
        target,source=target.lstrip('/'),source.lstrip('/')
        queue=[(target,np.eye(4))];seen={target}
        edges=set(self.static)|set(self.dynamic)
        while queue:
            current,pose=queue.pop(0)
            if current==source:return pose
            for parent,child in edges:
                if current not in (parent,child):continue
                nxt=child if current==parent else parent
                if nxt in seen:continue
                transform=self.edge((parent,child),t)
                if transform is None:continue
                if current==child:transform=np.linalg.inv(transform)
                seen.add(nxt);queue.append((nxt,pose@transform))
        return None


def pose_metrics(times,poses):
    if not poses:return dict(count=0)
    a=np.asarray(poses);yaw=np.unwrap(a[:,2]);a=a.copy();a[:,2]=yaw
    steps=np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1)
    return dict(count=len(a),duration_s=float(times[-1]-times[0]),
        x_range_m=float(np.ptp(a[:,0])),y_range_m=float(np.ptp(a[:,1])),
        x_std_m=float(a[:,0].std()),y_std_m=float(a[:,1].std()),
        yaw_range_deg=float(np.ptp(yaw)*180/np.pi),yaw_std_deg=float(yaw.std()*180/np.pi),
        maximum_step_m=float(steps.max()) if len(steps) else 0.,
        jumps_over_5cm=int((steps>.05).sum()),jump_threshold_m=.05,
        yaw_jumps_over_3deg=int((np.abs(np.diff(yaw))>np.deg2rad(3)).sum()))


def imu_metrics(groups):
    """Summarize raw IMU gyro and optional orientation without claiming truth."""
    result={}
    for topic,entries in sorted(groups.items()):
        if not entries or not any('angular_velocity_rad_s' in row for row in entries):continue
        unique={}
        for row in entries:
            stamp=row.get('stamp_s');gyro=row.get('angular_velocity_rad_s')
            if not isinstance(stamp,(int,float)) or not math.isfinite(stamp) or stamp<=0:continue
            if row.get('angular_velocity_valid') is False or not isinstance(gyro,list) or len(gyro)!=3:continue
            if not all(isinstance(value,(int,float)) and math.isfinite(value) for value in gyro):continue
            unique[float(stamp)]=row
        samples=[unique[stamp] for stamp in sorted(unique)]
        if not samples:continue
        times=np.asarray([row['stamp_s'] for row in samples],dtype=float)
        gyro=np.asarray([row['angular_velocity_rad_s'] for row in samples],dtype=float)
        intervals=np.diff(times);valid_intervals=(intervals>0)&(intervals<=.5)
        integrated=float(np.sum((gyro[:-1,2]+gyro[1:,2])*.5*intervals*valid_intervals)) if len(intervals) else 0.
        yaw_samples=[]
        for row in samples:
            q=row.get('orientation_xyzw')
            if row.get('orientation_valid') is False or not isinstance(q,list) or len(q)!=4:continue
            if not all(isinstance(value,(int,float)) and math.isfinite(value) for value in q):continue
            x,y,z,w=q
            yaw_samples.append((row['stamp_s'],math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))))
        yaws=np.unwrap(np.asarray([item[1] for item in yaw_samples],dtype=float)) if yaw_samples else np.asarray([])
        result[topic]=dict(sample_count=len(samples),source_duration_s=float(times[-1]-times[0]) if len(times)>1 else 0.,
            source_interval_s=distribution(intervals.tolist()),max_gap_integrated_s=.5,
            angular_velocity_rad_s_mean=gyro.mean(axis=0).tolist(),
            angular_velocity_rad_s_std=gyro.std(axis=0).tolist(),
            integrated_angular_z_rad=integrated,integrated_angular_z_deg=float(np.rad2deg(integrated)),
            integrated_intervals=int(valid_intervals.sum()),
            orientation_sample_count=len(yaw_samples),
            orientation_yaw_drift_deg=float(np.rad2deg(yaws[-1]-yaws[0])) if len(yaws)>1 else None,
            orientation_yaw_range_deg=float(np.rad2deg(np.ptp(yaws))) if len(yaws) else None,
            interpretation='stationary gyro mean is a bias candidate only when physical stationarity is independently confirmed')
    return result


def planar(m):return [float(m[0,3]),float(m[1,3]),math.atan2(m[1,0],m[0,0])]


def analyze(capture,out):
    out.mkdir(parents=True,exist_ok=True)
    for name in ['inventory','localization','mapping','multimodal','actuator','replay','calibration']:
        (out/name).mkdir(exist_ok=True)
    rows=[json.loads(x) for x in (capture/'samples.jsonl').read_text(encoding='utf-8').splitlines()]
    inv=json.loads((capture/'capture_inventory.json').read_text(encoding='utf-8'))
    manifest=json.loads((capture/'manifest.json').read_text(encoding='utf-8'))
    groups=collections.defaultdict(list)
    for row in rows:groups[row['topic']].append(row)
    tf=RecordedTF(rows)
    odom=[r for r in groups['/odom'] if 'xyz' in r]
    pose_series={k:dict(times=[],poses=[]) for k in ['odom_to_base','map_to_odom','map_to_base']}
    missing=0
    for row in odom:
        stamp=row['stamp_s'];local=matrix(row['xyz'],row['quat'])
        for key,m in [('odom_to_base',local),('map_to_odom',tf.lookup('map','odom',stamp)),
                      ('map_to_base',None)]:
            if key=='map_to_base':continue
            if m is None:missing+=1;continue
            pose_series[key]['times'].append(stamp);pose_series[key]['poses'].append(planar(m))
            if key=='map_to_odom':
                pose_series['map_to_base']['times'].append(stamp)
                pose_series['map_to_base']['poses'].append(planar(m@local))
    imu_rows=sorted((row for topic,entries in groups.items()
              if inv['topic_types'].get(topic) in ('sensor_msgs/Imu','sensor_msgs/msg/Imu')
              for row in entries if 'angular_velocity_rad_s' in row),key=lambda row:row['stamp_s'])
    imu_times=np.asarray([row['stamp_s'] for row in imu_rows],dtype=float)
    diag_path=out/'localization_diagnostics.csv'
    with diag_path.open('w',encoding='utf-8-sig',newline='') as stream:
        fields=['odom_stamp_s','odom_receive_ros_s','odom_source_age_s','odom_frame_id','base_frame_id',
                'odom_x_m','odom_y_m','odom_yaw_rad','map_to_odom_x_m','map_to_odom_y_m',
                'map_to_odom_z_m','map_to_odom_yaw_rad','map_base_x_m','map_base_y_m','map_base_yaw_rad',
                'imu_topic','imu_stamp_s','imu_nearest_delta_s','imu_angular_x_rad_s',
                'imu_angular_y_rad_s','imu_angular_z_rad_s','imu_yaw_rad','imu_frame_id']
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for row in odom:
            stamp=row['stamp_s'];local=matrix(row['xyz'],row['quat'])
            map_odom=tf.lookup('map','odom',stamp)
            mapped=None if map_odom is None else map_odom@local
            output=dict(odom_stamp_s=stamp,odom_receive_ros_s=row.get('receive_ros_s'),
                odom_source_age_s=(None if row.get('receive_ros_s') is None else row['receive_ros_s']-stamp),
                odom_frame_id=row.get('frame_id'),base_frame_id=row.get('child'),
                odom_x_m=row['xyz'][0],odom_y_m=row['xyz'][1],odom_yaw_rad=planar(local)[2],
                map_to_odom_x_m=None if map_odom is None else map_odom[0,3],
                map_to_odom_y_m=None if map_odom is None else map_odom[1,3],
                map_to_odom_z_m=None if map_odom is None else map_odom[2,3],
                map_to_odom_yaw_rad=None if map_odom is None else planar(map_odom)[2],
                map_base_x_m=None if mapped is None else mapped[0,3],
                map_base_y_m=None if mapped is None else mapped[1,3],
                map_base_yaw_rad=None if mapped is None else planar(mapped)[2])
            if len(imu_times):
                i=int(np.searchsorted(imu_times,stamp));candidates=[j for j in (i-1,i) if 0<=j<len(imu_times)]
                nearest=min(candidates,key=lambda j:abs(imu_times[j]-stamp))
                sample=imu_rows[nearest];delta=abs(float(sample['stamp_s'])-stamp)
                if delta<=.05 and sample.get('angular_velocity_valid') is not False:
                    output.update(imu_topic=sample['topic'],imu_stamp_s=sample['stamp_s'],
                        imu_nearest_delta_s=delta,
                        imu_angular_x_rad_s=sample['angular_velocity_rad_s'][0],
                        imu_angular_y_rad_s=sample['angular_velocity_rad_s'][1],
                        imu_angular_z_rad_s=sample['angular_velocity_rad_s'][2],
                        imu_frame_id=sample.get('frame_id'))
                    q=sample.get('orientation_xyzw')
                    if sample.get('orientation_valid') is not False and isinstance(q,list) and len(q)==4:
                        x,y,z,w=q
                        output['imu_yaw_rad']=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            writer.writerow(output)
    metrics={key:pose_metrics(**value) for key,value in pose_series.items()}
    state=groups['/airace/state'];execution=groups['/airace/execution']
    basics=collections.Counter(str(r['data'].get('basic')) for r in state if isinstance(r.get('data'),dict))
    armed=sum(bool(r['data'].get('control',{}).get('armed')) for r in execution if isinstance(r.get('data'),dict))
    nonzero=sum(any(abs(v)>1e-8 for v in r['data'].get('sent',[])) for r in execution if isinstance(r.get('data'),dict))
    metrics.update(operator_confirmation=manifest['operator_stationary_confirmed'],
        state_basic_counts=dict(basics),armed_samples=armed,nonzero_sent_samples=nonzero,
        physical_stationarity_truth='operator statement; vendor feedback is not external truth',
        map_odom_unavailable_at_odom_stamp=missing,
        standing_60s_gate=(set(basics)=={'6'} and metrics['odom_to_base'].get('duration_s',0)>=60 and armed==0 and nonzero==0))
    metrics['imu_diagnostics']=imu_metrics(groups)
    write_json(out/'localization/imu_diagnostics.json',metrics['imu_diagnostics'])
    write_json(out/'localization/static_pose_metrics.json',metrics)
    write_json(out/'localization/pose_series.json',pose_series)
    delays={}
    topic_rows=[]
    for topic,stat in sorted(inv['statistics'].items()):
        entries=groups[topic]
        ages=[r['receive_ros_s']-r['stamp_s'] for r in entries if r.get('stamp_s',0)>0]
        delays[topic]=distribution(ages)
        valid_stamps=[r['stamp_s'] for r in entries if r.get('stamp_s',0)>0]
        header_rate=(len(valid_stamps)-1)/(valid_stamps[-1]-valid_stamps[0]) if len(valid_stamps)>1 and valid_stamps[-1]>valid_stamps[0] else None
        last=stat.get('last_sample',{})
        status='observed' if stat['count'] else 'advertised_without_samples'
        topic_rows.append(dict(topic=topic,type=stat['type'],frequency_hz=stat.get('frequency_hz'),
            source_stamp_frequency_hz=header_rate,header_stamp_s=last.get('stamp_s'),
            onboard_receive_wall_s=last.get('receive_wall_s'),host_raw_receive_s=None,
            frame_id=last.get('frame_id'),publishers=stat['publishers'],status=status))
    audited={r['topic'] for r in topic_rows}
    for topic,publishers in inv['system_state'][0]:
        if topic not in audited:
            topic_rows.append(dict(topic=topic,type=inv['topic_types'].get(topic),frequency_hz=None,
                source_stamp_frequency_hz=None,header_stamp_s=None,onboard_receive_wall_s=None,
                host_raw_receive_s=None,frame_id=None,publishers=publishers,
                status='not_sampled_non_sensor_topic'))
    topic_rows.sort(key=lambda r:r['topic'])
    inventory=dict(capture=str(capture),ros_master_reachable=True,topics=topic_rows,
        nodes=inv['nodes'],system_state=inv['system_state'],
        missing_published_imu=not any(s['type']=='sensor_msgs/Imu' for s in inv['statistics'].values()),
        clock_probes=manifest['clock_probes'],raw_host_receive_time='not captured; HTTP status times are distinct',
        software_parameters_file=str(capture/'ros_inventory.json'),
        resources_file=str(capture/'system_audit.txt'),transport='SSH; adopted UI host-key policy; not independently pinned',
        sensor_ages_s=delays)
    write_json(out/'inventory/hardware_inventory.json',inventory)
    lines=['# ROS1 topic audit','',
       'Frequency is this subscriber arrival frequency (includes acquisition load), not a guaranteed sensor rate.',
       'Host Receive Time for raw messages is unavailable. Raw bag and samples use onboard receipt time;',
       'host_status.jsonl preserves separate HTTP request/response times and source-stamped localization.',
       'Clock offset uses SSH round-trip midpoint estimates; no clock was modified.','',
       '| Topic | Type | Arrival Hz | Source stamp | Onboard receipt | Host raw receipt | Frame | Publisher | Status |',
       '|---|---|---:|---:|---:|---|---|---|---|']
    for r in topic_rows:
        lines.append('| %s | %s | %s | %s | %s | missing | %s | %s | %s |'%(r['topic'],r['type'],
            'n/a' if r['frequency_hz'] is None else '%.3f'%r['frequency_hz'],r['header_stamp_s'],
            r['onboard_receive_wall_s'],r['frame_id'],', '.join(r['publishers']),r['status']))
    (out/'inventory/TOPIC_AUDIT.md').write_text('\n'.join(lines),encoding='utf-8')
    tfreport=dict(edges=[dict(parent=p,child=c,static=(p,c) in tf.static) for p,c in sorted(set(tf.static)|set(tf.dynamic))],
                  odom_source_age_s=delays.get('/odom'),lidar_source_age_s=delays.get('/rslidar_points'),
                  exact_time_lookup_missing=missing,interpolation_max_gap_s=.5,extrapolation_allowed=False)
    write_json(out/'localization/tf_diagnostics.json',tfreport)
    imu_crosscheck=('No active ROS sensor_msgs/Imu samples were captured.' if not metrics['imu_diagnostics']
                    else 'Raw IMU samples were captured; see imu_diagnostics.json. Gyro integration is a sensor-derived estimate, not external heading truth.')
    (out/'localization/tf_diagnostics.md').write_text('# TF diagnostics\n\n'+
        'Quaternion SLERP + linear translation interpolation; bracket gaps >0.5 s and extrapolation rejected.\n\n'+
        'Transforms are decomposed at each odometry source stamp, never latest-TF applied to old odometry.\n\n'+
        'Odom receipt-minus-source age (seconds): '+json.dumps(delays.get('/odom'))+'\n\n'+
        'Camera mount chain must be connected to base_link before fusion. Full edges in tf_diagnostics.json.\n\n'+
        imu_crosscheck+' Vendor odometry/SLAM is not motion truth.\n',encoding='utf-8')
    ext=capture/'extracted/index.json'
    if ext.exists():analyze_arrays(capture,out,tf,groups,delays)
    return metrics


def analyze_arrays(capture,out,tf,groups,delays):
    index=json.loads((capture/'extracted/index.json').read_text(encoding='utf-8'))
    entries=index['rows'];depths=[r for r in entries if 'depth' in r['topic'] and 'encoding' in r]
    clouds=[r for r in entries if r['topic']=='/rslidar_points'];maps=[r for r in entries if r['topic']=='/projected_map']
    lidar_stamps=np.array([r['stamp_s'] for r in groups['/rslidar_points'] if 'stamp_s' in r])
    sync=[];reason_counts=collections.Counter();valid=0
    from navigation_core.depth import DepthObservation
    from navigation_core.multimodal import MultimodalNavigationEncoder
    # No placeholder 2997-vector is used. Valid fused observations require a
    # complete historical decision (map/path/goal) and calibrated sensor TF.
    for r in depths:
        dt=float(np.min(np.abs(lidar_stamps-r['stamp_s']))) if len(lidar_stamps) else None
        reasons=[]
        if dt is None or dt>.05:reasons.append('nearest_lidar_stamp_gap_exceeds_50ms')
        mount=tf.lookup('base_link',r['frame_id'],r['stamp_s'])
        if mount is None:reasons.append('missing_base_camera_extrinsics')
        age=r['bag_receive_s']-r['stamp_s']
        if age<0 or age>.25:reasons.append('depth_source_age_outside_0_to_250ms')
        reasons.append('no_recorded_navigation_path_and_goal')
        for reason in reasons:reason_counts[reason]+=1
        sync.append(dict(stamp_s=r['stamp_s'],topic=r['topic'],nearest_lidar_abs_stamp_gap_s=dt,
                         depth_bag_age_s=age,valid=not reasons,reasons=reasons))
        valid+=not reasons
    depth_summary={topic:dict(sampled_frames=sum(r['topic']==topic for r in depths),
        invalid_fraction=distribution([r['nonpositive_nonfinite_fraction'] for r in depths if r['topic']==topic]),
        encoder_valid_fraction=distribution([r['encoder_valid_fraction'] for r in depths if r['topic']==topic]),
        min_positive_m=min((r['positive_min_m'] for r in depths if r['topic']==topic and r['positive_min_m'] is not None),default=None),
        max_positive_m=max((r['positive_max_m'] for r in depths if r['topic']==topic and r['positive_max_m'] is not None),default=None))
        for topic in sorted(set(r['topic'] for r in depths))}
    write_json(out/'multimodal/realsense_depth_metrics.json',dict(topics=depth_summary,
        frame_contracts=[{k:r[k] for k in ('topic','encoding','width','height','step','unit_scale_to_m')} for r in depths[:2]],
        range_caveat='Observed positive depth range, not validated accuracy or device measurement limits.',
        unit_source='ROS RealSense Z16 16UC1 millimetre convention; physical scale not independently checked',
        temporal_noise_caveat='No calibrated target; no physical range-error estimate.',extraction_errors=index['errors']))
    write_json(out/'multimodal/sync_metrics.json',dict(samples=sync,valid_count=valid,
        invalid_reason_counts=dict(reason_counts),nearest_lidar_stamp_gap_s=distribution([r['nearest_lidar_abs_stamp_gap_s'] for r in sync if r['nearest_lidar_abs_stamp_gap_s'] is not None]),
        fusion_sync_threshold_s=.05,threshold_source='P5 diagnostic acceptance choice; not measured hardware limit',
        one_way_network_latency_s=None,source_age_semantics='Sensor header to onboard ROS bag receive; includes driver and recording load, not pure network latency'))
    resized=[];stamps=[]
    for r in depths:
        a=np.load(capture/'extracted'/r['array_file'])['depth_m']
        yy=np.minimum((np.arange(45)+.5)*a.shape[0]/45,a.shape[0]-1).astype(int)
        xx=np.minimum((np.arange(80)+.5)*a.shape[1]/80,a.shape[1]-1).astype(int)
        resized.append(a[np.ix_(yy,xx)]);stamps.append(r['stamp_s'])
    np.savez_compressed(out/'multimodal/real_multimodal_observations.npz',
        encoded_features=np.empty((0,3285),np.float32),depth_m_45x80=np.asarray(resized,dtype=np.float32),
        depth_stamp_s=np.array(stamps),valid=np.zeros(len(resized),bool))
    (out/'multimodal/sensor_sync_report.md').write_text('# Sensor synchronization\n\n'+
        'Native depth frames retain source encoding/stride and endian metadata. 16UC1 is converted by 0.001 m/unit; 32FC1 by 1 m/unit.\n\n'+
        'Native 240x424 is not divisible by the existing 9x16 pool; explicit pixel-center nearest sampling creates 45x80 diagnostic inputs preserving the full image field. This resampling is an adapter choice pending training parity validation.\n\n'+
        'Existing MultimodalNavigationEncoder remains the sole feature encoder. No fabricated LiDAR feature vector or camera mount is supplied.\n\n'+
        'RGB/aligned-depth correspondence is checked from actual frame IDs, CameraInfo, enable_sync and align_depth parameters; these do not establish independently calibrated LiDAR-camera extrinsics.\n\n'+
        'Nearest LiDAR/header gaps: '+json.dumps(distribution([r['nearest_lidar_abs_stamp_gap_s'] for r in sync if r['nearest_lidar_abs_stamp_gap_s'] is not None]))+
        '\n\nHeader differences are nominal ROS-clock differences; hardware clock synchronization and end-to-end Windows latency remain unvalidated.\n',encoding='utf-8')
    (out/'multimodal/MULTIMODAL_REAL_DATA_ACCEPTANCE.md').write_text('# Real multimodal acceptance: PARTIAL\n\n'+
        'Sampled depth candidates: %d; valid fused samples: %d; successful valid encoding: 0.\n\n'%(len(depths),valid)+
        'Invalid reasons: '+json.dumps(dict(reason_counts))+'\n\n'+
        'The NPZ contains real sampled depth and an EMPTY (0,3285) feature array, all validity flags false. It is not a successful fusion dataset.\n\n'+
        'Required next: verified base-camera mount/calibration provenance, clock validation, complete historical navigation input.\n',encoding='utf-8')
    near=[];plot=[]
    for r in clouds:
        transform=tf.lookup('base_link',r['frame_id'],r['stamp_s'])
        if transform is None:continue
        xyz=np.load(capture/'extracted'/r['array_file'])['xyz']
        body=xyz@transform[:3,:3].T+transform[:3,3]
        mask=(np.abs(body[:,0])<.6)&(np.abs(body[:,1])<.5)
        selected=body[mask]
        box=(np.abs(selected[:,0])<=.3)&(np.abs(selected[:,1])<=.22)
        near.append(dict(stamp_s=r['stamp_s'],frame=r['frame_id'],total=len(xyz),near_body_count=len(selected),
                         hypothetical_footprint_xy_count=int(box.sum()),physical_source='unconfirmed'))
        if len(selected):plot.append(selected)
    np.savez_compressed(out/'mapping/near_body_points.npz',xyz=np.concatenate(plot) if plot else np.empty((0,3)))
    map_results=[];odom=groups['/odom']
    for r in maps:
        pose=tf.lookup('map','base_link',r['stamp_s'])
        if pose is None:
            map_results.append(dict(stamp_s=r['stamp_s'],valid=False,reason='exact_time_tf_unavailable'));continue
        grid=np.load(capture/'extracted'/r['array_file'])['grid']
        origin=matrix(r['origin_xyz'],r['origin_quat']);coords=np.argwhere(grid>=50)
        local=np.column_stack(((coords[:,1]+.5)*r['resolution'],(coords[:,0]+.5)*r['resolution'],np.zeros(len(coords))))
        world=local@origin[:3,:3].T+origin[:3,3]
        body=(world-pose[:3,3])@pose[:3,:3]
        distance=np.linalg.norm(world[:,:2]-pose[:2,3],axis=1)
        nearest=int(np.argmin(distance)) if len(distance) else None
        map_results.append(dict(stamp_s=r['stamp_s'],valid=True,
            nearest_occupied_center_m=None if nearest is None else float(distance[nearest]),
            nearest_cell_row_col=None if nearest is None else coords[nearest].tolist(),
            occupied_centers_in_hypothetical_footprint=int(((np.abs(body[:,0])<=.3)&(np.abs(body[:,1])<=.22)).sum())))
    write_json(out/'mapping/occupancy_source_analysis.json',dict(raw_cloud_samples=near,map_samples=map_results,
        physical_source='unconfirmed',footprint_status='0.60x0.44 m hypothetical; not measured',
        limitations=['No pre-session OctoMap history','No loop closure intervention performed','No independently calibrated physical footprint',
                     'Ray-level insertion provenance not recorded; cloud-cell proximity alone cannot establish source']))
    (out/'mapping/MAP_DIAGNOSIS.md').write_text('# Map source diagnosis: PARTIAL\n\n'+
        'Each sampled raw cloud is transformed using recorded TF into base_link; near-body counts and original sample references are retained.\n\n'+
        'No occupied cell is deleted and no inflation or filter parameter is changed. Physical source remains **unconfirmed**.\n\n'+
        'Map samples use exact-time recorded TF; failed lookups stay invalid. Full keyframe history before this recording is unavailable, so ray clearing and old-map correction after loop closure cannot be proven.\n\n'+
        'Next: independently measure body/legs/cables, photograph reflective objects, compare synchronized raw and filtered returns with graph/keyframe insertion history, and verify obstacle retention before any self-filter change.\n',encoding='utf-8')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--capture',type=Path,required=True);parser.add_argument('--out',type=Path)
    args=parser.parse_args();out=args.out or ROOT/'navigation_benchmark/results/p5_real_calibration'
    print(json.dumps(analyze(args.capture,out),ensure_ascii=False))


if __name__=='__main__':main()
