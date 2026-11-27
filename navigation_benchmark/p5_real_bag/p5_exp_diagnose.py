"""Offline real-map diagnosis and same-input target comparison; no transport."""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'lite2_sim/controllers/sensor_capture'))
from host_ui.app.types import GridMap
from host_ui.app.explore import ExplorationPlanner
from host_ui.app.nav import plan_path as host_plan,_build_blocked
from navigation_core.exploration_adapters import from_host_grid,HostExplorationAdapter
from navigation_core.exploration_grid import start_diagnosis
from p5_analyze import matrix


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();out=args.out
    raw=json.loads((out/'real_snapshot.json').read_text(encoding='utf-8'))
    status=json.loads((out/'host_status.json').read_text(encoding='utf-8'))['status']
    m=raw['map'];qx,qy,qz,qw=m['origin_quat']
    # Reproduce the existing Host's yaw extraction exactly, including its
    # zero-quaternion -> zero-yaw behaviour. Record the invalid source rather
    # than normalizing it into an invented calibrated orientation.
    yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
    origin_valid=abs(float(np.linalg.norm(m['origin_quat']))-1.)<1e-3
    host=GridMap(m['width'],m['height'],m['resolution'],(m['origin_xyz'][0],m['origin_xyz'][1],math.degrees(yaw)),
                 bytes((v&255) for v in m['data']),name=m['frame_id'])
    host.source_stamp=m['stamp_s']
    transform=raw.get('map_to_base_at_map_stamp')
    if transform is None:raise RuntimeError('Exact-time map pose unavailable; do not substitute latest TF')
    body=matrix(transform['xyz'],transform['quat']);pose=(body[0,3],body[1,3],math.degrees(math.atan2(body[1,0],body[0,0])))
    canonical=from_host_grid(host);diag=start_diagnosis(canonical,pose)
    diag.update(source_stamp_s=m['stamp_s'],onboard_receive_s=m['receive_robot_wall_s'],
        origin_quaternion_valid=origin_valid,raw_origin_quaternion=m['origin_quat'],
        reconstruction_semantics='Existing Host yaw formula; zero quaternion is NOT validated orientation',
        source_age_at_receive_s=m['receive_robot_wall_s']-m['stamp_s'],
        tf_lookup='exact map header time',map_tf=transform,
        physical_source='unconfirmed; proximity is not evidence of self-reflection',
        historical_p3_1=dict(nearest_occupied_center_m=.047368748,inflate_m=.30,
            source='navigation_benchmark/results/p3_1_diagnostics/ROOT_CAUSE_REPORT.md',same_session=False))
    comparisons=[]
    base_cfg=dict(status.get('explore_config') or {})
    # Use the actual Host nav inflation for both planners. Other common settings
    # come from the frozen Host config, never guessed from the sim baseline.
    disk=json.loads((out/'baseline/host_ui/config.json').read_text(encoding='utf-8'))
    base_cfg.update(disk['explore']);base_cfg['inflate_m']=status['nav_config']['inflate_m']
    for radius in (.30,.45):
        cfg=dict(base_cfg,inflate_m=radius)
        for name,planner in [('host_baseline',ExplorationPlanner(cfg)),('unified',HostExplorationAdapter(cfg))]:
            begin=time.perf_counter();goal=planner.next_goal(host,pose,0.);elapsed=time.perf_counter()-begin
            route=None if goal is None else host_plan(host,pose[:2],goal,inflate_m=radius,allow_unknown=False,
                                                      shared_core=name=='unified')
            comparisons.append(dict(source='real_readonly_snapshot',planner=name,inflation_m=radius,
                goal=None if goal is None else list(goal),path=[] if route is None else route.path,
                plan_ok=None if route is None else route.ok,stats=planner.stats(),compute_s=elapsed,
                radius_scope='current_deployed_rule' if radius==.45 else 'offline_historical_diagnostic_only'))
    (out/'start_rejection_evidence.json').write_text(json.dumps(diag,indent=2),encoding='utf-8')
    (out/'real_readonly_plans.json').write_text(json.dumps(comparisons,indent=2),encoding='utf-8')
    # Compare the exact blocked bitmasks, not only selected success examples.
    parity={str(r):_build_blocked(host,r,False)[0]==__import__('navigation_core.exploration_grid',fromlist=['blocked_mask']).blocked_mask(canonical,r) for r in (.30,.45)}
    (out/'inflation_parity.json').write_text(json.dumps(dict(equal_masks=parity,
        cells=host.width*host.height,raw_map_sha256=canonical.identity),indent=2),encoding='utf-8')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle,Rectangle
        a=np.asarray(m['data']).reshape(host.height,host.width)
        px,py=pose[:2];c,s=math.cos(math.radians(pose[2])),math.sin(math.radians(pose[2]))
        gx,gy=host.world_to_index(px,py);pad=int(math.ceil(1.2/host.resolution))
        points=[];values=[]
        for y in range(max(0,gy-pad),min(host.height,gy+pad+1)):
            for x in range(max(0,gx-pad),min(host.width,gx+pad+1)):
                wx,wy=host.cell_center(x,y);dx,dy=wx-px,wy-py
                points.append((c*dx+s*dy,-s*dx+c*dy));values.append(host.at(x,y))
        points=np.asarray(points);values=np.asarray(values)
        fig,ax=plt.subplots(figsize=(7,7))
        for mask,color,label in [(values<0,'#999999','unknown'),(values>=50,'#202020','occupied'),
                                 ((values>=0)&(values<50),'#b8d7bd','observed free')]:
            if mask.any():ax.scatter(points[mask,0],points[mask,1],c=color,s=14,marker='s',label=label)
        for r,color in [(.30,'#1678ad'),(.45,'#db6d00')]:ax.add_patch(Circle((0,0),r,fill=False,color=color,lw=2,label='inflation %.2f m'%r))
        ax.add_patch(Rectangle((-.30,-.22),.60,.44,fill=False,edgecolor='red',lw=2,label='assumed body 0.60 x 0.44 m'))
        ax.plot(0,0,'r+');ax.set(xlim=(-1.1,1.1),ylim=(-1.1,1.1),xlabel='body x [m]',ylabel='body y [m]',
            title='Real map at exact-time TF; physical source unconfirmed');ax.set_aspect('equal');ax.legend(loc='upper right',fontsize=8)
        fig.tight_layout();fig.savefig(out/'start_rejection.png',dpi=160);plt.close(fig)
    except ImportError:pass
    cloud=raw.get('cloud');cloud_evidence={}
    if cloud and 'base_link_to_cloud' in raw:
        t=raw['base_link_to_cloud'];tf=matrix(t['xyz'],t['quat']);xyz=np.asarray(cloud['xyz'])
        transformed=xyz@tf[:3,:3].T+tf[:3,3]
        near=(np.abs(transformed[:,0])<.6)&(np.abs(transformed[:,1])<.5)
        inside=(np.abs(transformed[:,0])<=.30)&(np.abs(transformed[:,1])<=.22)
        cloud_evidence=dict(point_count=len(xyz),near_body_count=int(near.sum()),assumed_footprint_xy_count=int(inside.sum()),
            cloud_stamp_s=cloud['stamp_s'],map_stamp_s=m['stamp_s'],cloud_minus_map_s=cloud['stamp_s']-m['stamp_s'],
            physical_source='unconfirmed; no synchronized physical object/robot shape measurement',
            base_to_lidar_tf=t,counts_are_xy_only=True)
        np.savez_compressed(out/'raw_cloud_body.npz',xyz=transformed,source_stamp_s=cloud['stamp_s'])
    (out/'self_return_evidence.json').write_text(json.dumps(cloud_evidence,indent=2),encoding='utf-8')
    print(json.dumps(dict(status=diag['status'],inflation=diag['inflation'],nearest={k:v[:1] for k,v in diag['nearby_sources'].items()},mask_parity=parity,cloud=cloud_evidence),indent=2))


if __name__=='__main__':main()
