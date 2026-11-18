"""Summarize paired ROS timestamp and load observations."""
import json
import argparse
from pathlib import Path
import numpy as np


def stats(values):
    if not len(values):
        return None
    values=np.asarray(values,dtype=float)
    return dict(n=len(values),median=float(np.median(values)),p95=float(np.percentile(values,95)),max=float(values.max()))


root=Path(__file__).resolve().parent/'results/p6_scan_real'
parser=argparse.ArgumentParser()
parser.add_argument('--suffix',default='',choices=('','_v2'))
args=parser.parse_args()
summary={}
for condition in ('idle','shadow','build'):
    path=root/('timing_'+condition+args.suffix+'.json')
    if not path.exists():
        continue
    data=json.loads(path.read_text())
    groups={}
    for row in data['rows']:
        key=row['topic']
        if key in ('/tf','/tf_static'):
            key+=' '+row['parent']+'->'+row['child']
        groups.setdefault(key,[]).append(row)
    streams={}
    for key,rows in groups.items():
        age=[r['receive_ros_s']-r['stamp_s'] for r in rows]
        periods=np.diff([r['receive_monotonic_s'] for r in rows])
        streams[key]=dict(receive_age_s=stats(age),receive_interval_s=stats(periods),
                          callback_duration_ms=stats([(r['callback_finished_monotonic_s']-r['receive_monotonic_s'])*1000 for r in rows]))
        if key=='/projected_map':
            streams[key]['unique_content_hashes']=len(set(r['content_sha256'] for r in rows))
    samples=data.get('system_samples',[])
    utilization=[]
    previous=None
    gpu=[]
    for sample in samples:
        counts=[int(v) for v in sample['cpu_stat'].splitlines()[0].split()[1:]]
        total=sum(counts[:8]);idle=counts[3]+counts[4]
        if previous and total>previous[0]:
            utilization.append(100*(1-(idle-previous[1])/(total-previous[0])))
        previous=(total,idle)
        if sample.get('gpu_load') is not None:
            gpu.append(float(sample['gpu_load'].strip())/10)
    summary[condition]=dict(streams=streams,cpu_utilization_percent=stats(utilization),
                           gpu_utilization_percent=stats(gpu),use_sim_time=data['inventory']['use_sim_time'])
(root/('load_timing_comparison'+args.suffix+'.json')).write_text(json.dumps(summary,indent=2)+'\n')
for condition,result in summary.items():
    print(condition,json.dumps({key:value for key,value in result.items() if key!='streams'}))
    for key in ('/rslidar_points','/odom','/tf odom->base_link','/projected_map'):
        print(key,json.dumps(result['streams'].get(key)))
