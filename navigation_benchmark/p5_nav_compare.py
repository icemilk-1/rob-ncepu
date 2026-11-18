"""Offline one-factor A/B comparison and exact source rollback preparation.

This entry point never imports robot transports or constructs a HostNode.
The emitted CSVs explicitly distinguish software inputs from unexecuted real trials.
"""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
import socket
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from host_ui.app.nav import PointNavigator
from host_ui.app.types import GridMap


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();out=args.out
    source=out/'baseline/source'
    status=json.loads((out/'baseline/live_status.json').read_text(encoding='utf-8'))
    frozen=json.loads((out/'baseline/source_manifest.json').read_text(encoding='utf-8'))
    module_name='host_ui.app._p5_frozen_nav'
    spec=importlib.util.spec_from_file_location(module_name,source/'host_ui/app/nav.py')
    old=importlib.util.module_from_spec(spec);sys.modules[module_name]=old;spec.loader.exec_module(old)
    def forbidden(*args,**kwargs):raise AssertionError('Offline comparison attempted network access')
    socket.socket=forbidden;socket.create_connection=forbidden
    world=GridMap(140,140,.05,(-3.5,-3.5,0.),bytes(140*140))
    nav=dict(status['nav_config']);limits=dict(status['limits'])
    nav['adaptive_lookahead_enabled']=False
    baseline_config={'nav':nav,'limits':limits,'safety':status['safety_config']}
    candidate_config=json.loads(json.dumps(baseline_config))
    candidate_config['nav'].update(adaptive_lookahead_enabled=True,
                                  adaptive_lookahead_min_m=.20,adaptive_lookahead_time_s=.8)
    for name,config in [('baseline',baseline_config),('candidate',candidate_config)]:
        (out/(name+'_config.json')).write_text(json.dumps(config,indent=2),encoding='utf-8')
    (out/'rollback_config_patch.json').write_text(json.dumps({'nav':{'adaptive_lookahead_enabled':False}},indent=2),encoding='utf-8')
    cases=[('straight',(0.,0.,0.),[(0.,0.),(2.,0.)],None,.10),
           ('gentle_bend',(.2,0.,0.),[(0.,0.),(.35,0.),(1.,.3),(2.,.3)],None,.10),
           ('corner_low_speed',(.15,0.,0.),[(0.,0.),(.35,0.),(.35,1.)],None,.05),
           ('approach_endpoint',(0.,0.,0.),[(0.,0.),(.5,0.)],None,.10),
           ('endpoint_align',(0.,0.,0.),[(0.,0.),(.1,.1)],90.,.01),
           ('endpoint_stop',(0.,0.,90.),[(0.,0.),(.1,.1)],90.,.01)]
    results={'baseline':[],'candidate':[]};compatibility=[]
    for name,pose,path,goal_yaw,feedback in cases:
        cfg_a=dict(nav)
        cfg_b=dict(candidate_config['nav'])
        runs=[]
        for label,klass,cfg in [('frozen_baseline',old.PointNavigator,cfg_a),
                                ('baseline',PointNavigator,cfg_a),('candidate',PointNavigator,cfg_b)]:
            controller=klass(cfg,limits)
            assert controller.set_goal(*path[-1],goal_yaw,world,pose,0.)[0]
            controller._path=list(path)
            command=(controller.update(.04,pose,world) if label=='frozen_baseline' else
                     controller.update(.04,pose,world,linear_speed_m_s=feedback))
            snap=controller.snapshot()
            runs.append((command,snap))
            if label=='frozen_baseline':continue
            row=dict(evidence_scope='software_same_input',case=name,status=snap.state,
                linear_m_s=command[0],angular_rad_s=command[1],
                lookahead_m=snap.tracking.get('lookahead_distance_m'),
                target_map_json=json.dumps(snap.tracking.get('lookahead_target_map_m')),
                actual_endpoint_error_m='',actual_endpoint_yaw_error_deg='',
                real_run_executed=False,notes='Open-loop synthetic inputs; no physical or closed-loop improvement claim')
            results[label].append(row)
        compatible=runs[0][0]==runs[1][0] and runs[0][1].state==runs[1][1].state
        compatibility.append(dict(case=name,disabled_candidate_matches_frozen=compatible))
        assert compatible,'Default changed against frozen baseline: '+name
    fields=list(results['baseline'][0])
    for name,rows in results.items():
        rows.append(dict(evidence_scope='real_AB',case='straight_1m',status='NOT_EXECUTED',
            real_run_executed=False,notes='Unresolved EXT4 errors, loaded-source mismatch, and no approval for this specific action'))
        with (out/(name+'_metrics.csv')).open('w',encoding='utf-8',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    changed=[]
    for rel in ['host_ui/app/nav.py','host_ui/app/node.py','host_ui/app/config.py',
                'lite2_sim/controllers/sensor_capture/navigation_core/pure_pursuit.py']:
        p=ROOT/rel;target=out/'candidate/source'/rel;target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(p.read_bytes())
        changed.append(dict(path=rel,baseline_sha256=frozen['sha256'][rel],
                            candidate_sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    for rel in ['host_ui/app/state.py','lite2_sim/hardware/lite2_live.py',
                'lite2_sim/hardware/navigation_mapping.launch']:
        assert hashlib.sha256((ROOT/rel).read_bytes()).hexdigest()==frozen['sha256'][rel],rel+' changed'
    report=dict(compatibility=compatibility,changed_sources=changed,real_trials=0,
                baseline_disk_fingerprint=frozen['source_fingerprint'],
                loaded_fingerprint=status['build_identity'],
                runtime_matches_baseline_snapshot=status['build_identity']==frozen['source_fingerprint'],
                network_disabled=True,safety_sources_unchanged=True)
    (out/'software_comparison.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
