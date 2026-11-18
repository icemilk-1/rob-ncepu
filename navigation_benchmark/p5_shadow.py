"""Physically isolated replay: only data contracts and pure controllers imported.

Incomplete/stale observations are rejected before learned policy inference.
"""
import argparse
import collections
import csv
import hashlib
import json
import socket
import sys
import time
import zipfile
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from p5_analyze import ROOT, RecordedTF, matrix, planar, distribution, write_json
from navigation_core.contracts import NavigationDecisionObservation
from navigation_core.pure_pursuit import PurePursuitController
from navigation_core.controller_adapter import SessionControllerAdapter


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--capture',type=Path,required=True)
    args=parser.parse_args();out=ROOT/'navigation_benchmark/results/p5_real_calibration/replay'
    out.mkdir(exist_ok=True)
    rows=[json.loads(x) for x in (args.capture/'samples.jsonl').read_text(encoding='utf-8').splitlines()]
    host=[json.loads(x) for x in (args.capture/'host_status.jsonl').read_text(encoding='utf-8').splitlines()]
    paths=[r.get('status',{}).get('nav',{}).get('path') for r in host]
    if any(paths):raise RuntimeError('This incomplete-input replay must be extended for recorded navigation paths')
    tf=RecordedTF(rows);odom=[r for r in rows if r['topic']=='/odom' and 'xyz' in r]
    hist=[r for r in rows if r['topic']=='/airace/execution' and isinstance(r.get('data'),dict)]
    hist.sort(key=lambda r:r['receive_ros_s']);hist_times=np.array([r['receive_ros_s'] for r in hist])
    policies=[('ppo_original',ROOT/'lite2_sim/runs/rl_20261113/tracking_refined_45/policy.zip',
               '8884065f65bcf7aba2145e86af85e6113dd760622bfe3d06051b4468479eddff'),
              ('ppo_S0',None,'596d16f7c795e30cec0bdcf94ca1cd6ccad54e8ef7473118bfea7ff02289d7fb')]
    for path in (ROOT/'navigation_benchmark/results/p3_2_ppo_training/smoke_S0').rglob('*.zip'):
        if hashlib.sha256(path.read_bytes()).hexdigest()==policies[1][2]:policies[1]=(policies[1][0],path,policies[1][2]);break
    models={}
    for name,path,expected in policies:
        info=dict(path=None if path is None else str(path),expected_sha256=expected,verified=False)
        if path is not None and path.exists():
            info['actual_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
            try:
                with zipfile.ZipFile(path) as z:
                    bad=z.testzip();info['zip_integrity']=bad is None
                info['verified']=info['zip_integrity'] and info['actual_sha256']==expected
            except Exception as exc:info['error']=str(exc)
        models[name]=info
    settings={'command_timeout_s':.3,'observation_timeout_s':.36}
    # This snapshot contains no complete decisions: enforce that no inference
    # path can accidentally use a made-up map, path, lidar or goal.
    class ForbiddenPolicy:
        def prepare(self,*args):raise AssertionError('Incomplete observation reached policy')
        def predict(self,*args):raise AssertionError('Incomplete observation reached inference')
    session=SimpleNamespace(settings=settings)
    controllers={'pure_pursuit':PurePursuitController(settings),
                 'local_sampling':SessionControllerAdapter(session,'local_sampling')}
    for name,info in models.items():
        if info['verified']:controllers[name]=SessionControllerAdapter(session,'ppo',ForbiddenPolicy())
    def forbidden(*args,**kwargs):raise AssertionError('Network access is forbidden during offline replay')
    socket.socket=forbidden;socket.create_connection=forbidden
    commands=[]
    for r in odom:
        now=r['receive_ros_s'];source=r['stamp_s'];m=tf.lookup('map','odom',source)
        pose=None if m is None else planar(m@matrix(r['xyz'],r['quat']))
        observation=NavigationDecisionObservation(now,'robot_ros_wall',args.capture.name,
            pose_map=pose,map_frame_id='map',path_frame_id='map',path=[],goal=None,
            pose_map_timestamp_s=source,pose_map_valid=pose is not None,
            lidar_timestamp_s=None,validity={'pose_map':pose is not None,'lidar':False},
            metadata={'input_missing':['recorded_path','recorded_goal','synchronized_map']})
        j=int(np.searchsorted(hist_times,now,side='right'))-1
        recorded=hist[j]['data'].get('sent') if j>=0 else None
        for name,controller in controllers.items():
            begin=time.perf_counter();result=controller.step(observation)
            elapsed=time.perf_counter()-begin
            # No fallback can be applied when the observation was rejected.
            if result.status in ('suggested','aligning'):raise AssertionError('Incomplete observation was accepted')
            commands.append(dict(timestamp_s=now,pose_stamp_s=source,controller=name,
                observation_valid=False,raw_policy_action_json='',raw_proposal_v_m_s='',raw_proposal_w_rad_s='',
                guard_v_m_s=result.command.linear_x_m_s,guard_w_rad_s=result.command.angular_z_rad_s,
                historical_v_m_s=None if recorded is None else recorded[0],
                historical_w_rad_s=None if recorded is None else recorded[1],
                status=result.status,reject_reason=result.reason or result.status,
                compute_s=elapsed,policy_inference_executed=False,
                swept_body_guard_executed=False,output_semantics='ingress_rejection_zero_not_policy_guard_verdict',
                isolation='offline_no_transport_or_sdk_network_disabled'))
    with (out/'real_replay_commands.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(commands[0]));writer.writeheader();writer.writerows(commands)
    summary={}
    for name in controllers:
        selected=[r for r in commands if r['controller']==name]
        summary[name]=dict(observations=len(selected),valid_decisions=0,policy_inferences=0,
            rejects=dict(collections.Counter(r['reject_reason'] for r in selected)),
            ingress_compute_s=distribution([r['compute_s'] for r in selected]),
            action_distribution=None,unsafe_occupied_ratio=None,
            caveat='Rejected observations; no valid proposal denominator; timings are ingress checks, not policy inference')
    write_json(out/'policy_shadow_metrics.json',dict(controllers=summary,models=models,
        network_construction_blocked=True,same_observation_for_all_controllers=True,
        historical_path_present=False,source_capture=str(args.capture),
        closed_loop_claim=False,qualification='shadow_only; real actuation not qualified'))
    (out/'REAL_REPLAY_REPORT.md').write_text('# Real replay: PARTIAL (input rejection audit)\n\n'+
        'All controllers receive the same source-stamped pose and explicitly missing historical path/goal/map inputs. No synthetic target is substituted.\n\n'+
        'Existing PurePursuitController and SessionControllerAdapter perform ingress rejection. Models are hash- and ZIP-verified, but no real policy forward pass is permitted for invalid observations. No action distribution or unsafe_occupied fraction is claimed.\n\n'+
        'Raw policy action fields remain empty; guard zero and historical bridge outputs are separate. Network constructors are blocked; HostNode, SDK, execution adapter and robot transports are not imported.\n\n'+
        'PPO retains offline/shadow-only status. Replay cannot demonstrate closed-loop alternate trajectories.\n',encoding='utf-8')
    print(json.dumps(summary))


if __name__=='__main__':main()
