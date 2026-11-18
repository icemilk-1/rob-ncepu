"""Bounded baseline/shared MuJoCo exploration runs, never robot actuation."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1];PROJECT=ROOT/'lite2_sim'
sys.path.insert(0,str(PROJECT));sys.path.insert(0,str(PROJECT/'controllers/sensor_capture'))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=15.)
    parser.add_argument('--variants',nargs='+',default=['baseline','shared'])
    args=parser.parse_args()
    import mujoco
    from mujoco_navigation import configure_navigation,run_navigation
    from tools.prepare_mujoco import build_scene,SIMULATION
    profile=json.loads((PROJECT/'config/unified_frontier_v1.json').read_text(encoding='utf-8'))['core']
    for name in args.variants:
        if name not in ('baseline','shared'):raise ValueError('Unknown variant')
        out=args.out/'mujoco'/name
        out.mkdir(parents=True,exist_ok=False)
        config=configure_navigation(json.loads((PROJECT/'config/sensor_lab.json').read_text(encoding='utf-8')),'sensor_lab',seed=42)
        config['navigation'].update(exploration_mode=True,navigation_timeout_s=args.seconds,
            shared_exploration_core_enabled=name=='shared',local_controller='pure_pursuit')
        config['exploration']=profile
        (out/'config_snapshot.json').write_text(json.dumps(config,indent=2),encoding='utf-8')
        model,data,manifest=build_scene(config,'sensor_lab',out)
        for joint,target in config['joint_positions_rad'].items():
            data.ctrl[model.actuator(joint+'_servo').id]=target
        for _ in range(round(SIMULATION['settle_time_s']/SIMULATION['physics_step_s'])):mujoco.mj_step(model,data)
        mujoco.mj_forward(model,data)
        (out/'model_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
        # Native perception -> shared session -> expiring command -> independent
        # MuJoCo velocity executor -> sensor feedback closes this simulation loop.
        result=run_navigation(model,data,config,out,headless=True)
        summary=json.loads((out/'navigation_summary.json').read_text(encoding='utf-8'))
        print(json.dumps(dict(variant=name,summary=summary),default=str),flush=True)


if __name__=='__main__':main()
