"""Package the shared source and deploy the physically isolated onboard shadow."""
import hashlib
import json
import shlex
import tarfile
import time
from pathlib import Path

import sys as _sys
from pathlib import Path as _Path
if str(_Path(__file__).resolve().parents[2]) not in _sys.path:
    _sys.path.insert(0, str(_Path(__file__).resolve().parents[2]))
from navigation_benchmark.p5_real_bag.p5_connection import ROOT, connect


REMOTE = '/home/ysc/airace_p6_onboard'


def remote_run(client, command, timeout=30):
    _, stdout, stderr = client.exec_command('bash -lc ' + shlex.quote(command), timeout=timeout)
    result = dict(stdout=stdout.read().decode('utf-8', 'replace'),
                  stderr=stderr.read().decode('utf-8', 'replace'),
                  exit_code=stdout.channel.recv_exit_status())
    return result


def main():
    output = ROOT / 'navigation_benchmark/results/p6_onboard'
    archive = output / 'onboard_source.tgz'
    paths = []
    for relative in ('host_ui/app', 'host_ui/web', 'lite2_sim/onboard',
                     'lite2_sim/controllers/sensor_capture/navigation_core'):
        paths.extend((ROOT / relative).rglob('*'))
    paths.extend(ROOT / relative for relative in ('host_ui/__init__.py', 'lite2_sim/__init__.py',
        'lite2_sim/hardware/execution_guard.py', 'lite2_sim/hardware/obstacle_guard.py',
        'lite2_sim/hardware/onboard_ros_ingress.py', 'lite2_sim/hardware/run_onboard_ros_ingress.sh',
        'lite2_sim/hardware/airace-onboard-ingress.service', 'lite2_sim/hardware/onboard_timing_probe.py'))
    files = {}
    with tarfile.open(archive, 'w:gz') as bundle:
        for path in paths:
            if not path.is_file() or '__pycache__' in path.parts:
                continue
            relative = path.relative_to(ROOT).as_posix()
            files[relative] = hashlib.sha256(path.read_bytes()).hexdigest()
            info = bundle.gettarinfo(str(path), arcname='source/' + relative)
            info.mtime = 0
            info.mode = 0o755 if path.suffix == '.sh' else 0o644
            with path.open('rb') as source:
                bundle.addfile(info, source)
    baseline = json.loads((output / 'baseline/host_config.json').read_text(encoding='utf-8'))
    config = baseline['config']
    config.update(link=dict(kind='onboard', options={}),
                  record=dict(enabled=False, dir=REMOTE + '/data/sessions', hz=10.),
                  onboard=dict(socket_path='/tmp/airace-p6-ingress.sock',
                               ledger_path=REMOTE + '/data/tasks.json', map_timeout_s=8.))
    config['web'].update(host='127.0.0.1', port=8720, token='')
    config_path = output / 'onboard_config.json'
    config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding='utf-8')
    client = connect()
    try:
        remote_run(client, 'mkdir -p ' + REMOTE + '/data ' + REMOTE + '/evidence')
        with client.open_sftp() as sftp:
            sftp.put(str(archive), REMOTE + '/onboard_source.tgz')
            sftp.put(str(config_path), REMOTE + '/data/config.json')
        unpack = remote_run(client, 'cd ' + REMOTE + '; tar xzf onboard_source.tgz; '
            'venv/bin/python -c "from lite2_sim.onboard.runtime import OnboardNode; print(OnboardNode.runtime_location)"', 30)
        # Import test needs the source root, not the deployment root.
        if unpack['exit_code']:
            unpack = remote_run(client, 'cd ' + REMOTE + '/source; ../venv/bin/python -c '
                + shlex.quote('from lite2_sim.onboard.runtime import OnboardNode; print(OnboardNode.runtime_location)'), 30)
        print(json.dumps(unpack, ensure_ascii=False))
        if unpack['exit_code']:
            raise RuntimeError('Onboard import failed')
        launch = ('cd ' + REMOTE + '/source; '
                  'export LITE2_HOST_UI_DATA_DIR=' + REMOTE + '/data; '
                  'nohup ../venv/bin/python -m lite2_sim.onboard --config ../data/config.json '
                  '--port 8720 --ledger ../data/tasks.json >../evidence/runtime.log 2>&1 < /dev/null & '
                  'echo $!')
        runtime = remote_run(client, launch)
        ingress = remote_run(client, 'cd ' + REMOTE + '/source; nohup bash '
            'lite2_sim/hardware/run_onboard_ros_ingress.sh >../evidence/ingress.log 2>&1 < /dev/null & echo $!')
        manifest = dict(deployed_wall_s=time.time(), remote=REMOTE, files=files,
                        archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                        runtime=runtime, ingress=ingress, motion_output_enabled=False)
        (output / 'deployment_manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
        print(json.dumps(dict(runtime=runtime, ingress=ingress), ensure_ascii=False))
    finally:
        client.close()


if __name__ == '__main__':
    main()
