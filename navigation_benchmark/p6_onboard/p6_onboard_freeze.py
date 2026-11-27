"""Freeze the working tree and passively inventory the robot before P6 changes."""
import hashlib
import json
import shlex
import subprocess
import time
import urllib.request
import zipfile
from pathlib import Path

import sys as _sys
from pathlib import Path as _Path
if str(_Path(__file__).resolve().parents[2]) not in _sys.path:
    _sys.path.insert(0, str(_Path(__file__).resolve().parents[2]))
from navigation_benchmark.p5_real_bag.p5_connection import ROOT, connect


def main():
    target = ROOT / 'navigation_benchmark/results/p6_onboard'
    baseline = target / 'baseline'
    baseline.mkdir(parents=True, exist_ok=True)
    archive = baseline / 'working_sources.zip'
    if archive.exists():
        raise RuntimeError('Baseline already exists. Preserve the original freeze.')
    entries = {}
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as output:
        for directory in ('host_ui', 'lite2_sim/controllers/sensor_capture/navigation_core',
                          'lite2_sim/hardware', 'navigation_benchmark'):
            for source in (ROOT / directory).rglob('*'):
                if not source.is_file() or any(part in ('results', '__pycache__', 'build', 'dist')
                                               or part.startswith('.venv') for part in source.parts):
                    continue
                if source.suffix not in ('.py', '.json', '.yaml', '.launch', '.xml', '.html',
                                         '.js', '.css', '.ps1', '.spec', '.txt', '.sh'):
                    continue
                relative = source.relative_to(ROOT).as_posix()
                data = source.read_bytes()
                output.writestr(relative, data)
                entries[relative] = hashlib.sha256(data).hexdigest()
    for endpoint in ('status', 'config', 'health'):
        try:
            with urllib.request.urlopen('http://127.0.0.1:8710/api/' + endpoint, timeout=4) as response:
                data = json.load(response)
            (baseline / ('host_' + endpoint + '.json')).write_text(
                json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        except Exception as error:
            print(endpoint, type(error).__name__)
    manifest = dict(frozen_wall_s=time.time(), files=entries,
                    git_head=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                    git_status=subprocess.check_output(['git', 'status', '--short'], cwd=ROOT, text=True),
                    archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest())
    client = connect()
    try:
        remote = '/home/ysc/airace_p6_onboard_baseline'
        commands = {
            'environment': 'uname -a; cat /etc/os-release; python3 --version; cat /proc/device-tree/model; '
                           'nproc; free -m; date -u +%s.%N; cat /etc/nv_tegra_release; '
                           'ps -eo pid,pcpu,pmem,comm --sort=-pcpu | head -25',
            'ros': 'source /opt/ros/melodic/setup.bash; rosnode list; rostopic list; '
                   'rostopic info /airace/cmd_vel; rostopic info /cmd_vel; '
                   'rostopic info /odom; rostopic info /tf; rostopic info /rslidar_points; '
                   'rosparam dump ' + remote + '/rosparams.yaml',
            'freeze': 'mkdir -p ' + remote + '; '
                      'tar czf ' + remote + '/robot_runtime.tgz '
                      '-C /home/ysc airace_deployment_20261114/hardware '
                      'jueying_mapping_localization_ws/src/hdl_graph_slam '
                      '--exclude=*.bag --exclude=*.pcd; '
                      'sha256sum ' + remote + '/robot_runtime.tgz',
        }
        # Create the baseline directory before rosparam writes its snapshot.
        _, stdout, stderr = client.exec_command('mkdir -p ' + remote, timeout=10)
        stdout.read()
        for name in ('environment', 'freeze', 'ros'):
            _, stdout, stderr = client.exec_command('bash -lc ' + shlex.quote(commands[name]), timeout=90)
            text = stdout.read().decode('utf-8', 'replace') + stderr.read().decode('utf-8', 'replace')
            (baseline / (name + '.txt')).write_text(text, encoding='utf-8')
        with client.open_sftp() as sftp:
            for name in ('robot_runtime.tgz', 'rosparams.yaml'):
                sftp.get(remote + '/' + name, str(baseline / name))
        manifest['robot_baseline'] = remote
    finally:
        client.close()
    (baseline / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(json.dumps(dict(baseline=str(baseline), files=len(entries), archive_sha256=manifest['archive_sha256'])))


if __name__ == '__main__':
    main()
