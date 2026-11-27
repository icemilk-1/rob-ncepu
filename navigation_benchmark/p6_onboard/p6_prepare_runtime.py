"""Install an isolated Python runtime alongside the robot's existing Melodic stack."""
import shlex
import tarfile
from pathlib import Path

import sys as _sys
from pathlib import Path as _Path
if str(_Path(__file__).resolve().parents[2]) not in _sys.path:
    _sys.path.insert(0, str(_Path(__file__).resolve().parents[2]))
from navigation_benchmark.p5_real_bag.p5_connection import ROOT, connect


def main():
    local = ROOT / 'navigation_benchmark/results/p6_onboard'
    runtime = local / 'runtime/cpython-3.10.21-linux-aarch64-gnu'
    archive = local / 'python310-runtime.tgz'
    if not archive.exists():
        with tarfile.open(archive, 'w:gz') as output:
            def linux_metadata(info):
                info.mtime = 0
                if info.name.endswith('/bin/python3.10'):
                    info.mode = 0o755
                return info
            output.add(runtime, arcname='python310', filter=linux_metadata)
    wheel_archive = local / 'wheels.tgz'
    if not (local / 'wheels').is_dir():
        raise RuntimeError('Download the pinned aarch64 wheels, including Python 3.10 exceptiongroup, first.')
    with tarfile.open(wheel_archive, 'w:gz') as output:
        output.add(local / 'wheels', arcname='wheels')
    client = connect()
    try:
        base = '/home/ysc/airace_p6_onboard'
        _, stdout, _ = client.exec_command('mkdir -p ' + base, timeout=10)
        stdout.read()
        with client.open_sftp() as sftp:
            sftp.put(str(archive), base + '/python310-runtime.tgz')
            sftp.put(str(wheel_archive), base + '/wheels.tgz')
        command = ('set -e; cd ' + base + '; tar xzf python310-runtime.tgz 2>/dev/null; '
                   'chmod +x python310/bin/python3.10; tar xzf wheels.tgz 2>/dev/null; '
                   './python310/bin/python3.10 -m venv --copies venv; '
                   './venv/bin/python -m pip install --no-index --find-links wheels '
                   "'numpy==1.26.4' 'fastapi==0.115.12' 'uvicorn==0.34.3' "
                   "'websockets==13.1' 'python-multipart==0.0.20' 'paramiko==3.5.1'")
        _, stdout, stderr = client.exec_command('bash -lc ' + shlex.quote(command), timeout=240)
        text = stdout.read().decode('utf-8', 'replace') + stderr.read().decode('utf-8', 'replace')
        (local / 'runtime_install.log').write_text(text, encoding='utf-8')
        print(text[-1500:])
        print('exit', stdout.channel.recv_exit_status())
    finally:
        client.close()


if __name__ == '__main__':
    main()
