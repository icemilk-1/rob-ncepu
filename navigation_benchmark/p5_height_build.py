"""Build isolated ROS height-map binaries; never changes a live control source."""
import hashlib
import json
import shlex
from pathlib import Path
from p5_connection import connect,ROOT


def main():
    out=ROOT/'navigation_benchmark/results/p5_exp02/20261116_211347/height_projection'
    out.mkdir(exist_ok=True)
    source=ROOT/'lite2_sim/hardware/navigation_height'
    identity=hashlib.sha256(b''.join(p.read_bytes() for p in sorted(source.glob('*')) if p.is_file())).hexdigest()[:12]
    remote='/home/ysc/airace_height_'+identity
    client=connect();sftp=client.open_sftp()
    try:sftp.mkdir(remote)
    except OSError:pass
    for path in source.glob('*'):
        if path.is_file():sftp.put(str(path),remote+'/'+path.name)
    sftp.close()
    command='source /opt/ros/melodic/setup.bash; cd '+shlex.quote(remote)+' && '
    command+='g++ -std=c++14 -O2 height_projection_test.cpp -o height_projection_test && ./height_projection_test && '
    command+='g++ -std=c++14 -O2 navigation_height_node.cpp -o navigation_height_node $(pkg-config --cflags --libs roscpp octomap tf2_ros)'
    _,stdout,stderr=client.exec_command('bash -lc '+shlex.quote(command),timeout=120)
    output=stdout.read();errors=stderr.read();code=stdout.channel.recv_exit_status()
    (out/'build_stdout.txt').write_bytes(output);(out/'build_stderr.txt').write_bytes(errors)
    (out/'build_manifest.json').write_text(json.dumps(dict(remote=remote,source_id=identity,exit_code=code,
        source_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in source.glob('*') if p.is_file()}),indent=2),encoding='utf-8')
    client.close();print(output.decode('utf-8','replace'));print(errors.decode('utf-8','replace')[-8000:]);print('exit',code)
    if code:raise SystemExit(code)


if __name__=='__main__':main()
