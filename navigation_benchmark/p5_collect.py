"""Collect a fresh passive capture, host receipt samples and connection evidence."""
import argparse
import hashlib
import json
import shlex
import subprocess
import time
import urllib.request
from datetime import datetime
from pathlib import Path
from p5_connection import connect, ROOT


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=int,default=70)
    parser.add_argument('--stationary-confirmed',action='store_true')
    parser.add_argument('--lean',action='store_true')
    parser.add_argument('--localization-only',action='store_true',
                        help='Capture only IMU, odometry, TF and navigation execution topics')
    parser.add_argument('--no-bag',action='store_true',
                        help='Collect low-volume topic samples without starting rosbag record')
    args=parser.parse_args()
    if not args.stationary_confirmed:
        parser.error('Operator stationary confirmation required; no posture commands are sent')
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
    out=ROOT/'navigation_benchmark/results/p5_real_calibration'
    out.mkdir(exist_ok=True)
    run=out/'recordings'/stamp
    run.mkdir(parents=True,exist_ok=False)
    for name in ['inventory','localization','mapping','multimodal','actuator','replay','calibration']:
        (out/name).mkdir(exist_ok=True)
    (out/'latest_capture.txt').write_text(stamp,encoding='utf-8')
    for name,cmd in [('git_status',['git','status','--short']),('git_branch',['git','branch','--show-current']),
                     ('git_head',['git','rev-parse','HEAD'])]:
        (run/(name+'.txt')).write_bytes(subprocess.check_output(cmd,cwd=str(ROOT)))
    client=connect()
    remote='/home/ysc/airace_p5_'+stamp
    sftp=client.open_sftp()
    sftp.mkdir(remote)
    sftp.put(str(ROOT/'navigation_benchmark/p5_remote_capture.py'),remote+'/capture.py')
    probes=[]
    for _ in range(5):
        start=time.time()
        inp,stdout,stderr=client.exec_command("python3 -c 'import time; print(time.time())'",timeout=8)
        value=float(stdout.read().decode().strip())
        end=time.time()
        probes.append(dict(host_send_s=start,robot_wall_s=value,host_receive_s=end,rtt_s=end-start,
                           robot_minus_host_midpoint_s=value-(start+end)/2,
                           caveat='SSH process startup included; midpoint estimate, not NTP synchronization'))
    checks="LC_ALL=C; date -u; uptime; free -m; df -B1 /home /tmp; cat /proc/loadavg; cat /proc/net/dev; ip -s link; ps -eo pid,comm,args; find /home/ysc -maxdepth 3 -path '*/devel/setup.bash'"
    _,stdout,stderr=client.exec_command(checks,timeout=15)
    (run/'system_audit.txt').write_bytes(stdout.read()+stderr.read())
    setup='source /opt/ros/melodic/setup.bash; source /home/ysc/jueying_mapping_localization_ws/devel/setup.bash; source /home/ysc/realsense-driver-jetson/devel/setup.bash; '
    command=setup+'python '+shlex.quote(remote+'/capture.py')+' --out '+shlex.quote(remote)+' --seconds '+str(args.seconds)
    if not args.no_bag:command+=' --record'
    if args.lean:command+=' --lean'
    if args.localization_only:command+=' --localization-only'
    _,stdout,stderr=client.exec_command('bash -lc '+shlex.quote(command),timeout=args.seconds+60)
    started=time.time()
    with (run/'host_status.jsonl').open('w',encoding='utf-8') as f:
        while not stdout.channel.exit_status_ready():
            before=time.time()
            try:
                raw=urllib.request.urlopen('http://127.0.0.1:8710/api/status',timeout=2).read()
                data=json.loads(raw)
                row=dict(host_request_s=before,host_receive_s=time.time(),status=data)
            except Exception as e:
                row=dict(host_request_s=before,host_receive_s=time.time(),error=str(e))
            f.write(json.dumps(row,ensure_ascii=False)+'\n'); f.flush()
            if time.time()-started>args.seconds+100:
                raise RuntimeError('Capture exceeded bound; inspect only P5 process, do not stop robot services')
            time.sleep(.25)
    (run/'remote_stdout.txt').write_bytes(stdout.read())
    (run/'remote_stderr.txt').write_bytes(stderr.read())
    code=stdout.channel.recv_exit_status()
    manifest=dict(remote_directory=remote,local_directory=str(run),clock_probes=probes,
                  remote_exit_code=code,operator_stationary_confirmed=True,
                  motion_authorized=False,rosbag_recorded=not args.no_bag,
                  capture_profile=('localization_only' if args.localization_only else
                      ('lean_raw_sensors' if args.lean else 'broad_inventory')),
                  host_receipt_semantics='HTTP status snapshot receipt; not raw sensor arrival',files=[])
    for attr in sftp.listdir_attr(remote):
        if attr.filename=='capture.py': continue
        path=run/attr.filename
        start=time.time()
        sftp.get(remote+'/'+attr.filename,str(path))
        elapsed=time.time()-start
        manifest['files'].append(dict(name=attr.filename,size=path.stat().st_size,
            sha256=hashlib.sha256(path.read_bytes()).hexdigest(),transfer_s=elapsed,
            transfer_bytes_s=path.stat().st_size/elapsed if elapsed else None))
        print('Downloaded',attr.filename,path.stat().st_size,flush=True)
    (run/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    sftp.close(); client.close()
    print(json.dumps(dict(run=str(run),remote_exit_code=code)),flush=True)


if __name__=='__main__': main()
