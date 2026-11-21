#!/usr/bin/env python3
"""Launch existing ROS stack once, then keep service alive for systemd."""
import os, subprocess, time, signal
cmd=os.environ.get("LITE2_NAV_LAUNCH", "")
if not cmd:
    print("LITE2_NAV_LAUNCH is unset. No sensor/SLAM launch was claimed.", flush=True)
    while True: time.sleep(60)
proc=subprocess.Popen(cmd, shell=True, executable="/bin/bash")
try:
    while proc.poll() is None: time.sleep(1)
    raise SystemExit(proc.returncode or 1)
finally:
    if proc.poll() is None: proc.send_signal(signal.SIGINT)
