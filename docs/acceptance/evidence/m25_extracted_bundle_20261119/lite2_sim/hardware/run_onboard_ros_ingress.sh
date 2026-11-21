#!/bin/bash
set -euo pipefail

source_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
deployment_root="$(dirname "$source_root")"
source /opt/ros/melodic/setup.bash
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
export PYTHONUNBUFFERED=1
mkdir -p "$deployment_root/evidence"
exec /usr/bin/python "$source_root/lite2_sim/hardware/onboard_ros_ingress.py" \
  --socket /tmp/airace-p6-ingress.sock \
  --report "$deployment_root/evidence/ingress_status.json" "$@"
