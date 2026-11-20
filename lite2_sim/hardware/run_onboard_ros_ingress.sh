#!/bin/bash
set -euo pipefail

source_root="${AIRACE_DEPLOY_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
deployment_root="$(dirname "$source_root")"
evidence_root="${AIRACE_EVIDENCE_ROOT:-$deployment_root/evidence}"
source /opt/ros/melodic/setup.bash
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
export PYTHONUNBUFFERED=1
mkdir -p "$evidence_root"
exec /usr/bin/python "$source_root/lite2_sim/hardware/onboard_ros_ingress.py" \
  --socket /tmp/airace-p6-ingress.sock \
  --report "$evidence_root/ingress_status.json" "$@"