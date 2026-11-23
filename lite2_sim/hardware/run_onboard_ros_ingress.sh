#!/bin/bash
set -euo pipefail

source_root="${AIRACE_DEPLOY_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
deployment_root="$(dirname "$source_root")"
evidence_root="${AIRACE_EVIDENCE_ROOT:-$deployment_root/evidence}"
set +u
source /opt/ros/melodic/setup.bash
set -u
USER_HOME="${HOME:-/home/ysc}"
[ -f "$USER_HOME/jueying_mapping_localization_ws/devel/setup.bash" ] && source "$USER_HOME/jueying_mapping_localization_ws/devel/setup.bash"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
export ROS_IP="${ROS_IP:-192.168.1.103}"
export ROS_HOSTNAME="${ROS_HOSTNAME:-192.168.1.103}"
export PYTHONUNBUFFERED=1
export AIRACE_SOURCE_ROOT="$source_root"
mkdir -p "$evidence_root"
exec /usr/bin/python "$source_root/lite2_sim/hardware/onboard_ros_ingress.py" \
  --socket /tmp/airace-p6-ingress.sock \
  --report "$evidence_root/ingress_status.json" "$@"
