#!/usr/bin/env bash
# Supervise the CMU SubT localPlanner/pathFollower stack and SafetyCore relay adapter.
set -euo pipefail
ROOT="${AIRACE_SOURCE_ROOT:-/home/ysc/airace_p6_onboard/source}"
CONFIG="${LITE2_CONFIG:-$ROOT/host_ui/config.json}"
SOCKET="${AIRACE_TEB_EXPORT_SOCK:-$(python3 -c '
import json, sys
from pathlib import Path
path = Path(sys.argv[1])
config = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
print((config.get("teb_motion") or {}).get("socket_path") or "/dev/shm/airace-teb.sock")
' "$CONFIG")}"
ADAPTER="$ROOT/lite2_sim/hardware/cmu_cmd_vel_adapter.py"

set +u
source /opt/ros/melodic/setup.bash
if [ -n "${LITE2_CMU_SETUP:-}" ] && [ -f "$LITE2_CMU_SETUP" ]; then
  source "$LITE2_CMU_SETUP"
fi
set -u
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
export AIRACE_SOURCE_ROOT="$ROOT"

if [ ! -f "$ADAPTER" ]; then
  echo "missing adapter: $ADAPTER" >&2
  exit 2
fi
if ! rosnode list >/dev/null 2>&1; then
  echo "ROS master not reachable; start the nav stack first" >&2
  exit 2
fi

adapter_pid=""
launch_pid=""
cleanup() {
  [ -n "${adapter_pid:-}" ] && kill -INT "$adapter_pid" 2>/dev/null || true
  [ -n "${launch_pid:-}" ] && kill -INT "$launch_pid" 2>/dev/null || true
  [ -n "${adapter_pid:-}" ] && wait "$adapter_pid" 2>/dev/null || true
  [ -n "${launch_pid:-}" ] && wait "$launch_pid" 2>/dev/null || true
  return 0
}
trap cleanup EXIT
trap 'exit 0' INT TERM

python2 "$ADAPTER" _socket_path:="$SOCKET" &
adapter_pid=$!

roslaunch --wait "$ROOT/lite2_sim/hardware/cmu/cmu_local_planner.launch" &
launch_pid=$!

echo "CMU local planner up: adapter pid=$adapter_pid socket=$SOCKET launch pid=$launch_pid" >&2

while :; do
  if ! kill -0 "$adapter_pid" 2>/dev/null; then
    echo "CMU adapter exited" >&2
    exit 1
  fi
  if ! kill -0 "$launch_pid" 2>/dev/null; then
    echo "CMU local_planner launch exited" >&2
    exit 1
  fi
  sleep 2
done
