#!/usr/bin/env bash
# Supervise the onboard move_base and TEB suggestion adapter.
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
ADAPTER="$ROOT/lite2_sim/hardware/teb_cmd_vel_adapter.py"

set +u
source /opt/ros/melodic/setup.bash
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
if [ -z "${LITE2_TEB_ODOM_TOPIC:-}" ]; then
    odom_topic="$(timeout 4 rosparam get /airace/localization/odom_topic 2>/dev/null || true)"
    export LITE2_TEB_ODOM_TOPIC="${odom_topic:-/odom}"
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

# Adapter first: it owns the suggestion socket the runtime connects to.
# ROS Melodic is Python 2.7; the adapter imports rospy/actionlib. The socket
# path is a private ROS parameter (`~socket_path`), so pass it as a private
# remapping — the adapter does not parse --socket.
python2 "$ADAPTER" _socket_path:="$SOCKET" _config_path:="$CONFIG" &
adapter_pid=$!

roslaunch --wait "$ROOT/lite2_sim/hardware/teb/move_base_teb.launch" &
launch_pid=$!

echo "TEB stack up: adapter pid=$adapter_pid socket=$SOCKET launch pid=$launch_pid" >&2

while :; do
  if ! kill -0 "$adapter_pid" 2>/dev/null; then
    echo "TEB adapter exited" >&2
    exit 1
  fi
  if ! kill -0 "$launch_pid" 2>/dev/null; then
    echo "move_base launch exited" >&2
    exit 1
  fi
  sleep 2
done
