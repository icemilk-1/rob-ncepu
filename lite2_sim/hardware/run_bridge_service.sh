#!/bin/bash
# This launcher never starts/restarts the motion firmware or requests posture.
set -e
source /opt/ros/melodic/setup.bash
set -u
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export ROS_IP="${ROS_IP:-192.168.1.103}"
cd "$script_dir"
for required in lite2_live.py bridge_runtime.py execution_guard.py vendor_protocol.py \
    obstacle_guard.py obstacle_observation.py; do
    test -f "$required" || { echo "missing bridge runtime file: $required" >&2; exit 2; }
done
test -d "$(dirname "$script_dir")/controllers/sensor_capture/navigation_core" || {
    echo "missing shared navigation_core" >&2
    exit 2
}
python3 -c 'import obstacle_guard, obstacle_observation, vendor_protocol' || {
    echo "bridge runtime import preflight failed" >&2
    exit 2
}
exec python3 -u lite2_live.py bridge
