#!/usr/bin/env bash
set -euo pipefail
export PATH="/mnt/f/airace/research/scan_catkin/bin:/usr/bin:/bin"
export CMAKE_PREFIX_PATH=/home/icemilk/airace_scan_runtime/devel:/usr
export ROS_MASTER_URI=http://127.0.0.1:11381
export ROS_IP=127.0.0.1
export ROS_HOSTNAME=127.0.0.1
export ROS_LOG_DIR=/home/icemilk/airace_scan_runtime/ros_logs
export PYTHONPATH=/home/icemilk/airace_scan_runtime/devel/lib/python3/dist-packages
export ROS_PACKAGE_PATH=/home/icemilk/airace_scan_runtime/src:/usr/share
output_dir="${1:-/mnt/f/airace/navigation_benchmark/results/scan_race_20261117}"
mkdir -p "$output_dir/ros"
rosmaster --core -p 11381 > "$output_dir/ros/master.log" 2>&1 &
master_pid=$!
trap 'kill "$master_pid" 2>/dev/null || true; wait "$master_pid" 2>/dev/null || true' EXIT
sleep 2
python3 /mnt/f/airace/navigation_benchmark/scan_ros_probe.py \
    --inputs "$output_dir/inputs.json" --output "$output_dir/ros" \
    --upstream /mnt/f/airace/research/SCAN-Planner \
    --executable /home/icemilk/airace_scan_runtime/devel/lib/scan_planner/scan_planner_node
