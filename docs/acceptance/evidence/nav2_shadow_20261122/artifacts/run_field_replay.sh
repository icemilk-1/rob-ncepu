#!/usr/bin/env bash
set -eo pipefail

bag=${1:?Provide a ROS 2 Humble bag or --live}
cloud_topic=${2:-/rslidar_points}
case "$cloud_topic" in
    /rslidar_points|/rslidar_points_self_filtered) ;;
    *) echo "Unexpected LiDAR replay topic: $cloud_topic" >&2; exit 2 ;;
esac
directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "${AIRACE_NAV2_SETUP:-/opt/ros/humble/setup.bash}"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${AIRACE_SHADOW_TEST_DOMAIN:-$((70 + $$ % 120))}"

logs=$(mktemp -d -t airace-nav2-field.XXXXXXXX)
echo "Replay logs: $logs"
cat >"$logs/qos.yaml" <<YAML
/projected_map:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 1
/tf_static:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 10
$cloud_topic:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 5
YAML

sim_time=true
if [[ $bag == --live ]]; then
    sim_time=false
    export AIRACE_NAV2_LIVE_TEST=true
fi
ros2 launch "$directory/shadow.launch.py" use_sim_time:="$sim_time" \
    explore:="${AIRACE_NAV2_EXPLORE_TEST:-false}" >"$logs/nav2.log" 2>&1 &
nav=$!
if [[ $bag == --live ]]; then
    python3 -B "$directory/live_inputs.py" ros2 /field/mirror >"$logs/input.log" 2>&1 &
else
    ros2 bag play "$bag" --clock 30 --rate "${AIRACE_NAV2_REPLAY_RATE:-0.25}" --delay 3 \
        --qos-profile-overrides-path "$logs/qos.yaml" \
        --remap /projected_map:=/airace_nav2/projected_map_raw /odom:=/airace_nav2/odom \
        /tf:=/airace_nav2/tf /tf_static:=/airace_nav2/tf_static \
        "$cloud_topic:=/airace_nav2/rslidar_points" >"$logs/input.log" 2>&1 &
fi
player=$!
cleanup() {
    kill -TERM "$player" "$nav" 2>/dev/null || true
    wait "$player" "$nav" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if ! timeout 110 python3 -B "$directory/../tests/nav2_field_probe.py"; then
    echo "--- planner/error lines ---" >&2
    grep -aiE "error|fail|abort|cannot|invalid|planner|start coordinates|outside" \
        "$logs/nav2.log" | tail -80 >&2
    echo "--- nav2.log tail ---" >&2
    tail -40 "$logs/nav2.log" >&2
    echo "--- input.log tail ---" >&2
    tail -15 "$logs/input.log" >&2
    exit 1
fi
