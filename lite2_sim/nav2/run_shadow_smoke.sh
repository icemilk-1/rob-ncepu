#!/usr/bin/env bash
set -eo pipefail
directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${AIRACE_SHADOW_TEST_DOMAIN:-$((70 + $$ % 120))}"
log=$(mktemp -t airace-nav2-smoke.XXXXXX)
ros2 launch "$directory/shadow.launch.py" > "$log" 2>&1 &
stack=$!
trap 'kill -TERM "$stack" 2>/dev/null || true; wait "$stack" 2>/dev/null || true' EXIT
if ! timeout 82 python3 -B "$directory/../tests/nav2_shadow_smoke.py"; then
    tail -100 "$log"
    exit 1
fi
grep -E 'Created.*(planner|controller)|MPPI|Behavior Tree' "$log" | sed -n '1,12p'
printf 'Nav2 log: %s\n' "$log"
