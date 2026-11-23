#!/usr/bin/env bash
set -eo pipefail

directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
prefix="$directory/root/opt/ros/melodic"
export LC_ALL=C.UTF-8
source /opt/ros/melodic/setup.bash
export CMAKE_PREFIX_PATH="$prefix:$CMAKE_PREFIX_PATH"
export ROS_PACKAGE_PATH="$prefix/share:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$prefix/lib:$directory/root/usr/lib/aarch64-linux-gnu:$directory/root/usr/lib:$LD_LIBRARY_PATH"
export ROS_LOG_DIR="$directory/log"
mkdir -p "$ROS_LOG_DIR"

children=()
cleanup() {
    for ((index=${#children[@]}-1; index>=0; index--)); do
        kill -TERM "${children[index]}" 2>/dev/null || true
        wait "${children[index]}" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

case "${1:-}" in
    live) ;;
    replay)
        bag=${2:?Specify a bag containing LiDAR and TF}
        port=${AIRACE_SLAM_TEST_MASTER_PORT:-11341}
        export ROS_MASTER_URI="http://127.0.0.1:$port"
        export ROS_IP=127.0.0.1
        unset ROS_HOSTNAME
        if timeout 2 rosparam list >/dev/null 2>&1; then
            echo "ROS master already listening at $ROS_MASTER_URI" >&2
            exit 1
        fi
        roscore -p "$port" >"$ROS_LOG_DIR/master.log" 2>&1 &
        children+=("$!")
        for ((attempt=0; attempt<10; attempt++)); do
            if timeout 1 rosparam list >/dev/null 2>&1; then break; fi
        done
        rosparam set /use_sim_time true
        ;;
    *) echo "Usage: $0 live | replay BAG" >&2; exit 2 ;;
esac

roslaunch "$directory/xavier_slam_field.launch" >"$ROS_LOG_DIR/$1-slam.log" 2>&1 &
children+=("$!")

if [[ $1 == replay ]]; then
    rosbag play "$bag" --clock --delay=2 --keep-alive --topics \
        /rslidar_points_self_filtered /tf /tf_static >"$ROS_LOG_DIR/replay-bag.log" 2>&1 &
    children+=("$!")
fi

if ! timeout 24 python - <<'PY'
from math import isinf, isnan
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
import rospy

rospy.init_node('airace_field_slam_check', anonymous=True)
scan = rospy.wait_for_message('/airace_slam_field/scan', LaserScan, timeout=12)
hits = sum(not (isinf(r) or isnan(r)) and scan.range_min <= r <= scan.range_max
           for r in scan.ranges)
print('Scan: frame=%s beams=%d finite_hits=%d' % (scan.header.frame_id, len(scan.ranges), hits))
grid = rospy.wait_for_message('/airace_slam_field/map', OccupancyGrid, timeout=10)
free = grid.data.count(0)
occupied = grid.data.count(100)
print('Map: frame=%s size=%dx%d resolution=%.3f free=%d occupied=%d' % (
    grid.header.frame_id, grid.info.width, grid.info.height, grid.info.resolution, free, occupied))
if (scan.header.frame_id != 'rslidar' or hits < 20 or
        grid.header.frame_id != 'airace_slam_field_map' or free == 0 or occupied == 0):
    raise SystemExit('Scan/map validation failed')
PY
then
    tail -60 "$ROS_LOG_DIR/$1-slam.log" >&2
    exit 1
fi
