#!/usr/bin/env bash
# Start the onboard ROS stack once: mapping/localization first, then ingress (it
# needs a live master), then the depth camera. systemd restarts the stack if any
# child dies; the web console is BindsTo this unit and restarts with it.
set -euo pipefail
ROOT="${AIRACE_SOURCE_ROOT:-/opt/airace_clean}"
set +u
source /opt/ros/melodic/setup.bash
set -u
USER_HOME="${HOME:-/home/ysc}"
[ -f "$USER_HOME/jueying_mapping_localization_ws/devel/setup.bash" ] && source "$USER_HOME/jueying_mapping_localization_ws/devel/setup.bash"
# Do NOT source the RealSense workspace globally: its setup.bash replaces
# ROS_PACKAGE_PATH and would hide hdl_graph_slam / rslidar_pointcloud. The camera
# launch sources it in an isolated subshell below.
[ -f "$ROOT/ros1_ws/devel/setup.bash" ] && source "$ROOT/ros1_ws/devel/setup.bash"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
export ROS_IP="${ROS_IP:-192.168.1.103}"
export ROS_HOSTNAME="${ROS_HOSTNAME:-192.168.1.103}"
export AIRACE_DEPLOY_ROOT="$ROOT"
export AIRACE_SOURCE_ROOT="$ROOT"
export PYTHONUNBUFFERED=1
export AIRACE_POSE_GATE="${AIRACE_POSE_GATE:-arm}"

# Vendor video streaming competes with SLAM for CPU. The switch defaults on but
# only acts when an explicit, specific process pattern is configured; it never
# matches on a generic name such as "python3".
if [ "${LITE2_DISABLE_STREAMING:-1}" = "1" ]; then
    pattern="${LITE2_STREAMING_PATTERN:-}"
    if [ -n "$pattern" ] && [ "${#pattern}" -ge 8 ] && [ "$pattern" != "python3" ]; then
        if pkill -f -- "$pattern"; then
            echo "stopped vendor streaming (pattern: $pattern)"
        else
            echo "vendor streaming pattern matched no process: $pattern"
        fi
    else
        echo "LITE2_STREAMING_PATTERN unset or too generic; vendor streaming untouched"
    fi
fi

ingress="$ROOT/lite2_sim/hardware/run_onboard_ros_ingress.sh"
chmod +x "$ingress"
# Do NOT unlink /tmp/airace-p6-ingress.sock here: that socket is owned by the
# runtime (ShadowRosTransport binds it and unlinks a stale file itself).
ingress_pid=""
core_pid=""
nav_pid=""
teb_pid=""
camera_pid=""
ekf_pid=""
ekf_input_pid=""
obstacle_pid=""
cleanup() {
    if [ -n "$obstacle_pid" ]; then kill -TERM "$obstacle_pid" 2>/dev/null || true; fi
    if [ -n "${teb_pid:-}" ]; then kill -TERM "$teb_pid" 2>/dev/null || true; fi
    if [ -n "${ekf_pid:-}" ]; then kill -INT "$ekf_pid" 2>/dev/null || true; fi
    if [ -n "${ekf_input_pid:-}" ]; then kill -INT "$ekf_input_pid" 2>/dev/null || true; fi
    if [ -n "${camera_pid:-}" ]; then kill -INT "$camera_pid" 2>/dev/null || true; fi
    if [ -n "${nav_pid:-}" ]; then kill -INT "$nav_pid" 2>/dev/null || true; fi
    if [ -n "${ingress_pid:-}" ]; then kill -INT "$ingress_pid" 2>/dev/null || true; fi
    if [ -n "${teb_pid:-}" ]; then wait "$teb_pid" 2>/dev/null || true; fi
    if [ -n "${camera_pid:-}" ]; then wait "$camera_pid" 2>/dev/null || true; fi
    if [ -n "${ekf_input_pid:-}" ]; then wait "$ekf_input_pid" 2>/dev/null || true; fi
    if [ -n "${ekf_pid:-}" ]; then wait "$ekf_pid" 2>/dev/null || true; fi
    if [ -n "${nav_pid:-}" ]; then wait "$nav_pid" 2>/dev/null || true; fi
    if [ -n "$obstacle_pid" ]; then wait "$obstacle_pid" 2>/dev/null || true; fi
    if [ -n "${ingress_pid:-}" ]; then wait "$ingress_pid" 2>/dev/null || true; fi
    if [ -n "${core_pid:-}" ]; then kill -INT "$core_pid" 2>/dev/null || true; wait "$core_pid" 2>/dev/null || true; fi
    return 0
}
trap cleanup EXIT
trap 'exit 0' INT TERM

launch="${LITE2_MAPPING_LAUNCH:-$ROOT/lite2_sim/hardware/navigation_mapping.launch}"
imu_ekf="${LITE2_IMU_EKF:-1}"
ekf_tf=false
if [ "$imu_ekf" = "1" ]; then
    ekf_tf=true
    export LITE2_TEB_ODOM_TOPIC=/airace/odometry/imu_filtered
fi
# Robot self-filter: drop lidar returns inside the body/leg envelope before the
# map, otherwise the dog maps itself as occupied and the planner cannot leave
# the start cell. Set LITE2_SELF_FILTER=false to disable and re-map cleanly.
self_filter="${LITE2_SELF_FILTER:-true}"
case "$self_filter" in
    true|1) export LITE2_TEB_CLOUD_TOPIC=/rslidar_points_self_filtered ;;
    *) export LITE2_TEB_CLOUD_TOPIC=/rslidar_points ;;
esac
occupancy_profile="${LITE2_OCCUPANCY_PROFILE:-indoor_ground}"
if [ "${LITE2_KEYFRAME_REBUILD:-false}" = "true" ] || [ "${LITE2_KEYFRAME_REBUILD:-false}" = "1" ]; then
    chmod +x "$ROOT/lite2_sim/hardware/online_keyframe_rebuild_node.py"
fi
export LITE2_OCCUPANCY_PROFILE="$occupancy_profile"
if [ "$occupancy_profile" != baseline ] && [ -n "${LITE2_OCTOMAP_SETUP:-}" ]; then
    set +u
    source "$LITE2_OCTOMAP_SETUP" --extend
    set -u
fi
if [ -n "${LITE2_CMU_SETUP:-}" ] && [ -f "$LITE2_CMU_SETUP" ]; then
    set +u
    source "$LITE2_CMU_SETUP"
    set -u
fi
mapping_backend="${LITE2_MAPPING_BACKEND:-octomap}"
planner_backend="${LITE2_PLANNER_BACKEND:-teb}"
start_lidar=false
topic_info="$(timeout 5 rostopic info /rslidar_points 2>/dev/null || true)"
if [ -z "$topic_info" ] || [[ "$topic_info" == *"Publishers: None"* ]]; then
  start_lidar=true
fi
echo "Lite2 lidar startup decision: start_lidar_driver=$start_lidar" >&2

# The vendor bridge (bridge.service) starts its own roslaunch/core at boot. If a
# second core starts in the same second, both masters fight over port 11311 and
# two rosout nodes kick each other in a respawn loop. Wait for the existing
# master and attach to it; only fall back to starting one if none appears.
master_up=0
for _ in $(seq 1 60); do
    if rosnode list >/dev/null 2>&1; then master_up=1; break; fi
    sleep 1
done
export ROS_PACKAGE_PATH="$ROOT/lite2_sim${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
mapping_args=(
    "start_lidar_driver:=$start_lidar"
    "enable_self_filter:=$self_filter"
    "occupancy_profile:=$occupancy_profile"
    "projected_speckle_max_cells:=${LITE2_PROJECTED_SPECKLE_MAX_CELLS:-0}"
    "max_ramp_slope:=${LITE2_MAX_RAMP_SLOPE:-0.50}"
    "use_imu_ekf:=$ekf_tf"
    "self_filter_shared_manager:=${LITE2_SELF_FILTER_SHARED_MANAGER:-true}"
    "decimate_slam_cloud:=${LITE2_DECIMATE_SLAM_CLOUD:-true}"
    "use_shared_filtered_cloud:=${LITE2_USE_SHARED_FILTERED_CLOUD:-false}"
    "odom_downsample_method:=${LITE2_ODOM_DOWNSAMPLE_METHOD:-VOXELGRID}"
    "odom_reg_threads:=${LITE2_ODOM_REG_THREADS:-2}"
    "graph_reg_threads:=${LITE2_GRAPH_REG_THREADS:-2}"
    "enable_keyframe_rebuild:=${LITE2_KEYFRAME_REBUILD:-false}"
    "enable_height_map:=${LITE2_HEIGHT_MAP:-false}"
    "mapping_backend:=$mapping_backend"
)

if [ "$master_up" = 0 ]; then
    roscore &
    core_pid=$!
    for _ in $(seq 1 30); do
        if rosnode list >/dev/null 2>&1; then break; fi
        sleep 1
    done
fi

# A stationary robot may produce just one initial graph correction.
# Register its consumer before starting the mapping nodelets.
"$ingress" ${LITE2_INGRESS_ARGS:-} &
ingress_pid=$!
subscriber_ready=0
for _ in $(seq 1 30); do
    kill -0 "$ingress_pid" || exit 1
    if timeout 3 rostopic info /hdl_graph_slam/odom2pub 2>/dev/null |
        grep -F ' * /p6_onboard_ros_ingress (' >/dev/null; then
        subscriber_ready=1
        break
    fi
    sleep 0.5
done
if [ "$subscriber_ready" = 0 ]; then
    echo "Graph correction subscriber did not register" >&2
    exit 1
fi
roslaunch --wait "$launch" "${mapping_args[@]}" &
nav_pid=$!

# Profiles contain a floor plane in the current odometry frame. The producer
# reports invalid observations until a site-verified profile is supplied.
if [ -n "${LITE2_OBSTACLE_PROFILE_YAML:-}" ]; then
    rosparam load "$LITE2_OBSTACLE_PROFILE_YAML" /airace_obstacle_sensor
else
    rosparam set /airace_obstacle_sensor/profile '{}'
fi
python3 "$ROOT/lite2_sim/hardware/obstacle_sensor_node.py" &
obstacle_pid=$!

if [ "$planner_backend" = "cmu" ]; then
    bash "$ROOT/lite2_sim/hardware/run_cmu_navigation.sh" &
else
    bash "$ROOT/lite2_sim/hardware/run_teb_navigation.sh" &
fi
teb_pid=$!

if [ "$imu_ekf" = "1" ] || [ "${LITE2_IMU_EKF_SHADOW:-0}" = "1" ]; then
    /usr/bin/python "$ROOT/lite2_sim/hardware/lite2_imu_ekf_input.py" &
    ekf_input_pid=$!
    roslaunch --wait "$ROOT/lite2_sim/hardware/lite2_imu_ekf.launch" publish_tf:="$ekf_tf" &
    ekf_pid=$!
fi

# RealSense D435i depth driver: the vendor stack does not autostart it, and the
# onboard bridge/obstacle path needs /camera/depth/image_rect_raw.
depth_publishers=$(timeout 5 rostopic info /camera/color/image_raw 2>/dev/null \
    | sed -n '/^Publishers:/,/^Subscribers:/p' | grep -c '^ \*' || true)
depth_publishers=${depth_publishers:-0}
if [ "$depth_publishers" -eq 0 ]; then
    echo "starting RealSense depth camera (rs_camera_424_240.launch)" >&2
    (
        if [ -f "$USER_HOME/realsense-driver-jetson/devel/setup.bash" ]; then
            source "$USER_HOME/realsense-driver-jetson/devel/setup.bash"
        fi
        exec roslaunch --wait realsense2_camera rs_camera_424_240.launch depth_fps:=15 color_fps:=15 align_depth:=true enable_pointcloud:=false
    ) &
    camera_pid=$!
else
    echo "reusing existing RealSense driver ($depth_publishers publisher(s))" >&2
fi

# Supervise every child: if ingress, the ROS stack or the camera dies, exit
# non-zero so systemd restarts the whole stack (web-console is BindsTo this unit
# and restarts with it, which also reconnects the runtime to a fresh ingress).
while :; do
    if ! kill -0 "$obstacle_pid" 2>/dev/null; then
        echo "Obstacle observation producer exited" >&2
        exit 1
    fi
    if ! kill -0 "$teb_pid" 2>/dev/null; then
        echo "TEB stack exited; restarting the stack" >&2
        exit 1
    fi
    if [ -n "${ekf_pid:-}" ] &&
        { ! kill -0 "$ekf_pid" 2>/dev/null || ! kill -0 "$ekf_input_pid" 2>/dev/null; }; then
        if [ "$ekf_tf" = true ]; then
            echo "Active IMU EKF exited; restarting the navigation stack" >&2
            exit 1
        fi
        echo "IMU EKF stopped; disabling its output until the next stack start" >&2
        kill -INT "$ekf_pid" "$ekf_input_pid" 2>/dev/null || true
        wait "$ekf_pid" "$ekf_input_pid" 2>/dev/null || true
        ekf_pid=""
        ekf_input_pid=""
    fi
    if ! kill -0 "$ingress_pid" 2>/dev/null; then
        echo "onboard ingress exited; restarting the stack" >&2
        exit 1
    fi
    if ! kill -0 "$nav_pid" 2>/dev/null; then
        echo "navigation roslaunch exited; restarting the stack" >&2
        exit 1
    fi
    if [ -n "${camera_pid:-}" ] && ! kill -0 "$camera_pid" 2>/dev/null; then
        echo "RealSense camera launch exited; restarting the stack" >&2
        exit 1
    fi
    sleep 2
done
