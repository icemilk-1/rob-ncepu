#!/usr/bin/env bash
set -euo pipefail

release=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
image=ghcr.io/ros-navigation/nav2_docker:humble-field-arm64
mppi="$release/mppi-release/opt/ros/humble/lib"
container_mppi=/root/nav2_ws/install/nav2_mppi_controller/lib

inputs=(/field/ros2_standing /rslidar_points_self_filtered)
mounts=(--volume "$release/ros2_standing:/field/ros2_standing:ro")
if [[ ${1:-} == live ]]; then
    mirror=$(mktemp -d /dev/shm/airace-nav2.XXXXXXXX)
    chmod 0755 "$mirror"
    (set +u; source /opt/ros/melodic/setup.bash && exec python -B "$release/nav2/live_inputs.py" ros1 "$mirror") &
    mirror_pid=$!
    cleanup() {
        kill -TERM "$mirror_pid" 2>/dev/null || true
        wait "$mirror_pid" 2>/dev/null || true
        rm -f -- "$mirror"/*.ros1 "$mirror"/*.tmp.*
        rmdir -- "$mirror"
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    mounts=(--volume "$mirror:/field/mirror:ro" --volume "$release/python-deps:/field/python-deps:ro"
            --env PYTHONPATH=/field/python-deps)
    inputs=(--live)
fi

docker run --rm --name airace-nav2-field-test --network none \
    --cap-drop ALL --security-opt no-new-privileges --cpus 4 --memory 2500m \
    --volume "$release/nav2:/field/nav2:ro" \
    --volume "$release/tests:/field/tests:ro" \
    "${mounts[@]}" \
    --volume "$release/bringup:/field/bringup:ro" \
    --volume "$release/dependencies/extracted:/field/deps:ro" \
    --volume "$mppi/libmppi_controller.so:$container_mppi/libmppi_controller.so:ro" \
    --volume "$mppi/libmppi_critics.so:$container_mppi/libmppi_critics.so:ro" \
    --env AMENT_PREFIX_PATH=/field/deps/opt/ros/humble:/field/bringup \
    --env LD_LIBRARY_PATH=/field/deps/opt/ros/humble/lib:/field/deps/usr/lib/aarch64-linux-gnu:/field/deps/lib/aarch64-linux-gnu \
    --env AIRACE_NAV2_SETUP=/root/nav2_ws/install/setup.bash \
    --env AIRACE_NAV2_EXPLORE_TEST="${AIRACE_NAV2_EXPLORE_TEST:-false}" \
    --entrypoint /bin/bash "$image" \
    /field/nav2/run_field_replay.sh "${inputs[@]}"
