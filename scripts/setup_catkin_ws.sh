#!/usr/bin/env bash
# Expose the clean-workspace ROS packages into a catkin workspace via symlinks.
# The repository keeps lite2_sim/ and host_ui/ at its root so that root-relative
# references (research/, ../host_ui/config.json) resolve unchanged.
# Run on the Xavier (Linux). Usage: scripts/setup_catkin_ws.sh [CATKIN_WS]
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${1:-$HOME/catkin_ws}"
mkdir -p "$WS/src"
link() {
  local name="$1" target="$2"
  if [ -e "$WS/src/$name" ] || [ -L "$WS/src/$name" ]; then
    echo "exists: $WS/src/$name (skip)"
  else
    ln -s "$target" "$WS/src/$name"
    echo "linked: $WS/src/$name -> $target"
  fi
}
link lite2_sim "$REPO/lite2_sim"
link host_ui   "$REPO/host_ui"
if [ -d "$REPO/ros1_ws/src/cmu_lite2_bridge" ]; then
  link cmu_lite2_bridge "$REPO/ros1_ws/src/cmu_lite2_bridge"
fi
for v in Lite3_SLAM cmu_exploration; do
  if [ -d "$REPO/ros1_ws/src/vendor/$v" ]; then
    # Link each catkin package inside the vendor stack individually.
    find "$REPO/ros1_ws/src/vendor/$v" -name package.xml -not -path '*/thirdparty/*' | while read -r px; do
      pkgdir="$(dirname "$px")"
      pkgname="$(basename "$pkgdir")"
      link "$pkgname" "$pkgdir"
    done
  fi
done
echo "Now: cd $WS && catkin_make && source devel/setup.bash"
echo "External robot deps (not in repo): hdl_graph_slam, rslidar_pointcloud, vendor SDK bridge."