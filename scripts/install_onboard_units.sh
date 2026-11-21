#!/usr/bin/env bash
# Render the onboard systemd unit templates for one deployment root and install them.
#
# Templates live beside the code in lite2_sim/hardware/airace-*.service and contain
# @DEPLOY_ROOT@ / @DEPLOY_USER@ placeholders. This script substitutes them, so the
# installed units point at the actual checkout on this machine instead of another site's
# /home/ysc/... paths.
#
# It never starts a service. Review the rendered units, then follow
# docs/operations/deployment-checklist.md and start them one at a time.
#
# Usage (on the Xavier):
#   sudo bash scripts/install_onboard_units.sh --deploy-root /home/ysc/airace_clean
#   sudo bash scripts/install_onboard_units.sh --deploy-root /home/ysc/airace_clean --user ysc --enable
set -euo pipefail

deploy_root=""
deploy_user=""
dest="/etc/systemd/system"
enable=0

usage() {
    sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit "${1:-0}"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --deploy-root) deploy_root="${2:-}"; shift 2 ;;
        --user)        deploy_user="${2:-}"; shift 2 ;;
        --dest)        dest="${2:-}"; shift 2 ;;
        --enable)      enable=1; shift ;;
        -h|--help)     usage 0 ;;
        *) echo "unknown argument: $1" >&2; usage 2 ;;
    esac
done

[ -n "$deploy_root" ] || { echo "missing --deploy-root" >&2; usage 2; }
deploy_root="${deploy_root%/}"
[ -d "$deploy_root/lite2_sim/hardware" ] || {
    echo "not a deployment root (no lite2_sim/hardware): $deploy_root" >&2
    exit 2
}
if [ -z "$deploy_user" ]; then
    deploy_user="$(stat -c %U "$deploy_root")"
fi
[ -d "$dest" ] || { echo "destination directory missing: $dest" >&2; exit 2; }

units="airace-vendor-bridge.service airace-onboard-ingress.service airace-onboard-navigation.service"
for unit in $units; do
    src="$deploy_root/lite2_sim/hardware/$unit"
    [ -f "$src" ] || { echo "missing template: $src" >&2; exit 2; }
    rendered="$(mktemp)"
    sed -e "s|@DEPLOY_ROOT@|$deploy_root|g" \
        -e "s|@DEPLOY_USER@|$deploy_user|g" \
        "$src" > "$rendered"
    if grep -q '@DEPLOY_' "$rendered"; then
        echo "unsubstituted placeholder in $unit" >&2
        rm -f "$rendered"
        exit 2
    fi
    install -m 0644 "$rendered" "$dest/$unit"
    rm -f "$rendered"
    echo "installed: $dest/$unit  (root=$deploy_root user=$deploy_user)"
done

systemctl daemon-reload
echo "daemon-reload done"

if [ "$enable" = 1 ]; then
    for unit in $units; do
        systemctl enable "$unit"
    done
    echo "enabled at boot (not started)"
fi

cat <<EOF

未启动任何服务。启动前按 docs/operations/deployment-checklist.md 逐项确认：
  1. 先只读核对 python 版本、ROS 环境、现有进程与 8720/11311 端口占用；
  2. 桥接与机载导航不要同时用 systemd 和 roslaunch 两种方式启动；
  3. 首次启动前确认机器人趴下、急停在手、现场有人监护。
单项启动示例：
  sudo systemctl start airace-vendor-bridge.service
  sudo systemctl start airace-onboard-ingress.service
  sudo systemctl start airace-onboard-navigation.service
EOF